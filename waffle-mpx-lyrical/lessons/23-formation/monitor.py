"""편대 관제 모니터: 각 로봇 도메인을 구독하고 HTTP로 상태를 제공한다. 명령은 --rmf-domain을 줄 때만."""

import argparse
import csv
import json
import math
import signal
import sys
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from arena import load_arena
from battery_alert import battery_alerts
from control import ControlCore
from formation_config import load as load_config, select as select_names
from order_check import OrderChecker, valid_report
from scan_points import ObstacleFinder, clusters, mismatch, parse_scan

HERE = Path(__file__).resolve().parent

CONFIG_PATH = HERE / 'config' / 'formation.yaml'
HTML_PATH = HERE / 'monitor.html'
SCAN_STALE_S = 1.5
STATE_LABEL = {
    'FORMATION': '편대 주행',
    'LEAVING': '이탈 중',
    'CHARGING': '배터리 교체 중',
    'RETURNING': '복귀 중',
}


def hub(name):
    digits = ''.join(ch for ch in name if ch.isdigit())
    return f'{digits}호기' if digits else name


def wall_text(epoch, with_date=False):
    fmt = '%Y-%m-%d %H:%M:%S' if with_date else '%H:%M:%S'
    return datetime.fromtimestamp(epoch).strftime(fmt)


def has_position(rep):
    return rep is not None and rep['x'] is not None and rep['y'] is not None


class DomainSubscriber:
    """로봇 하나당 독립 Context/Node/Executor로 /formation/state와 /formation/scan을 구독한다."""

    def __init__(self, name, domain, on_message, on_scan):
        self.context = Context()
        self.context.init(args=[], domain_id=domain)
        self.node = Node(f'{name}_formation_monitor', context=self.context)
        self.subscription = self.node.create_subscription(
            String, '/formation/state',
            lambda msg: on_message(name, msg.data), 10)
        self.scan_subscription = self.node.create_subscription(
            String, '/formation/scan',
            lambda msg: on_scan(name, msg.data), qos_profile_sensor_data)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=2.0)
        self.node.destroy_node()
        self.context.try_shutdown()


def parse_report(expected_name, raw):
    try:
        data = json.loads(raw)
    except (TypeError, ValueError):
        return None
    if not valid_report(data) or data['robot'] != expected_name:
        return None
    return data


MAX_POST_BYTES = 4096


def check_post(headers, port, need_token):
    """POST 헤더를 검사한다. 거절 사유를 돌려주거나 None(통과)."""
    host = headers.get('Host', '')
    if host not in (f'127.0.0.1:{port}', f'localhost:{port}'):
        return '허용되지 않은 Host입니다.'
    origin = headers.get('Origin')
    if origin is not None and origin != f'http://{host}':
        return '허용되지 않은 Origin입니다.'
    if need_token:
        if origin is None:
            return 'Origin 헤더가 없습니다.'
        if headers.get('X-Formation') != '1':
            return '명령 토큰이 없습니다.'
    return None


def read_json_object(rfile, headers):
    """4096바이트 이하 JSON 객체만 읽는다. 실패하면 (None, 이유)."""
    try:
        length = int(headers.get('Content-Length', '0'))
    except (TypeError, ValueError):
        return None, '잘못된 요청입니다.'
    if length < 0 or length > MAX_POST_BYTES:
        return None, '요청 본문이 너무 큽니다.'
    raw = rfile.read(length) if length else b''
    try:
        data = json.loads(raw or b'{}')
    except (TypeError, ValueError):
        return None, '잘못된 요청입니다.'
    if not isinstance(data, dict):
        return None, 'JSON 객체가 필요합니다.'
    return data, None


class Monitor:
    def __init__(self, names, domains, port, demo, log_dir, config,
                 rmf_domain=None, rmf_mock=False):
        self.names = list(names)
        self.domains = dict(zip(names, domains))
        self.port = port
        self.demo = demo
        self.config = config
        try:
            self.arena = {'ok': True, **load_arena()}
        except ValueError as exc:
            self.arena = {'ok': False, 'reason': str(exc)}
        self.finder = (ObstacleFinder(self.arena['walls'], self.arena['bounds'])
                       if self.arena['ok'] else None)
        self.scans = {}
        self.lidar_cache = (None, None)
        self.core = None
        self.rmf_link = None
        self.control_reason = ''
        if rmf_domain is not None:
            self._init_control(rmf_domain, rmf_mock)
        self.last_nav2_mono = 0.0
        self.lock = threading.Lock()
        self.checker = OrderChecker(self.names, grace_s=3.0, stale_s=2.0)
        self.error_count = 0
        self.start_mono = time.monotonic()
        self.start_wall = time.time()
        self.last_csv_mono = self.start_mono
        self.logged_events = {}

        log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.state_csv_path = log_dir / f'{stamp}_states.csv'
        self.events_csv_path = log_dir / f'{stamp}_events.csv'
        self.state_csv = open(self.state_csv_path, 'w', newline='', encoding='utf-8')
        self.events_csv = open(self.events_csv_path, 'w', newline='', encoding='utf-8')
        self.state_writer = csv.writer(self.state_csv)
        self.events_writer = csv.writer(self.events_csv)
        self.state_writer.writerow([
            '벽시계 시각', '로봇', '상태', '순번', '기대 순번', '배터리',
            '모의 여부', 'x', 'y', '앞 로봇과의 간격', '판정',
        ])
        self.events_writer.writerow([
            '벽시계 시각', '기체', '내용', '배터리', '순번', '순번 판정',
        ])
        self.state_csv.flush()
        self.events_csv.flush()

        self.subscribers = [
            DomainSubscriber(name, domain, self.on_message, self.on_scan)
            for name, domain in self.domains.items()
        ]

    def _init_control(self, domain, mock):
        if not self.arena.get('ok'):
            self.control_reason = f'지도를 읽을 수 없습니다: {self.arena["reason"]}'
            return
        try:
            from rmf_link import RmfLink
            core = ControlCore(
                self.names,
                {'homes': self.arena['homes'], 'goals': self.arena['goals']},
                self.arena['bounds'], None, bool(mock),
                leave_pct=self.config['leave_battery_pct'])
            link = RmfLink(core, domain, self.names)
        except Exception as exc:
            self.control_reason = f'명령 기능을 켤 수 없습니다: {exc}'
            return
        self.core = core
        self.rmf_link = link

    def control_status(self):
        now = time.monotonic()
        if self.core is None:
            return {'enabled': False,
                    'reason': self.control_reason or '명령 기능이 꺼져 있습니다.'}
        status = self.core.status(now)
        for item in status['history']:
            item['time'] = wall_text(time.time() - (now - item['time_s']))
        return {'enabled': True, **status}

    def control_command(self, kind, data):
        if self.core is None:
            return 409, {'ok': False,
                         'message': self.control_reason or '명령 기능이 꺼져 있습니다.'}
        now = time.monotonic()
        if kind == 'move':
            ok, msg = self.core.move(str(data.get('robot', '')),
                                     str(data.get('place', '')), now)
        elif kind == 'cancel':
            ok, msg = self.core.cancel(str(data.get('task_id', '')), now)
        elif kind == 'stop':
            ok, msg = self.core.stop_all(now)
        else:
            ok, msg = self.core.release_stop(now)
        return (200 if ok else 409), {'ok': bool(ok), 'message': msg}

    def on_message(self, name, raw):
        report = parse_report(name, raw)
        if self.core is not None and report is not None:
            self.core.observe_report(name, report, time.monotonic())
        with self.lock:
            if report is None:
                self.error_count += 1
                return
            self.checker.update(name, report, time.monotonic(), time.time())

    def on_scan(self, name, raw):
        scan = parse_scan(name, raw)
        with self.lock:
            if scan is None:
                self.error_count += 1
            else:
                self.scans[name] = (scan, time.monotonic())

    def _lidar(self, mono, fresh):
        """화면 표시용 라이다 결과. 명령 점검에는 쓰지 않는다."""
        robots = {name: {'ok': False} for name in self.names}
        live = {name: item for name, item in self.scans.items()
                if mono - item[1] <= SCAN_STALE_S}
        if self.finder is None or not live:
            return {'robots': robots, 'obstacles': []}
        key = tuple((name, seen) for name, (_scan, seen) in sorted(live.items()))
        if self.lidar_cache[0] != key:  # 새 스캔이 왔을 때만 다시 계산
            positions = {n: (r['x'], r['y']) for n, r in fresh.items() if has_position(r)}
            for name, (scan, _seen) in live.items():
                points = self.finder.classify(
                    scan['points'], [p for n, p in positions.items() if n != name])
                robots[name] = {'ok': True, 'simulated': scan['simulated'],
                                'mismatch': mismatch(points), **points}
            found = clusters({n: robots[n]['obstacle'] for n in live}, positions)
            self.lidar_cache = (key, {'robots': robots, 'obstacles': found})
        return self.lidar_cache[1]

    def tick(self):
        mono = time.monotonic()
        if self.core is not None:
            if not self.core.simulated and mono - self.last_nav2_mono >= 1.0:
                self.last_nav2_mono = mono
                for name, sub in zip(self.domains, self.subscribers):
                    ok = sub.node.count_publishers(
                        '/navigate_to_pose/_action/status') == 1
                    self.core.observe_nav2(name, ok, mono)
            self.core.tick(mono)
        with self.lock:
            wall = time.time()
            self.checker.evaluate(mono, wall)
            self._write_events()
            if mono - self.last_csv_mono >= 1.0:
                self._write_states(mono, wall)
                self.last_csv_mono = mono

    def _event_wall(self, ev):
        if ev['wall'] is not None:
            return ev['wall']
        return self.start_wall + (ev['t'] - self.start_mono)

    def _event_row(self, ev, content=None):
        battery = '' if ev['battery_pct'] is None else f'{ev["battery_pct"]:.1f}'
        order = '' if ev['order'] is None else str(ev['order'])
        detail = ev['detail']
        text = content or (f'{ev["kind"]} / {detail}' if detail else ev['kind'])
        return [
            wall_text(self._event_wall(ev), with_date=True),
            ev['name'],
            text,
            battery,
            order,
            ev['verdict'],
        ]

    def _write_events(self):
        for ev in self.checker.events:
            seq = ev['seq']
            last = self.logged_events.get(seq)
            if last is None:
                self.events_writer.writerow(self._event_row(ev))
                self.logged_events[seq] = ev['verdict']
                continue
            if ev['kind'] == '합류' and ev['verdict'] != last and ev['verdict'] in ('PASS', 'FAIL', '미확정'):
                content = '합류 순번 판정 확정'
                if ev['verdict'] == '미확정':
                    content = '합류 순번 판정 미확정'
                self.events_writer.writerow(self._event_row(ev, content))
                self.logged_events[seq] = ev['verdict']
        self.events_csv.flush()

    def _write_states(self, mono, wall):
        result = self.checker.last_result or self.checker.evaluate(mono, wall)
        exp = result['expected']
        verdict = result['verdict']
        fresh = {}
        for name in self.names:
            entry = self.checker.reports.get(name)
            if entry is not None and mono - entry['seen'] <= self.checker.stale_s:
                fresh[name] = entry['report']
        gaps = {}
        baseline = self.checker.baseline
        for idx, name in enumerate(baseline):
            if idx == 0:
                continue
            front = baseline[idx - 1]
            if has_position(fresh.get(name)) and has_position(fresh.get(front)):
                gaps[name] = math.hypot(fresh[name]['x'] - fresh[front]['x'],
                                        fresh[name]['y'] - fresh[front]['y'])
        row_time = wall_text(wall, with_date=True)
        for name in self.names:
            rep = fresh.get(name)
            gap = gaps.get(name)
            self.state_writer.writerow([
                row_time,
                name,
                ('통신 두절' if not rep else '상태 미정' if rep['order'] is None else rep['state']),
                rep['order'] if (rep and rep['order'] is not None) else '',
                exp[name]['order'],
                f'{rep["battery_pct"]:.1f}' if (rep and rep['battery_pct'] is not None) else '',
                '예' if (rep and rep['battery_simulated']) else '아니오',
                f'{rep["x"]:.3f}' if (rep and rep['x'] is not None) else '',
                f'{rep["y"]:.3f}' if (rep and rep['y'] is not None) else '',
                f'{gap:.3f}' if gap is not None else '',
                verdict,
            ])
        self.state_csv.flush()

    def _snapshot_locked(self, mono, wall):
        result = self.checker.evaluate(mono, wall)
        fresh = {}
        for name in self.names:
            entry = self.checker.reports.get(name)
            if entry is not None and mono - entry['seen'] <= self.checker.stale_s:
                fresh[name] = entry['report']
        gaps = {}
        baseline = self.checker.baseline
        for idx, name in enumerate(baseline):
            if idx == 0:
                gaps[name] = None
                continue
            front = baseline[idx - 1]
            if has_position(fresh.get(name)) and has_position(fresh.get(front)):
                gaps[name] = math.hypot(fresh[name]['x'] - fresh[front]['x'],
                                        fresh[name]['y'] - fresh[front]['y'])
            else:
                gaps[name] = None

        robots = {}
        for name in self.names:
            rep = fresh.get(name)
            entry = self.checker.reports.get(name)
            exp = result['expected'][name]
            robots[name] = {
                'name': name,
                'hub': hub(name),
                'state': rep['state'] if rep else None,
                'state_label': ('통신 두절' if not rep else '상태 확인 중'
                                if rep['order'] is None else STATE_LABEL[rep['state']]),
                'fresh': rep is not None,
                'order': rep['order'] if rep else None,
                'target': rep['target'] if rep else None,
                'expected_order': exp['order'],
                'expected_target': exp['target'],
                'battery_pct': rep['battery_pct'] if rep else None,
                'battery_simulated': rep['battery_simulated'] if rep else None,
                'x': rep['x'] if rep else None,
                'y': rep['y'] if rep else None,
                'yaw': rep['yaw'] if rep else None,
                'age': round(mono - entry['seen'], 2) if entry is not None else None,
                'gap': gaps.get(name),
                'domain': self.domains[name],
            }

        events = [{
            'time': wall_text(self._event_wall(ev)),
            'name': ev['name'],
            'kind': ev['kind'],
            'detail': ev['detail'],
            'battery_pct': ev['battery_pct'],
            'order': ev['order'],
            'verdict': ev['verdict'],
        } for ev in reversed(self.checker.events)]

        return {
            'verdict': result['verdict'],
            'reason': result['reason'],
            'baseline': result['baseline'],
            'expected': result['expected'],
            'expected_text': ' -> '.join(hub(n) for n in result['baseline']),
            'robots': robots,
            'battery_alerts': battery_alerts(robots, self.config),
            'lidar': self._lidar(mono, fresh),
            'events': events,
            'config': self.config,
            'demo': self.demo,
            'error_count': self.error_count,
            'wall': wall_text(wall),
            'port': self.port,
        }

    def snapshot(self):
        with self.lock:
            data = self._snapshot_locked(time.monotonic(), time.time())
        data['control'] = self.control_status()
        return data

    def rebase(self):
        with self.lock:
            mono = time.monotonic()
            wall = time.time()
            outcome = self.checker.rebase(mono, wall)
            result = self.checker.evaluate(mono, wall)
            self._write_events()
            outcome['verdict'] = result['verdict']
            return outcome

    def close(self):
        for sub in self.subscribers:
            sub.close()
        if self.rmf_link is not None:
            self.rmf_link.close()
        self.state_csv.close()
        self.events_csv.close()


class Handler(BaseHTTPRequestHandler):
    monitor = None

    def log_message(self, fmt, *args):
        return

    def _send(self, code, body, content_type):
        raw = body.encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(raw)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        path = urlparse(self.path).path
        if path == '/':
            self._send(200, HTML_PATH.read_text(encoding='utf-8'), 'text/html; charset=utf-8')
        elif path == '/api/state':
            self._send(200, json.dumps(self.monitor.snapshot(), ensure_ascii=False),
                       'application/json; charset=utf-8')
        elif path == '/api/arena':
            self._send(200, json.dumps(self.monitor.arena, ensure_ascii=False),
                       'application/json; charset=utf-8')
        else:
            self._send(404, '없는 경로입니다.', 'text/plain; charset=utf-8')

    def do_POST(self):
        path = urlparse(self.path).path
        kind = path[len('/api/control/'):] if path.startswith('/api/control/') else None
        if kind is not None and kind not in ('move', 'cancel', 'stop', 'release'):
            self._send(404, '없는 경로입니다.', 'text/plain; charset=utf-8')
            return
        if kind is None and path != '/api/rebase':
            self._send(404, '없는 경로입니다.', 'text/plain; charset=utf-8')
            return
        denied = check_post(self.headers, self.monitor.port, kind is not None)
        if denied:
            self._send(403, json.dumps({'ok': False, 'message': denied},
                                       ensure_ascii=False), 'application/json; charset=utf-8')
            return
        if kind is not None and not self.headers.get('Content-Type', '').startswith('application/json'):
            self._send(400, json.dumps({'ok': False, 'message': 'JSON 요청이 아닙니다.'},
                                       ensure_ascii=False), 'application/json; charset=utf-8')
            return
        data, error = read_json_object(self.rfile, self.headers)
        if error:
            self._send(400, json.dumps({'ok': False, 'message': error},
                                       ensure_ascii=False), 'application/json; charset=utf-8')
            return
        if kind is not None:
            code, body = self.monitor.control_command(kind, data)
            self._send(code, json.dumps(body, ensure_ascii=False),
                       'application/json; charset=utf-8')
        else:
            self._send(200, json.dumps(self.monitor.rebase(), ensure_ascii=False),
                       'application/json; charset=utf-8')


def parse_args():
    parser = argparse.ArgumentParser(
        description='편대 관제 모니터 (명령은 --rmf-domain을 줄 때만)')
    parser.add_argument('--names', nargs='+', default=None,
                        help='초기 순번 순서의 로봇 이름 (기본: ROBOTS 환경변수 또는 설정 전체)')
    parser.add_argument('--domains', nargs='+', type=int,
                        help='로봇별 ROS_DOMAIN_ID (생략 시 설정의 domain)')
    parser.add_argument('--port', type=int, default=3023)
    parser.add_argument('--demo', action='store_true', help='화면에 모의 데이터 표시')
    parser.add_argument('--rmf-domain', type=int, default=None,
                        help='명령 기능을 켤 RMF 도메인')
    parser.add_argument('--rmf-mock', action='store_true', help='모의 RMF로 표시')
    parser.add_argument('--config', type=Path, default=CONFIG_PATH, help='formation.yaml 경로')
    parser.add_argument('--log-dir', type=Path, default=HERE / 'logs')
    args = parser.parse_args()
    try:
        args._config = load_config(args.config)
        args.names = select_names(args._config, args.names)
    except ValueError as exc:
        parser.error(str(exc))
    if args.domains is None:
        args.domains = [args._config['robots'][name]['domain'] for name in args.names]
    if len(args.names) != len(args.domains):
        parser.error('--names와 --domains의 개수는 같아야 합니다.')
    if len(set(args.names)) != len(args.names):
        parser.error('로봇 이름이 중복되었습니다.')
    if len(set(args.domains)) != len(args.domains):
        parser.error('도메인 번호가 중복되었습니다.')
    if args.rmf_domain in args.domains:
        parser.error('--rmf-domain은 로봇 도메인과 달라야 합니다.')
    return args


def main():
    args = parse_args()
    monitor = Monitor(args.names, args.domains, args.port, args.demo, args.log_dir, args._config,
                      args.rmf_domain, args.rmf_mock)
    Handler.monitor = monitor
    server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    # Event.wait() 중인 주 스레드에서 신호 처리기가 Event.set()을 부르면
    # 드물게 교착되므로 잠금 없는 플래그를 쓴다.
    stopping = [False]

    def on_signal(signum, frame):
        stopping[0] = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    thread = threading.Thread(target=server.serve_forever,
                              kwargs={'poll_interval': 0.2}, daemon=True)
    thread.start()
    print(f'[Formation Monitor] http://127.0.0.1:{args.port} '
          f'names={args.names} domains={args.domains} demo={args.demo}', flush=True)
    print(f'[Formation Monitor] 로그: {monitor.state_csv_path.name}, '
          f'{monitor.events_csv_path.name}', flush=True)
    try:
        while not stopping[0]:
            monitor.tick()
            time.sleep(0.1)
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2.0)
        monitor.close()
    print('[Formation Monitor] 종료', flush=True)


if __name__ == '__main__':
    main()
