"""편대 관제 모니터: 각 로봇 도메인을 읽기 전용으로 구독하고 HTTP로 상태를 제공한다."""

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
from std_msgs.msg import String

from arena import load_arena
from battery_alert import battery_alerts
from formation_config import load as load_config, select as select_names
from order_check import OrderChecker, valid_report

HERE = Path(__file__).resolve().parent

CONFIG_PATH = HERE / 'config' / 'formation.yaml'
HTML_PATH = HERE / 'monitor.html'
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
    """로봇 하나당 독립 Context/Node/Executor로 /formation/state를 구독한다."""

    def __init__(self, name, domain, on_message):
        self.context = Context()
        self.context.init(args=[], domain_id=domain)
        self.node = Node(f'{name}_formation_monitor', context=self.context)
        self.subscription = self.node.create_subscription(
            String, '/formation/state',
            lambda msg: on_message(name, msg.data), 10)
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


class Monitor:
    def __init__(self, names, domains, port, demo, log_dir, config):
        self.names = list(names)
        self.domains = dict(zip(names, domains))
        self.port = port
        self.demo = demo
        self.config = config
        try:
            self.arena = {'ok': True, **load_arena()}
        except ValueError as exc:
            self.arena = {'ok': False, 'reason': str(exc)}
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
            DomainSubscriber(name, domain, self.on_message)
            for name, domain in self.domains.items()
        ]

    def on_message(self, name, raw):
        report = parse_report(name, raw)
        with self.lock:
            if report is None:
                self.error_count += 1
                return
            self.checker.update(name, report, time.monotonic(), time.time())

    def tick(self):
        with self.lock:
            mono = time.monotonic()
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
            'events': events,
            'config': self.config,
            'demo': self.demo,
            'error_count': self.error_count,
            'wall': wall_text(wall),
            'port': self.port,
        }

    def snapshot(self):
        with self.lock:
            return self._snapshot_locked(time.monotonic(), time.time())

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
        if path == '/api/rebase':
            try:
                length = int(self.headers.get('Content-Length', '0'))
                body = self.rfile.read(length) if length > 0 else b''
                if body:
                    json.loads(body)
            except (ValueError, TypeError):
                self._send(400, json.dumps({'ok': False, 'reason': '잘못된 요청입니다.'},
                                           ensure_ascii=False), 'application/json; charset=utf-8')
                return
            self._send(200, json.dumps(self.monitor.rebase(), ensure_ascii=False),
                       'application/json; charset=utf-8')
        else:
            self._send(404, '없는 경로입니다.', 'text/plain; charset=utf-8')


def parse_args():
    parser = argparse.ArgumentParser(description='편대 관제 모니터 (읽기 전용)')
    parser.add_argument('--names', nargs='+', default=None,
                        help='초기 순번 순서의 로봇 이름 (기본: ROBOTS 환경변수 또는 설정 전체)')
    parser.add_argument('--domains', nargs='+', type=int,
                        help='로봇별 ROS_DOMAIN_ID (생략 시 설정의 domain)')
    parser.add_argument('--port', type=int, default=3023)
    parser.add_argument('--demo', action='store_true', help='화면에 모의 데이터 표시')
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
    return args


def main():
    args = parse_args()
    monitor = Monitor(args.names, args.domains, args.port, args.demo, args.log_dir, args._config)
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
