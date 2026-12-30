"""편대 Task 노드(관제 PC): 배터리 이탈, 충전 대기, 자동 복귀, 편대 합류를 Open-RMF 작업으로 실행한다.

  python3 formation_task.py run                  # 상태를 모으고 start를 기다린다
  python3 formation_task.py start                # 편대 주행 시작 (오류를 확인한 뒤 재개할 때도)
  python3 formation_task.py leave waffle2        # 복귀 명령: 충전 위치로 보낸다
  python3 formation_task.py return waffle2       # 완충 전에 편대로 되돌린다
  python3 formation_task.py stop                 # 새 이동을 멈춘다

Nav2 목표는 보내지 않는다. 이동은 RMF에 요청하고 fleet.py가 실행한다. 판단은 formation_logic.py에 있다.
"""

import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
from queue import SimpleQueue
import signal
import sys
import threading
import time
import uuid

from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rmf_fleet_msgs.msg import FleetState
from rmf_task_msgs.msg import ApiRequest, ApiResponse
from std_msgs.msg import String
import yaml

HERE = Path(__file__).resolve().parent
LESSON19 = HERE.parent / '19-open-rmf'
sys.path.insert(0, str(LESSON19))

from formation_config import load as load_config, select as select_names  # noqa: E402
from formation_logic import FormationTask  # noqa: E402
from order_check import valid_report  # noqa: E402
from ring import Ring  # noqa: E402
from task import patrol  # noqa: E402  (19강 task.py)

FLEET_STALE_S = 5.0
RESPONSE_S = 10.0
NO_ANSWER = '요청에 응답 없음'
FINISHED = ('completed', 'canceled', 'killed', 'failed', 'error')


class RobotLink:
    """로봇 도메인 하나와의 통신. 받은 보고는 큐에 넣고 주 스레드가 처리한다."""

    def __init__(self, name, domain, inbox):
        self.context = Context()
        self.context.init(args=[], domain_id=domain)
        self.node = Node(f'{name}_formation_task', context=self.context)
        self.node.create_subscription(
            String, '/formation/state', lambda msg: inbox.put((name, msg.data)), 10)
        self.command = self.node.create_publisher(String, '/formation/set_state', 10)
        self.initial = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def localize(self, pose):
        x, y, yaw = pose
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.1 ** 2
        cov[35] = math.radians(10) ** 2
        msg.pose.covariance = cov
        self.initial.publish(msg)

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=2.0)
        self.node.destroy_node()
        self.context.try_shutdown()


class RmfTasks:
    """로봇마다 한 번에 이동 하나만 RMF에 요청하고 결과를 돌려준다."""

    def __init__(self, node):
        qos = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = node.create_publisher(ApiRequest, '/task_api_requests', qos)
        node.create_subscription(ApiResponse, '/task_api_responses', self._response, qos)
        node.create_subscription(String, '/task_state_update', self._update, 100)
        self.jobs = {}       # 로봇 이름 -> 진행 중인 이동
        self.finished = {}   # 작업 ID -> 끝난 상태
        self.abandoned = set()  # 답을 기다리다 포기한 요청 ID
        self.mine = set()       # 이 노드가 요청한 이동 ID (RMF는 요청 ID를 그대로 작업 ID로 쓴다)
        self.others = {}        # 다른 곳(웹 관제, task.py)에서 보낸 진행 중인 작업 ID -> 로봇 이름

    def go(self, name, places):
        key = self._publish(patrol(places, name))
        self.mine.add(key)
        self.jobs[name] = dict(key=key, id=None, place=places[0] if len(places) == 1 else '순찰', sent=time.monotonic(),
                               cancel=False, error='')

    def cancel(self, name):
        job = self.jobs.get(name)
        if job is None:
            return
        job['cancel'] = True
        if job['id']:
            self.cancel_task(job['id'])

    def abandon(self, name):
        """결과를 더 기다리지 않는다. 늦게라도 접수되면 로봇이 움직이지 않게 취소한다."""
        job = self.jobs.pop(name)
        if job['id']:
            self.cancel_task(job['id'])
        else:
            self.abandoned.add(job['key'])

    def cancel_task(self, task_id):
        self._publish({'type': 'cancel_task_request', 'task_id': task_id})

    def seen(self, task_id, name, status='underway'):
        """RMF가 알려 준 작업 상태. 이 노드가 보내지 않은 작업이면 others에 적어 둔다."""
        if status in FINISHED:
            self.finished[task_id] = status
            self.others.pop(task_id, None)
        elif name and task_id not in self.mine and task_id not in self.finished:
            self.others[task_id] = name

    def idle(self, name):
        """로봇에 맡은 작업이 없다. 관제를 다시 켜서 끝났다는 소식 없이 사라진 작업도 여기서 지운다."""
        self.others = {task_id: robot for task_id, robot in self.others.items() if robot != name}

    def results(self):
        """끝난 이동을 (로봇, 상태)로 돌려주고 목록에서 뺀다."""
        done = []
        for name, job in list(self.jobs.items()):
            status = self.finished.pop(job['id'], None)
            if job['error']:
                status = f'요청 거절 ({job["error"]})'
            elif job['id'] is None and time.monotonic() - job['sent'] > RESPONSE_S:
                status = NO_ANSWER
            if status == NO_ANSWER:
                self.abandon(name)
            elif status:
                del self.jobs[name]
            if status:
                done.append((name, status))
        return done

    def _publish(self, request):
        """요청을 보내고, 답을 알아볼 요청 ID를 돌려준다."""
        key = 'formation_' + uuid.uuid4().hex
        self.publisher.publish(ApiRequest(request_id=key, json_msg=json.dumps(request)))
        return key

    def _response(self, msg):
        if msg.request_id in self.abandoned:
            self.abandoned.discard(msg.request_id)
            reply = json.loads(msg.json_msg)
            if reply.get('success'):
                self.cancel_task(reply['state']['booking']['id'])
            return
        for name, job in self.jobs.items():
            if job['key'] != msg.request_id:
                continue
            reply = json.loads(msg.json_msg)
            if not reply.get('success'):
                job['error'] = json.dumps(reply.get('errors'), ensure_ascii=False)
                return
            job['id'] = reply['state']['booking']['id']
            self.mine.add(job['id'])
            if job['cancel']:  # 접수 전에 취소를 결정한 경우
                self.cancel(name)
            return

    def _update(self, msg):
        data = json.loads(msg.data)['data']
        if data.get('status'):
            self.seen(data['booking']['id'], (data.get('assigned_to') or {}).get('name'), data['status'])


class TaskNode:
    def __init__(self, names, domains, config, settings, graph, log_dir):
        self.names = names
        self.logic = FormationTask(names, Ring(graph, settings['direction']), {**config, **settings})
        self.node = rclpy.create_node('formation_task')
        self.rmf = RmfTasks(self.node)
        self.inbox = SimpleQueue()
        self.links = {n: RobotLink(n, d, self.inbox) for n, d in zip(names, domains)}
        self.hint = self.node.create_publisher(String, '/formation/fleet_hint', 10)
        self.reply = self.node.create_publisher(String, '/formation/task_reply', 10)
        self.node.create_subscription(String, '/formation/task_command', self._command, 10)
        self.node.create_subscription(FleetState, '/fleet_states', self._fleet, 10)
        self.fleet_seen = None
        self.fleet_robots = set()
        self.began = time.monotonic()

        log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.files = [open(log_dir / f'{stamp}_task_{kind}.csv', 'w', newline='', encoding='utf-8')
                      for kind in ('events', 'states')]
        self.events, self.states = (csv.writer(f) for f in self.files)
        self.events.writerow(['경과 s', '로봇', '내용'])
        self.states.writerow(['경과 s', '로봇', '상태', '순번', '배터리 %', 'x', 'y', 'yaw', '이동 목적지',
                              '앞 로봇 간격 m'])
        self.say('', f'로그 {log_dir / stamp}_task_*.csv')

    def say(self, name, text):
        elapsed = time.monotonic() - self.began
        print(f'{elapsed:7.1f}s {name or "편대":8} {text}', flush=True)
        self.events.writerow([f'{elapsed:.1f}', name, text])
        self.files[0].flush()

    def _fleet(self, msg):
        if msg.name == 'waffle':
            self.fleet_seen = time.monotonic()
            self.fleet_robots = {r.name for r in msg.robots}
            for robot in msg.robots:
                if robot.task_id:  # 이 노드를 켜기 전에 시작한 작업은 여기서만 보인다
                    self.rmf.seen(robot.task_id, robot.name)
                else:
                    self.rmf.idle(robot.name)

    def fleet_alive(self):
        return self.fleet_seen is not None and time.monotonic() - self.fleet_seen <= FLEET_STALE_S

    def outside_tasks(self):
        """참가 로봇이 하고 있는, 이 노드가 보내지 않은 작업 {작업 ID: 로봇 이름}"""
        return {task_id: name for task_id, name in self.rmf.others.items() if name in self.names}

    def _stop_outside_tasks(self):
        """편대 주행 중에 다른 곳에서 이동을 보내면 순번과 간격이 깨지므로 취소하고 편대를 멈춘다."""
        outside = self.outside_tasks()
        if not outside:
            return
        self.logic.request('stop')
        for task_id, name in outside.items():
            self.rmf.cancel_task(task_id)
            self.say(name, f'다른 곳에서 보낸 작업을 취소합니다: {task_id}')
        self.say('', '다른 곳(웹 관제 등)에서 이동을 보내 편대를 멈췄습니다. '
                 '모두 선 뒤 start를 다시 보내세요.')

    def _command(self, msg):
        try:
            data = json.loads(msg.data)
            command, name = data['command'], data.get('robot')
        except (ValueError, KeyError, TypeError):
            return
        missing = set(self.names) - self.fleet_robots
        if command == 'start' and (not self.fleet_alive() or missing):
            ok, text = False, 'fleet.py가 READY인지 확인하세요.'
            if missing:
                text += f' 없는 로봇: {", ".join(sorted(missing))}'
        elif command == 'start' and self.rmf.jobs and not self.logic.running:
            ok, text = False, '가던 로봇이 아직 도착하지 않았습니다. 멈춘 뒤 다시 보내세요.'
        elif command == 'start' and self.outside_tasks():
            busy = ', '.join(sorted(set(self.outside_tasks().values())))
            ok, text = False, f'다른 곳에서 보낸 작업이 진행 중입니다: {busy}. 끝나거나 취소된 뒤 다시 보내세요.'
        else:
            ok, text = self.logic.request(command, name)
        self.say(name or '', f'명령 {command}: {text}')
        self.reply.publish(String(data=json.dumps(
            {'id': data.get('id'), 'ok': ok, 'text': text}, ensure_ascii=False)))

    def apply(self, actions):
        for kind, name, *rest in actions:
            if kind == 'go':
                self.publish_hint()  # 레일을 타는지 관제가 먼저 알게 한다
                self.rmf.go(name, rest[0])
                self.say(name, f'-> {self.rmf.jobs[name]["place"]}')
            elif kind == 'cancel':
                self.rmf.cancel(name)
            elif kind == 'state':
                self.links[name].command.publish(String(data=rest[0]))
            elif kind == 'localize':
                self.say(name, 'AMCL 위치 다시 입력 ({:.2f}, {:.2f}, {:.2f})'.format(*rest[0]))
                self.links[name].localize(rest[0])
            else:
                self.say(name, rest[0])

    def tick(self):
        now = time.monotonic()
        self._read_reports(now)
        for name, status in self.rmf.results():
            self.apply(self.logic.leg_result(name, status))
        if self.logic.running:
            self._stop_outside_tasks()
        if self.logic.running and not self.fleet_alive():
            self.logic.request('stop')
            self.say('', '관제(fleet.py) 상태가 끊겨 멈췄습니다. 관제를 확인한 뒤 start를 다시 보내세요.')
            for name in list(self.rmf.jobs):
                self.rmf.abandon(name)
                self.apply(self.logic.leg_result(name, '중 관제 끊김'))
        self.apply(self.logic.tick(now))

    def _read_reports(self, now):
        """로봇 통신 스레드가 큐에 넣은 상태 보고를 모두 꺼내 반영한다."""
        while not self.inbox.empty():
            name, raw = self.inbox.get_nowait()
            try:
                report = json.loads(raw)
            except ValueError:
                continue
            if valid_report(report) and report['robot'] == name:
                self.logic.report(name, report, now)

    def publish_hint(self):
        self.hint.publish(String(data=json.dumps(self.logic.hint())))

    def write_states(self):
        elapsed = f'{time.monotonic() - self.began:.1f}'
        gaps = self.logic.gaps()
        for name, unit in self.logic.units.items():
            # 아직 모르는 값(None)은 CSV에 빈칸으로 적힌다.
            x, y, yaw = unit.pose or (None, None, None)
            place = self.rmf.jobs[name]['place'] if name in self.rmf.jobs else None
            gap = f'{gaps[name]:.2f}' if name in gaps else None
            self.states.writerow([elapsed, name, unit.state, unit.order, unit.pct, x, y, yaw,
                                  place, gap])
        self.files[1].flush()

    def shutdown(self):
        """진행 중인 이동을 취소하고 끝났는지 최대 8초 확인한다."""
        self.logic.running = False
        if self.rmf.jobs:
            self.say('', f'이동 취소: {", ".join(self.rmf.jobs)}')
        for name in list(self.rmf.jobs):
            self.rmf.cancel(name)
        end = time.monotonic() + 8
        while self.rmf.jobs and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            self.rmf.results()
        if self.rmf.jobs:
            self.say('', f'취소 확인 안 됨: {", ".join(self.rmf.jobs)}. 로봇이 멈췄는지 직접 확인하세요.')
        for link in self.links.values():
            link.close()
        for file in self.files:
            file.close()
        self.node.destroy_node()


def run(args):
    config = load_config(args.config)
    settings = yaml.safe_load(args.settings.read_text(encoding='utf-8'))
    names = select_names(config, args.names)
    domains = args.domains or [config['robots'][n]['domain'] for n in names]
    if len(domains) != len(names):
        raise ValueError('--names와 --domains의 개수가 다릅니다.')
    node = TaskNode(names, domains, config, settings, args.graph, args.log_dir)
    stopping = []
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stopping.append(True))
    node.say('', f'참가 로봇 {" ".join(names)}. start 명령을 기다립니다.')
    next_tick = next_hint = next_row = time.monotonic()
    try:
        while not stopping:
            rclpy.spin_once(node.node, timeout_sec=max(0.0, next_tick - time.monotonic()))
            now = time.monotonic()
            if now < next_tick:
                continue
            next_tick = now + 0.1
            node.tick()
            if now >= next_hint:
                next_hint = now + 0.2
                node.publish_hint()
            if now >= next_row:
                next_row = now + 1.0
                node.write_states()
    finally:
        node.shutdown()


def send(command, robot):
    """실행 중인 run에 명령을 보내고 답을 출력한다."""
    node = rclpy.create_node('formation_task_command_' + uuid.uuid4().hex[:8])
    key, answer = uuid.uuid4().hex, []

    def received(msg):
        data = json.loads(msg.data)
        if data['id'] == key:
            answer.append(data)

    publisher = node.create_publisher(String, '/formation/task_command', 10)
    node.create_subscription(String, '/formation/task_reply', received, 10)
    end = time.monotonic() + 6
    sent = False
    while not answer and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if not sent and publisher.get_subscription_count() and node.count_publishers('/formation/task_reply'):
            time.sleep(0.3)  # 답을 받을 연결까지 맺어지도록 잠깐 기다린다
            publisher.publish(String(data=json.dumps({'id': key, 'command': command, 'robot': robot})))
            sent = True
    node.destroy_node()
    if not answer:
        raise SystemExit('편대 Task 노드의 답이 없습니다. run이 켜져 있는지, ROS_DOMAIN_ID가 같은지 확인하세요.')
    print(answer[0]['text'])
    if not answer[0]['ok']:
        raise SystemExit(1)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest='command', required=True)
    runner = commands.add_parser('run')
    runner.add_argument('--names', nargs='+', help='기본: ROBOTS 환경변수 또는 formation.yaml의 전체')
    runner.add_argument('--domains', type=int, nargs='+')
    runner.add_argument('--graph', type=Path, default=LESSON19 / 'lab_arena.yaml')
    runner.add_argument('--config', type=Path, default=HERE / 'config/formation.yaml')
    runner.add_argument('--settings', type=Path, default=HERE / 'config/task.yaml')
    runner.add_argument('--log-dir', type=Path, default=HERE / 'logs')
    for name in ('start', 'stop'):
        commands.add_parser(name)
    for name in ('leave', 'return'):
        commands.add_parser(name).add_argument('robot')
    args = parser.parse_args()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        if args.command == 'run':
            run(args)
        else:
            send(args.command, getattr(args, 'robot', None))
    except ValueError as exc:
        raise SystemExit(f'[Formation Task] 오류: {exc}') from exc
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
