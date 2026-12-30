"""모의 RMF 시험용: /fleet_states를 받아 각 로봇 도메인에 상태와 모의 라이다 점을 발행한다."""

import argparse
import json
import signal
import threading
import time

from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rmf_fleet_msgs.msg import FleetState
from std_msgs.msg import String

from arena import load_arena
from mock_scan import MockLidar, mock_obstacle
from scan_points import scan_json

PUBLISH_HZ = 5
FLEET_STALE_S = 3.0
START_BATTERY_PCT = 80.0
BATTERY_DROP_PER_S = 0.05


class MockStateBridge:
    def __init__(self, rmf_domain, names, domains):
        self.names = list(names)
        self.start = time.monotonic()
        self.fleet = None
        arena = load_arena()
        self.lidar = MockLidar(arena['walls'], arena['bounds'])

        self.context = Context()
        self.context.init(args=[], domain_id=rmf_domain)
        self.node = Node('formation_mock_state_rmf', context=self.context)
        self.node.create_subscription(FleetState, '/fleet_states', self._fleet, 10)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

        self.publishers = {}
        for name, domain in zip(self.names, domains):
            ctx = Context()
            ctx.init(args=[], domain_id=domain)
            node = Node(f'{name}_formation_mock_state', context=ctx)
            self.publishers[name] = (ctx, node, node.create_publisher(String, '/formation/state', 10),
                                     node.create_publisher(String, '/formation/scan', qos_profile_sensor_data))

    def _fleet(self, msg):
        if msg.name != 'waffle':
            return
        positions = {r.name: (float(r.location.x), float(r.location.y), float(r.location.yaw)) for r in msg.robots}
        self.fleet = (time.monotonic(), positions)

    def publish(self):
        now = time.monotonic()
        if self.fleet is None or now - self.fleet[0] > FLEET_STALE_S:
            return
        positions = self.fleet[1]
        battery = max(0.0, START_BATTERY_PCT - BATTERY_DROP_PER_S * (now - self.start))
        for idx, name in enumerate(self.names, start=1):
            xy = positions.get(name)
            if xy is None:
                continue
            payload = {
                'robot': name,
                'state': 'FORMATION',
                'order': idx,
                'target': self.names[idx - 2] if idx > 1 else '',
                'battery_pct': round(battery, 1),
                'battery_simulated': True,
                'x': round(xy[0], 4),
                'y': round(xy[1], 4),
                'yaw': round(xy[2], 4),
            }
            _ctx, _node, pub, scan_pub = self.publishers[name]
            pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
            others = [p[:2] for n, p in positions.items() if n != name]
            points = self.lidar.points(*xy, others, mock_obstacle(now - self.start))
            scan_pub.publish(String(data=scan_json(name, True, points)))

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=2.0)
        self.node.destroy_node()
        self.context.try_shutdown()
        for ctx, node, _pub, _scan in self.publishers.values():
            node.destroy_node()
            ctx.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description='모의 RMF 편대 상태 발행')
    parser.add_argument('--rmf-domain', type=int, required=True)
    parser.add_argument('--names', nargs='+', required=True)
    parser.add_argument('--domains', nargs='+', type=int, required=True)
    args = parser.parse_args()
    if len(args.names) != len(args.domains):
        parser.error('--names와 --domains의 개수는 같아야 합니다.')
    if len(set(args.names)) != len(args.names) or len(set(args.domains)) != len(args.domains):
        parser.error('이름 또는 도메인이 중복되었습니다.')

    bridge = MockStateBridge(args.rmf_domain, args.names, args.domains)
    stopping = [False]

    def on_signal(signum, frame):
        stopping[0] = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    print(f'[모의 RMF 상태] 시작: RMF 도메인 {args.rmf_domain}, 로봇 {args.names}', flush=True)
    try:
        period = 1.0 / PUBLISH_HZ
        next_tick = time.monotonic()
        while not stopping[0]:
            bridge.publish()
            next_tick += period
            time.sleep(max(0.0, next_tick - time.monotonic()))
            if next_tick < time.monotonic() - period:
                next_tick = time.monotonic()
    finally:
        bridge.close()
    print('[모의 RMF 상태] 종료', flush=True)


if __name__ == '__main__':
    main()
