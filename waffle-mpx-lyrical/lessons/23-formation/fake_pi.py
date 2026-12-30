"""모의 Pi: 모의 로봇의 위치를 로봇 도메인의 TF로 옮기고 배터리를 흉내 낸다.

실물에서 브링업과 Nav2가 하는 일(map -> base_link)을 대신하므로 state_node.py를 그대로 시험할 수 있다.
"""

import argparse
import json
import math
import time

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float32, String
from tf2_ros import TransformBroadcaster


class FakePi:
    def __init__(self, name, domain, pct, args):
        self.pct = pct
        self.args = args
        self.context = Context()
        self.context.init(args=[], domain_id=domain)
        self.node = Node(f'{name}_fake_pi', context=self.context)
        self.tf = None if args.battery_only else TransformBroadcaster(self.node)
        self.battery = self.node.create_publisher(Float32, '/formation/battery_sim', 10)
        self.node.create_subscription(String, '/formation/state', self.report, 10)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.pose = None
        self.charging_since = None

    def report(self, msg):
        charging = json.loads(msg.data)['state'] == 'CHARGING'
        if not charging:
            self.charging_since = None
        elif self.charging_since is None:
            self.charging_since = time.monotonic()

    def step(self, dt):
        self.executor.spin_once(timeout_sec=0)
        if self.charging_since is None:
            self.pct = max(0.0, self.pct - self.args.drain * dt)
        elif time.monotonic() - self.charging_since > self.args.swap_after:
            self.pct = 100.0  # 배터리 교체 완료
        self.battery.publish(Float32(data=self.pct))
        if self.pose is None or self.tf is None:
            return
        x, y, yaw = self.pose
        tf = TransformStamped()
        tf.header.stamp = self.node.get_clock().now().to_msg()
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.rotation.z = math.sin(yaw / 2)
        tf.transform.rotation.w = math.cos(yaw / 2)
        self.tf.sendTransform(tf)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--names', nargs='+', required=True)
    parser.add_argument('--domains', type=int, nargs='+', required=True)
    parser.add_argument('--pct', type=float, nargs='+', required=True, help='로봇별 시작 잔량(%%)')
    parser.add_argument('--drain', type=float, default=0.1, help='1초에 줄어드는 잔량(%%)')
    parser.add_argument('--swap-after', type=float, default=20.0, help='충전 위치 도착 뒤 교체까지 걸리는 시간(초)')
    parser.add_argument('--battery-only', action='store_true',
                        help='위치는 내지 않는다 (Gazebo에서는 AMCL이 낸다)')
    args = parser.parse_args()
    rclpy.init(args=[])  # 위치는 RMF 도메인에서 받는다
    node = rclpy.create_node('fake_pi')
    pis = {n: FakePi(n, d, p, args) for n, d, p in zip(args.names, args.domains, args.pct)}

    def moved(msg):  # train_fleet.py가 모의 주행일 때 보낸다
        for name, pose in json.loads(msg.data).items():
            if name in pis:
                pis[name].pose = pose

    node.create_subscription(String, '/formation/mock_poses', moved, 10)
    last = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now - last >= 0.1:
                for pi in pis.values():
                    pi.step(now - last)
                last = now
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
