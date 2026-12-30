"""Gazebo용 모의 Pi: 실물 브링업(robot.launch.py)이 내보내는 것과 같은 토픽을 로봇 도메인에 낸다.

/scan, /odom, odom -> base_footprint -> base_link -> base_scan TF를 내고 /cmd_vel로 바퀴를 돌린다.
map -> odom은 내지 않는다. 실물처럼 AMCL이 라이다와 지도를 맞춰 정한다.
오도메트리는 바퀴 회전으로 계산한 값이고 켤 때마다 0에서 시작한다.
"""

import argparse
import csv
import math
from pathlib import Path
import random
import sys
import time

from geometry_msgs.msg import TransformStamped, TwistStamped
from gz.msgs.odometry_pb2 import Odometry as GzOdometry
from gz.msgs.twist_pb2 import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / '19-open-rmf'))
from arena_scan import scan_ranges  # noqa: E402  (지도 벽과 다른 로봇까지의 거리 계산)
from gazebo_robot import World  # noqa: E402

LIDAR = (-0.024, 0.0, 0.122)    # turtlebot3_waffle_pi.urdf.xacro의 scan_joint
MAX_LINEAR, MAX_ANGULAR = 0.26, 1.82  # hardware_controller_manager.yaml
COMMAND_TIMEOUT_S = 0.5
POSE_STALE_S = 0.4      # Gazebo 위치가 이보다 오래되면 스캔과 위치 기록을 내지 않는다
ODOM_PERIOD_S = 0.02
SCAN_PERIOD_S = 0.1
SCAN_NOISE_M = 0.01


class GazeboPi:
    def __init__(self, name, names, truth):
        self.name = name
        self.truth = csv.writer(truth) if truth else None
        self.world = World(names)
        self.world.wait()
        self.node = rclpy.create_node('gazebo_pi')
        self.origin = None      # 켰을 때의 바퀴 오도메트리
        self.odometry = None
        self.command_at = 0.0
        self.drive = self.world.node.advertise(f'/model/{name}/cmd_vel', Twist)
        self.world.node.subscribe(GzOdometry, f'/model/{name}/odometry', self.receive_odometry)
        self.scan = self.node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.odom = self.node.create_publisher(Odometry, '/odom', 10)
        self.tf = TransformBroadcaster(self.node)
        self.fixed = StaticTransformBroadcaster(self.node)
        self.fixed.sendTransform([self.transform('base_footprint', 'base_link', 0.0, 0.0, 0.01),
                                  self.transform('base_link', 'base_scan', *LIDAR)])
        self.node.create_subscription(TwistStamped, '/cmd_vel', self.velocity, 5)
        self.node.create_timer(ODOM_PERIOD_S, self.publish_odometry)
        self.node.create_timer(SCAN_PERIOD_S, self.publish_scan)

    def transform(self, parent, child, x, y, z=0.0, yaw=0.0):
        tf = TransformStamped()
        tf.header.stamp = self.node.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = parent, child
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.translation.z = z
        tf.transform.rotation.z = math.sin(yaw / 2)
        tf.transform.rotation.w = math.cos(yaw / 2)
        return tf

    def receive_odometry(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.odometry = (p.x, p.y, 2 * math.atan2(q.z, q.w), msg.twist.linear.x, msg.twist.angular.z)

    def velocity(self, msg):
        cmd = Twist()
        cmd.linear.x = max(-MAX_LINEAR, min(MAX_LINEAR, msg.twist.linear.x))
        cmd.angular.z = max(-MAX_ANGULAR, min(MAX_ANGULAR, msg.twist.angular.z))
        self.drive.publish(cmd)
        self.command_at = time.monotonic()

    def publish_odometry(self):
        if time.monotonic() - self.command_at > COMMAND_TIMEOUT_S:
            self.drive.publish(Twist())
        if self.odometry is None:
            return
        x, y, yaw, linear, angular = self.odometry
        if self.origin is None:
            self.origin = (x, y, yaw)
        # 켰을 때의 위치와 방향이 0이 되도록, 움직인 거리를 처음 방향 기준으로 돌려서 나타낸다.
        start_x, start_y, start_yaw = self.origin
        dx, dy = x - start_x, y - start_y
        odom_x = dx * math.cos(start_yaw) + dy * math.sin(start_yaw)
        odom_y = dy * math.cos(start_yaw) - dx * math.sin(start_yaw)
        tf = self.transform('odom', 'base_footprint', odom_x, odom_y, yaw=yaw - start_yaw)
        self.tf.sendTransform(tf)
        odom = Odometry()
        odom.header = tf.header
        odom.child_frame_id = tf.child_frame_id
        odom.pose.pose.position.x = odom_x
        odom.pose.pose.position.y = odom_y
        odom.pose.pose.orientation = tf.transform.rotation
        odom.twist.twist.linear.x = linear
        odom.twist.twist.angular.z = angular
        self.odom.publish(odom)

    def publish_scan(self):
        (x, y, yaw), seen = self.world.poses[self.name]
        if time.monotonic() - seen > POSE_STALE_S:
            return
        if self.truth:
            self.truth.writerow([f'{time.time():.2f}', f'{x:.4f}', f'{y:.4f}', f'{yaw:.4f}'])
        lidar = (x + LIDAR[0] * math.cos(yaw), y + LIDAR[0] * math.sin(yaw), yaw)
        others = [pose for name, (pose, _) in self.world.poses.items() if name != self.name]
        scan = LaserScan()
        scan.header.stamp = self.node.get_clock().now().to_msg()
        scan.header.frame_id = 'base_scan'
        scan.angle_increment = math.tau / 360
        scan.angle_min, scan.angle_max = -math.pi, math.pi - scan.angle_increment
        scan.scan_time = SCAN_PERIOD_S
        scan.range_min, scan.range_max = 0.08, 5.0
        scan.ranges = [r + random.gauss(0.0, SCAN_NOISE_M) if math.isfinite(r) else r
                       for r in scan_ranges(lidar, others)]
        self.scan.publish(scan)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--name', required=True)
    parser.add_argument('--names', nargs='+', required=True, help='월드에 있는 모든 로봇')
    parser.add_argument('--truth', type=Path, help='Gazebo의 실제 위치를 기록할 CSV')
    args = parser.parse_args()
    rclpy.init(args=[])
    truth = open(args.truth, 'a', buffering=1, encoding='utf-8') if args.truth else None
    pi = GazeboPi(args.name, args.names, truth)
    try:
        rclpy.spin(pi.node)
    except KeyboardInterrupt:
        pass
    finally:
        pi.drive.publish(Twist())


if __name__ == '__main__':
    main()
