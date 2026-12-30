"""19강 관제(fleet.py)에 기차식 주행을 더해 실행한다. 옵션은 fleet.py와 같고, fleet.py는 고치지 않는다.

편대에 있는 로봇은 Nav2 목표 대신 레일을 따라 달린다(train_control.py). 선두는 RMF가 다음 지점을 허락한
만큼만 가고, 지나면 도착으로 알린다. 충전 위치를 오갈 때는 지금까지처럼 Nav2가 움직인다.
속도 명령은 Nav2가 쓰는 /cmd_vel_nav로 보내므로 Nav2의 충돌 감시(collision_monitor)를 그대로 거친다.
"""

import json
import math
from pathlib import Path
import sys
import tempfile
import threading
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / '19-open-rmf'))

from geometry_msgs.msg import TwistStamped  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from tf2_ros import TransformException  # noqa: E402
import yaml  # noqa: E402

import fleet  # noqa: E402  (19강)
import mock_robot  # noqa: E402  (19강)
import nav2_robot  # noqa: E402  (19강)
from ring import Ring  # noqa: E402
from train_control import Car, ON_RAIL_M, PERIOD_S, plan, wall_shift  # noqa: E402

HINT_STALE_S = 2.0   # 편대 노드의 지시가 이보다 오래되면 모두 세운다
POSE_STALE_S = 0.7   # 위치나 라이다가 이보다 오래된 로봇과 그 뒤 로봇은 세운다
SHIFT_BLEND = 0.4    # 라이다 보정값을 새 값으로 바꾸는 비율 (흔들림을 줄인다)
HOLD_S = 1.0         # RMF 일정표에 '지금 여기 있다'고 알리는 시간
ARRIVE_M = 0.30      # 다음 지점이 이만큼 남으면 도착으로 알려, 서지 않고 이어 달린다


class Rider:
    """fleet.py가 쓰는 로봇 클래스에 '레일 타기'를 더한다.

    fleet.py의 주 스레드와 20 Hz 주행 스레드가 같이 쓰므로, goal은 한 번 읽어서 쓴다.
    """

    ring = None  # main()이 넣는다
    shift = 0.0  # 벽을 피해 레일을 옆으로 옮길 거리(m)

    def __init__(self, *args):
        self.riding = False
        self.goal = None        # 레일을 타는 동안 RMF가 허락한 다음 지점
        self.rail_speed = 0.0   # 직전에 보낸 속도
        super().__init__(*args)

    @property
    def driving(self):
        """Nav2(또는 모의 주행)가 움직이고 있다."""
        return super().busy

    @property
    def busy(self):
        return self.goal is not None or self.driving

    def start(self, target):
        if self.riding:
            self.goal = target
        else:
            super().start(target)

    def cancel(self):
        self.goal = None
        super().cancel()

    def ride(self, riding):
        if self.riding and not riding:
            self.goal = None  # RMF의 지시가 남아 있으면 fleet.py가 Nav2로 다시 보낸다
            self.move(0.0, 0.0)
        self.riding = riding

    def to_goal(self):
        """RMF가 허락한 지점까지 레일을 따라 남은 거리(m). 허락이 없거나 레일 밖의 지점이면 None."""
        goal = self.goal
        if goal is None:
            return None
        s, off = self.ring.project(goal[:2])
        return self.ring.offset(self.ring.project(self.pose[:2])[0], s) if off <= ON_RAIL_M else None

    def poll(self):
        """도착했으면 True. fleet.py가 RMF에 알리고 다음 지점을 받아 온다."""
        if self.goal is None:
            return super().poll()
        left = self.to_goal()
        if left is not None and left <= ARRIVE_M:
            self.goal = None
            return True
        return False


class Nav2Rider(Rider, nav2_robot.Nav2Robot):
    def __init__(self, *args):
        super().__init__(*args)
        self.command = self.node.create_publisher(TwistStamped, '/cmd_vel_nav', 10)
        self.scan_seen = -math.inf
        self.node.create_subscription(LaserScan, '/scan_filtered', self.see_walls, qos_profile_sensor_data)

    def see_walls(self, scan):
        try:
            tf = self.buffer.lookup_transform('base_link', scan.header.frame_id, Time())
        except TransformException:
            return
        q, p = tf.transform.rotation, tf.transform.translation
        turn = 2 * math.atan2(q.z, q.w)
        points = []
        for i, r in enumerate(scan.ranges):
            if scan.range_min <= r <= 1.0:  # 가까운 벽만 필요하다. 못 잰 방향(inf, nan)도 여기서 빠진다
                angle = turn + scan.angle_min + i * scan.angle_increment
                points.append((p.x + r * math.cos(angle), p.y + r * math.sin(angle)))
        self.shift += SHIFT_BLEND * (wall_shift(points) - self.shift)
        self.scan_seen = time.monotonic()

    def now_pose(self):
        """지금 위치. 위치나 라이다가 오래됐으면 None."""
        if time.monotonic() - self.scan_seen > POSE_STALE_S:
            return None
        try:
            tf = self.buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        stamp = tf.header.stamp
        age = self.node.get_clock().now().nanoseconds * 1e-9 - (stamp.sec + stamp.nanosec * 1e-9)
        p, q = tf.transform.translation, tf.transform.rotation
        return (p.x, p.y, 2 * math.atan2(q.z, q.w)) if age <= POSE_STALE_S else None

    def move(self, speed, turn):
        self.rail_speed = speed
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = float(speed), float(turn)
        self.command.publish(msg)


class MockRider(Rider, mock_robot.MockRobot):
    def now_pose(self):
        return self.actual

    def move(self, speed, turn):
        self.rail_speed = speed
        x, y, yaw = self.actual
        yaw += turn * PERIOD_S
        self.actual = (x + speed * math.cos(yaw) * PERIOD_S, y + speed * math.sin(yaw) * PERIOD_S, yaw)


class TrainHint(fleet.FormationHint):
    """formation_task.py의 지시에서 기차 순서를 받아 20 Hz로 로봇을 움직인다."""

    def __init__(self, node, names):
        self.train = None
        self.train_seen = -math.inf
        self.thread = None
        self.done = threading.Event()
        TrainHint.current = self
        self.positions = node.create_publisher(String, '/formation/mock_poses', 10)
        super().__init__(node, names)

    def update(self, msg):
        super().update(msg)
        try:
            train = json.loads(msg.data)['train']
            if not self.names.issuperset(train['order']):
                raise ValueError('참가하지 않는 로봇')
        except (ValueError, TypeError, KeyError) as exc:
            print(f'/formation/fleet_hint 형식 오류: {exc}', flush=True)
            return
        self.train, self.train_seen = train, time.monotonic()

    def apply(self, robots):
        super().apply(robots)
        for robot in robots:
            # RMF 작업 없이 레일을 따라가는 로봇은 일정표에 옛 자리로 남는다. 지금 자리를 알려야
            # 선두가 이미 지나간 로봇을 기다리지 않는다.
            handle = robot.handle.more()
            if handle is not None and not robot.task and not robot.offline:
                handle.unstable_declare_holding('L1', list(robot.drive.pose), HOLD_S)
        if self.thread is None:
            self.thread = threading.Thread(target=self.spin, args=(robots,), daemon=True)
            self.thread.start()

    def spin(self, robots):
        drives = {r.name: r.drive for r in robots}
        due = time.monotonic()
        while not self.done.is_set():
            due = max(due + PERIOD_S, time.monotonic())
            time.sleep(max(0.0, due - time.monotonic()))
            try:
                self.step(drives)
            except Exception as exc:  # 계산이 실패하면 명령이 끊겨 1초 안에 모두 선다 (velocity_smoother)
                print(f'기차 주행 오류: {exc!r}', flush=True)
                time.sleep(1.0)

    def halt(self, robots):
        """관제를 끌 때 레일을 타던 로봇을 바로 세운다."""
        self.done.set()
        if self.thread:
            self.thread.join()
        for robot in robots:
            robot.drive.ride(False)

    def step(self, drives):
        if any(isinstance(drive, MockRider) for drive in drives.values()):
            self.positions.publish(String(data=json.dumps({n: d.actual for n, d in drives.items()})))
        train = self.train
        if train is None:
            return
        for name, drive in drives.items():
            drive.ride(name in train['order'])
        # Nav2가 아직 움직이는 로봇은 멈출 때까지 기다린다.
        order = [n for n in train['order'] if not drives[n].driving]
        poses = {name: drive.now_pose() for name, drive in drives.items()}
        moving = train['moving'] and time.monotonic() - self.train_seen <= HINT_STALE_S
        lost = next((i for i, n in enumerate(order) if poses[n] is None), len(order))
        ready = order[:lost] if moving else []
        cars = {n: Car(pose, drives[n].rail_speed if n in order else 0.0, drives[n].shift)
                for n, pose in poses.items() if pose is not None}
        commands = {}
        if ready:
            limit = drives[ready[0]].to_goal() or 0.0
            commands = plan(Rider.ring, train['settings'], ready, cars, limit,
                            train['waiting'], train['stay'])
        for name in order:
            drives[name].move(*commands.get(name, (0.0, 0.0)))


def main():
    args = fleet.options()
    direction = yaml.safe_load((HERE / 'config/task.yaml').read_text(encoding='utf-8'))['direction']
    Rider.ring = Ring(args.graph, direction)
    fleet.FormationHint = TrainHint
    cancel_all = fleet.cancel_all

    def stop_all(robots):
        TrainHint.current.halt(robots)
        cancel_all(robots)

    fleet.cancel_all = stop_all
    fleet.MockRobot = MockRider
    nav2_robot.Nav2Robot = Nav2Rider
    with tempfile.TemporaryDirectory() as folder:
        # RMF도 레일과 같은 길을 알아야 선두가 경로를 벗어났다고 보지 않는다.
        args.graph = Path(folder) / 'train_graph.yaml'
        args.graph.write_text(yaml.safe_dump(Rider.ring.rmf_graph(), allow_unicode=True), encoding='utf-8')
        fleet.options = lambda: args
        fleet.main()


if __name__ == '__main__':
    main()
