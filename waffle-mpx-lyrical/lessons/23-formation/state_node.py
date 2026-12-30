"""Pi에서 실행하는 편대 상태 발행 노드: 소속 교환, 배터리, 위치, 순번 보고를 담당한다."""

import argparse
import collections
import json
import math
import os
import signal
import sys
import threading
import time
import uuid
from pathlib import Path

import tf2_ros
import yaml
from control_msgs.msg import Float64Values
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

from formation_config import load as load_config, select as select_names
from membership import Membership, battery_percent
from scan_points import project, scan_json

HERE = Path(__file__).resolve().parent

PUBLISH_HZ = 5.0
SCAN_PERIOD_S = 0.15  # 5~10 Hz 라이다에서 초당 4~5번 보낸다
SCAN_WAIT_S = 0.5  # 스캔 시각의 위치 변환을 기다리는 시간
DUPLICATE_WINDOW_S = 2.0
DUPLICATE_LOG_INTERVAL_S = 5.0
BATTERY_AVG_WINDOW_S = 5.0
BATTERY_STALE_S = 3.0
BATTERY_WARN_INTERVAL_S = 30.0
POSE_MIN_AGE_S = -0.5
POSE_MAX_AGE_S = 2.0
BATTERY_CUTOFF_WARN_OFFSET_V = 0.2
PEER_MISMATCH_LOG_INTERVAL_S = 5.0
READY_WARN_DELAY_S = 10.0
READY_WARN_INTERVAL_S = 10.0


def fail(message):
    print(f'[Formation] 오류: {message}', file=sys.stderr, flush=True)
    raise SystemExit(1)


class FormationStateNode:
    """자기 도메인과 공유 도메인에 각각 독립 Context/Node를 두고 상태를 교환한다."""

    def __init__(self, name, names, simulate_battery, config_path):
        if not name:
            fail('--name 또는 환경변수 WAFFLE_NAME을 지정하세요.')

        try:
            self.config = load_config(config_path)
        except ValueError as exc:
            fail(str(exc))

        try:
            self.names = select_names(self.config, names)
        except ValueError as exc:
            fail(str(exc))

        if name not in self.config['robots']:
            fail(f'설정에 없는 로봇 이름입니다: {name}')
        if name not in self.names:
            fail(f'--name({name})이 참가 로봇 목록({self.names})에 없습니다.')

        expected_domain = self.config['robots'][name]['domain']
        raw_domain = os.environ.get('ROS_DOMAIN_ID')
        try:
            env_domain = int(str(raw_domain).strip()) if raw_domain is not None else None
        except ValueError:
            env_domain = None
        if env_domain != expected_domain:
            fail(f'ROS_DOMAIN_ID={raw_domain!r}가 {name}의 도메인 {expected_domain}과 다릅니다. '
                 f'pi.bash로 환경을 맞추세요.')

        peer_domain = self.config['peer_domain']
        rmf_domain = self.config['rmf_domain']
        name_domains = [self.config['robots'][n]['domain'] for n in self.names]
        if peer_domain in name_domains or peer_domain == rmf_domain:
            fail(f'peer_domain({peer_domain})이 참가 로봇 도메인({name_domains}) 또는 '
                 f'rmf_domain({rmf_domain})과 겹칩니다.')

        self.name = name
        self.simulate_battery = bool(simulate_battery)
        self.peer_domain = peer_domain
        self.empty_v = float(self.config['battery_empty_v'])
        self.full_v = float(self.config['battery_full_v'])
        self.motor_cutoff_v = float(self.config['motor_cutoff_v'])

        self.boot_id = uuid.uuid4().hex
        self.membership = Membership(name, self.names)
        self.stop_event = threading.Event()

        self.battery_samples = collections.deque()
        self.last_bat_rx_mono = None
        self.last_low_v_warn_mono = -1e9
        self.battery_sim_pct = None

        self.last_dup_mono = None
        self.last_dup_log_mono = -1e9
        self.last_peer_mismatch_mono = -1e9
        self.ready_printed = False
        self.start_mono = time.monotonic()
        self.last_ready_warn_mono = self.start_mono

        self.ctx_own = Context()
        self.ctx_own.init(args=[], domain_id=expected_domain)
        self.node = Node(f'{name}_formation_state', context=self.ctx_own)

        peer_peers_env = os.environ.get('FORMATION_PEERS', '')
        self.peer_targets = peer_peers_env
        self.ctx_peer, self.peer_node = self._init_peer_context(peer_domain)

        self.pub_state = self.node.create_publisher(String, '/formation/state', 10)
        self.sub_cmd = self.node.create_subscription(
            String, '/formation/set_state', self._on_set_state, 10)
        if self.simulate_battery:
            self.sub_bat_sim = self.node.create_subscription(
                Float32, '/formation/battery_sim', self._on_battery_sim, 10)
        else:
            self.sub_bat = self.node.create_subscription(
                Float64Values, '/battery_interface_broadcaster/values', self._on_battery, 10)

        # 화면 표시용 라이다 점. 주행에는 쓰지 않는다.
        self.scan = None
        self.scan_rx_mono = 0.0
        self.pub_scan = self.node.create_publisher(
            String, '/formation/scan', qos_profile_sensor_data)
        self.sub_scan = self.node.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.node)

        self.pub_peer = self.peer_node.create_publisher(String, '/formation/peers', 10)
        self.sub_peer = self.peer_node.create_subscription(
            String, '/formation/peers', self._on_peer, 10)

        self.exec_own = SingleThreadedExecutor(context=self.ctx_own)
        self.exec_own.add_node(self.node)
        self.exec_peer = SingleThreadedExecutor(context=self.ctx_peer)
        self.exec_peer.add_node(self.peer_node)

        signal.signal(signal.SIGINT, self._on_signal)
        signal.signal(signal.SIGTERM, self._on_signal)

        mode_text = '모의' if self.simulate_battery else '실측'
        peers_text = self.peer_targets if self.peer_targets else '(비어 있음)'
        print(f'[Formation] 시작: 이름={self.name} 도메인={expected_domain} '
              f'공유도메인={self.peer_domain} 배터리={mode_text}', flush=True)
        print(f'[Formation] 참가 로봇: {" ".join(self.names)}', flush=True)
        print(f'[Formation] 공유 통신 대상 주소: {peers_text}', flush=True)
        if not self.peer_targets and len(self.names) > 1:
            print('[Formation] 경고: FORMATION_PEERS가 비어 있고 참가 로봇이 2대 이상입니다. '
                  '같은 컴퓨터 안에서만 공유됩니다.', flush=True)

    def _init_peer_context(self, peer_domain):
        """공유 도메인 Context/Node를 피어 전용 환경으로 초기화한다."""
        env_keys = ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_STATIC_PEERS')
        saved = {key: os.environ.get(key) for key in env_keys}
        had = {key: key in os.environ for key in env_keys}
        try:
            os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
            os.environ['ROS_STATIC_PEERS'] = os.environ.get('FORMATION_PEERS', '')
            ctx = Context()
            ctx.init(args=[], domain_id=peer_domain)
            node = Node(f'{self.name}_formation_peer', context=ctx)
            return ctx, node
        finally:
            for key in env_keys:
                if had[key]:
                    os.environ[key] = saved[key]
                else:
                    os.environ.pop(key, None)

    def _on_signal(self, signum, frame):
        self.stop_event.set()

    def _on_peer(self, msg):
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        sender = data.get('from')
        boot = data.get('boot')
        records = data.get('records')

        if sender == self.name:
            if boot != self.boot_id:
                now = time.monotonic()
                self.last_dup_mono = now
                if now - self.last_dup_log_mono >= DUPLICATE_LOG_INTERVAL_S:
                    self.node.get_logger().error(
                        f'같은 이름의 노드가 중복 실행 중입니다: {self.name} '
                        f'(내 boot={self.boot_id}, 수신 boot={boot})')
                    self.last_dup_log_mono = now
            return

        merged = self.membership.merge(sender, records)
        if not merged and isinstance(sender, str) and sender:
            now = time.monotonic()
            if now - self.last_peer_mismatch_mono >= PEER_MISMATCH_LOG_INTERVAL_S:
                self.node.get_logger().warning(
                    f'동료의 참가 로봇 명단이 다르거나 메시지 형식이 틀립니다: {sender}')
                self.last_peer_mismatch_mono = now

    def _on_battery(self, msg):
        if not msg.values:
            return
        v = float(msg.values[0])
        now = time.monotonic()
        self.last_bat_rx_mono = now
        if math.isfinite(v):
            self.battery_samples.append((now, v))
            while self.battery_samples and now - self.battery_samples[0][0] > BATTERY_AVG_WINDOW_S:
                self.battery_samples.popleft()

    def _on_battery_sim(self, msg):
        v = float(msg.data)
        if math.isfinite(v) and 0.0 <= v <= 100.0:
            self.battery_sim_pct = v

    def _on_set_state(self, msg):
        cmd = msg.data.strip()
        ok, reason = self.membership.request(cmd)
        if ok:
            self.node.get_logger().info(f'상태 명령 적용 ({cmd}): {reason}')
        else:
            self.node.get_logger().warning(f'상태 명령 거부 ({cmd}): {reason}')

    def _battery_state(self, now):
        if self.simulate_battery:
            return self.battery_sim_pct, True

        while self.battery_samples and now - self.battery_samples[0][0] > BATTERY_AVG_WINDOW_S:
            self.battery_samples.popleft()
        if (not self.battery_samples or self.last_bat_rx_mono is None
                or now - self.last_bat_rx_mono > BATTERY_STALE_S):
            return None, False

        avg_v = sum(v for _, v in self.battery_samples) / len(self.battery_samples)
        if avg_v <= self.motor_cutoff_v + BATTERY_CUTOFF_WARN_OFFSET_V:
            if now - self.last_low_v_warn_mono >= BATTERY_WARN_INTERVAL_S:
                self.node.get_logger().warning(
                    f'배터리 전압 저하: 5초 평균 {avg_v:.2f} V '
                    f'<= {self.motor_cutoff_v + BATTERY_CUTOFF_WARN_OFFSET_V:.2f} V (모터 차단 위험)')
                self.last_low_v_warn_mono = now
        pct = battery_percent(avg_v, self.empty_v, self.full_v)
        if pct is not None:
            pct = round(pct, 1)
        return pct, False

    def _lookup_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except Exception:
            return None, None, None

        stamp_ns = int(tf.header.stamp.sec) * 1_000_000_000 + int(tf.header.stamp.nanosec)
        now_ns = self.node.get_clock().now().nanoseconds
        age = (now_ns - stamp_ns) * 1e-9
        if not math.isfinite(age) or not POSE_MIN_AGE_S <= age <= POSE_MAX_AGE_S:
            return None, None, None

        t = tf.transform.translation
        q = tf.transform.rotation
        x, y = float(t.x), float(t.y)
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return None, None, None
        return round(x, 4), round(y, 4), round(yaw, 4)

    def _on_scan(self, msg):
        now = time.monotonic()
        waiting = self.scan is not None and now - self.scan_rx_mono < SCAN_WAIT_S
        if not waiting and now - self.scan_rx_mono >= SCAN_PERIOD_S:
            self.scan, self.scan_rx_mono = msg, now

    def _publish_scan(self, now):
        """스캔을 찍은 시각의 위치로 바꿔 보낸다. 그래야 회전 중에도 점이 번지지 않는다."""
        if self.scan is None:
            return
        msg = self.scan
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', msg.header.frame_id, Time.from_msg(msg.header.stamp)).transform
        except Exception:
            if now - self.scan_rx_mono >= SCAN_WAIT_S:
                self.scan = None
            return
        self.scan = None
        q = tf.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        points = project(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
                         msg.range_max, tf.translation.x, tf.translation.y, yaw)
        self.pub_scan.publish(String(data=scan_json(self.name, False, points)))

    def _publish_all(self, now):
        state = self.membership.records[self.name]['state']
        order, target = self.membership.order_target()
        if self.last_dup_mono is not None and now - self.last_dup_mono < DUPLICATE_WINDOW_S:
            order, target = None, None

        battery_pct, simulated = self._battery_state(now)
        x, y, yaw = self._lookup_pose()

        payload = {
            'robot': self.name,
            'state': state,
            'order': order,
            'target': target,
            'battery_pct': battery_pct,
            'battery_simulated': simulated,
            'x': x,
            'y': y,
            'yaw': yaw,
        }
        self.pub_state.publish(String(data=json.dumps(payload, ensure_ascii=False)))

        peer_payload = {
            'from': self.name,
            'boot': self.boot_id,
            'records': {k: dict(v) for k, v in self.membership.records.items()},
        }
        self.pub_peer.publish(String(data=json.dumps(peer_payload, ensure_ascii=False)))

    def _warn_not_ready(self, now):
        if self.membership.ready or now - self.start_mono < READY_WARN_DELAY_S:
            return
        if now - self.last_ready_warn_mono < READY_WARN_INTERVAL_S:
            return
        missing = [n for n in self.names if n != self.name and n not in self.membership.heard]
        if missing:
            self.node.get_logger().warning(
                f'아직 소속 기록을 받지 못한 로봇: {", ".join(missing)}')
            self.last_ready_warn_mono = now

    def spin(self):
        period = 1.0 / PUBLISH_HZ
        next_pub = time.monotonic()
        try:
            while not self.stop_event.is_set():
                for _ in range(10):
                    self.exec_own.spin_once(timeout_sec=0.005)
                for _ in range(5):
                    self.exec_peer.spin_once(timeout_sec=0.005)

                if not self.ready_printed and self.membership.ready:
                    print(f'[Formation] ready: 모든 동료에게서 소속 기록을 수신해 순번 결정 가능 '
                          f'({self.name})', flush=True)
                    self.ready_printed = True

                now = time.monotonic()
                self._warn_not_ready(now)
                self._publish_scan(now)
                if now >= next_pub:
                    self._publish_all(now)
                    next_pub += period
                    if next_pub <= now:
                        next_pub = now + period
        except KeyboardInterrupt:
            pass
        finally:
            self.close()

    def close(self):
        for ex in (getattr(self, 'exec_own', None), getattr(self, 'exec_peer', None)):
            if ex is not None:
                try:
                    ex.shutdown()
                except Exception:
                    pass
        for node in (getattr(self, 'node', None), getattr(self, 'peer_node', None)):
            if node is not None:
                try:
                    node.destroy_node()
                except Exception:
                    pass
        for ctx in (getattr(self, 'ctx_own', None), getattr(self, 'ctx_peer', None)):
            if ctx is not None:
                ctx.try_shutdown()


def parse_args():
    parser = argparse.ArgumentParser(description='Pi 편대 상태 발행 노드')
    parser.add_argument('--name', default=os.environ.get('WAFFLE_NAME'),
                        help='로봇 이름 (기본: 환경변수 WAFFLE_NAME)')
    parser.add_argument('--names', nargs='+', default=None,
                        help='초기 순번 순서의 로봇 이름 목록 (기본: ROBOTS 환경변수 또는 설정 전체)')
    parser.add_argument('--simulate-battery', action='store_true',
                        help='실측 배터리 대신 /formation/battery_sim 값을 사용')
    parser.add_argument('--config', type=Path, default=HERE / 'config' / 'formation.yaml',
                        help='formation.yaml 경로')
    return parser.parse_args()


def main():
    args = parse_args()
    node = FormationStateNode(args.name, args.names, args.simulate_battery, args.config)
    try:
        node.spin()
    finally:
        node.close()
    print('[Formation] 종료', flush=True)


if __name__ == '__main__':
    main()
