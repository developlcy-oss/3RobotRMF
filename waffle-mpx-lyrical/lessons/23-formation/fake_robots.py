"""모의 편대 로봇: /formation/state를 5 Hz로 발행한다."""

import argparse
import json
import math
import signal
import time
from pathlib import Path

import yaml
from rclpy.context import Context
from rclpy.node import Node
from std_msgs.msg import String

HERE = Path(__file__).resolve().parent
CONFIG = yaml.safe_load((HERE / 'config' / 'formation.yaml').read_text(encoding='utf-8')) or {}

RADIUS = 2.0
OMEGA = 0.15
V_LEAVE = 0.7
V_RETURN = 1.0
OFFSET_RATE = 0.16
CONFIRM_DELAY = 1.5
PUBLISH_HZ = 5
STATION = (3.6, -1.8)


def orbit(theta):
    return RADIUS * math.cos(theta), RADIUS * math.sin(theta)


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def approach(current, target, max_delta):
    diff = target - current
    if abs(diff) <= max_delta:
        return target
    return current + math.copysign(max_delta, diff)


def move_toward(robot, tx, ty, speed, dt):
    dx, dy = tx - robot['x'], ty - robot['y']
    dist = math.hypot(dx, dy)
    step = speed * dt
    if dist > 1e-6:
        robot['yaw'] = math.atan2(dy, dx)
        if dist <= step:
            robot['x'], robot['y'] = tx, ty
        else:
            robot['x'] += dx / dist * step
            robot['y'] += dy / dist * step


class FakeFleet:
    def __init__(self, names, domains, speed, fault, leaver=2):
        self.names = list(names)
        self.leaver = self.names[leaver - 1]  # 충전하러 이탈하는 로봇
        self.speed = float(speed)
        self.fault = fault
        self.step_rad = float(CONFIG['target_gap_m']) / RADIUS
        self.leave_pct = float(CONFIG['leave_battery_pct'])
        self.full_pct = float(CONFIG['full_battery_pct'])
        self.manual_pct = float(CONFIG['manual_return_min_pct'])

        self.theta1 = 0.0
        self.sim_t = 0.0
        self.log_t = 0.0
        self.confirm_t = None
        self.confirm_leaver = None
        self.pre_leave_order = None
        self.joined = False
        self.phase = 'cruise_first'
        self.leave_count = 0

        self.offset = {}
        self.offset_target = {}
        self.robots = {}
        for i, name in enumerate(self.names):
            off = -i * self.step_rad
            self.offset[name] = off
            self.offset_target[name] = off
            x, y = orbit(off)
            battery = 90.0 - i * 1.0
            if name == self.leaver:
                battery = self.leave_pct + 10.0
            self.robots[name] = {
                'x': x, 'y': y, 'yaw': off + math.pi / 2,
                'battery': battery, 'mode': 'FORMATION',
            }

        self.contexts = []
        self.publishers = {}
        for name, domain in zip(self.names, domains):
            ctx = Context()
            ctx.init(args=[], domain_id=domain)
            node = Node(f'{name}_formation_fake', context=ctx)
            pub = node.create_publisher(String, '/formation/state', 10)
            self.contexts.append((ctx, node, pub))
            self.publishers[name] = pub

    def _set_phase(self, phase):
        self.phase = phase

    def _formation_names(self):
        active = [n for n in self.names if self.robots[n]['mode'] == 'FORMATION']
        active.sort(key=lambda n: (-self.offset_target[n], self.names.index(n)))
        return active

    def _reassign_offsets(self):
        active = self._formation_names()
        for i, name in enumerate(active):
            self.offset_target[name] = -i * self.step_rad

    def _join_point(self):
        active = self._formation_names()
        tail_index = len(active)
        return orbit(self.theta1 - tail_index * self.step_rad)

    def _start_leave(self, name):
        # confirm window을 위해 현재 순번 스냅샷 저장(이탈 로봇 포함)
        active = self._formation_names()
        self.pre_leave_order = list(active)
        self.robots[name]['mode'] = 'LEAVING'
        self.confirm_t = self.sim_t
        self.confirm_leaver = name
        self.leave_count += 1
        if not self.joined:
            self._set_phase('leaving_first')
        else:
            self._set_phase('leaving_second')
        print(f'[Fake] t={self.sim_t:.1f}s {name} 배터리 {self.robots[name]["battery"]:.1f}% -> 이탈', flush=True)

    def _start_return(self, name):
        self.robots[name]['mode'] = 'RETURNING'
        self._set_phase('returning_full' if self.phase == 'charging_full' else 'returning_manual')

    def _finish_join(self, name):
        r = self.robots[name]
        self.offset[name] = wrap(math.atan2(r['y'], r['x']) - self.theta1)
        r['mode'] = 'FORMATION'
        # 맨 뒤에 합류
        others = [n for n in self._formation_names() if n != name]
        for i, n in enumerate(others):
            self.offset_target[n] = -i * self.step_rad
        self.offset_target[name] = -len(others) * self.step_rad
        self.joined = True
        self._set_phase('cruise_second')
        order = others + [name]
        order_text = ','.join(str(self.names.index(n) + 1) for n in order)
        print(f'[Fake] t={self.sim_t:.1f}s 합류: {name} -> {len(order)}번 ({order_text})', flush=True)

    def step(self, dt):
        self.sim_t += dt
        self.theta1 += OMEGA * dt

        if self.confirm_t is not None and self.sim_t - self.confirm_t >= CONFIRM_DELAY:
            self.confirm_t = None
            self.confirm_leaver = None
            self.pre_leave_order = None
            self._reassign_offsets()  # 이탈이 확인된 뒤에 뒤 로봇이 간격을 메운다

        for name in self.names:
            if self.robots[name]['mode'] == 'FORMATION':
                self.offset[name] = approach(self.offset[name], self.offset_target[name], OFFSET_RATE * dt)

        for name in self.names:
            r = self.robots[name]
            if r['mode'] == 'FORMATION':
                th = self.theta1 + self.offset[name]
                r['x'], r['y'] = orbit(th)
                r['yaw'] = th + math.pi / 2
            elif r['mode'] == 'LEAVING':
                move_toward(r, STATION[0], STATION[1], V_LEAVE, dt)
            elif r['mode'] == 'CHARGING':
                r['x'], r['y'] = STATION
            else:
                jx, jy = self._join_point()
                move_toward(r, jx, jy, V_RETURN, dt)

        leaver = self.leaver
        for name in self.names:
            r = self.robots[name]
            if name != leaver:
                r['battery'] = max(20.0, r['battery'] - 0.04 * dt)

        if leaver:
            r2 = self.robots[leaver]
            if self.phase == 'cruise_first':
                r2['battery'] -= 0.6 * dt
                if r2['battery'] <= self.leave_pct:
                    self._start_leave(leaver)
            elif self.phase.startswith('leaving'):
                r2['battery'] -= 0.3 * dt
                if math.hypot(r2['x'] - STATION[0], r2['y'] - STATION[1]) < 0.06:
                    r2['mode'] = 'CHARGING'
                    self._set_phase('charging_full' if self.phase == 'leaving_first' else 'charging_manual')
                    print(f'[Fake] t={self.sim_t:.1f}s 충전 대기 도착 ({r2["battery"]:.1f}%)', flush=True)
            elif self.phase == 'charging_full':
                r2['battery'] += (self.full_pct - 30.0) / 32.0 * dt
                if r2['battery'] >= self.full_pct:
                    print(f'[Fake] t={self.sim_t:.1f}s 완충 -> 복귀', flush=True)
                    self._start_return(leaver)
            elif self.phase == 'charging_manual':
                r2['battery'] += (self.full_pct - 30.0) / 32.0 * dt
                if r2['battery'] >= self.manual_pct:
                    print(f'[Fake] t={self.sim_t:.1f}s 관제 명령 복귀 ({r2["battery"]:.1f}%)', flush=True)
                    self._start_return(leaver)
            elif self.phase.startswith('returning'):
                r2['battery'] -= 0.3 * dt
                jx, jy = self._join_point()
                if math.hypot(r2['x'] - jx, r2['y'] - jy) < 0.10:
                    self._finish_join(leaver)
            elif self.phase == 'cruise_second':
                r2['battery'] -= 2.6 * dt
                if r2['battery'] <= self.leave_pct:
                    self._start_leave(leaver)
            r2['battery'] = max(0.0, min(100.0, r2['battery']))

        if self.sim_t - self.log_t >= 10.0:
            self.log_t = self.sim_t
            bats = ', '.join(f'{self.robots[n]["battery"]:.1f}' for n in self.names)
            print(f'[Fake] t={self.sim_t:.1f}s phase={self.phase} battery=({bats})', flush=True)

    def _orders(self):
        # wrong-order: 합류 후 모두 원래 순번(1,2,3,4)으로 보고
        if self.fault == 'wrong-order' and self.joined and self.robots[self.leaver]['mode'] == 'FORMATION':
            return {name: (i + 1, '' if i == 0 else self.names[i - 1]) for i, name in enumerate(self.names)}

        # confirm window: 이탈 로봇은 0, 나머지는 이탈 전 순번 유지
        if self.confirm_t is not None and self.pre_leave_order is not None:
            result = {}
            ordered = list(self.pre_leave_order)
            for idx, name in enumerate(ordered):
                if name == self.confirm_leaver:
                    result[name] = (0, '')
                else:
                    result[name] = (idx + 1, '' if idx == 0 else ordered[idx - 1])
            # 이탈 로봇은 ordered에 포함되어 있음
            for name in self.names:
                if name not in result:
                    r = self.robots[name]
                    if r['mode'] != 'FORMATION':
                        result[name] = (0, '')
            return result

        active = self._formation_names()
        result = {}
        for name in self.names:
            r = self.robots[name]
            if r['mode'] == 'FORMATION' and name in active:
                idx = active.index(name)
                result[name] = (idx + 1, '' if idx == 0 else active[idx - 1])
            else:
                result[name] = (0, '')
        return result

    def publish(self):
        orders = self._orders()
        for name in self.names:
            if self.fault == 'dropout' and len(self.names) >= 3 and name == self.names[2] and self.sim_t >= 20.0:
                continue
            r = self.robots[name]
            order, target = orders.get(name, (0, ''))
            payload = {
                'robot': name,
                'state': r['mode'],
                'order': order,
                'target': target,
                'battery_pct': round(r['battery'], 1),
                'battery_simulated': True,
                'x': round(r['x'], 4),
                'y': round(r['y'], 4),
                'yaw': round(r['yaw'], 4),
            }
            self.publishers[name].publish(String(data=json.dumps(payload)))

    def close(self):
        for ctx, node, _pub in self.contexts:
            node.destroy_node()
            ctx.try_shutdown()


def parse_args():
    parser = argparse.ArgumentParser(description='모의 편대 로봇')
    parser.add_argument('--names', nargs='+', default=None, help='로봇 이름 목록')
    parser.add_argument('--domains', nargs='+', type=int, default=None)
    parser.add_argument('--robots', type=int, choices=[3, 4], default=4, help='로봇 수 (기본 4)')
    parser.add_argument('--speed', type=float, default=1.0, help='시나리오 배속')
    parser.add_argument('--leaver', type=int, default=2, help='이탈할 로봇 번호 (기본 2, 1이면 선두 이탈)')
    parser.add_argument('--fault', choices=['none', 'wrong-order', 'dropout'], default='none')
    args = parser.parse_args()
    if args.speed <= 0:
        parser.error('--speed는 0보다 커야 합니다.')
    if args.names is None:
        args.names = ['waffle1', 'waffle2', 'waffle3', 'waffle4'][:args.robots]
    if args.domains is None:
        default_domains = [71, 72, 73, 74]
        args.domains = default_domains[:len(args.names)]
    if len(args.names) != len(args.domains):
        parser.error('로봇 이름 수와 도메인 수가 일치해야 합니다.')
    if len(args.names) not in (3, 4):
        parser.error('로봇 수는 3 또는 4여야 합니다.')
    if not 1 <= args.leaver <= len(args.names):
        parser.error(f'--leaver는 1~{len(args.names)} 이어야 합니다.')
    if args.fault == 'wrong-order' and args.leaver == len(args.names):
        parser.error('맨 뒤 로봇은 복귀해도 순번이 같아 wrong-order를 재현할 수 없습니다.')
    return args


def main():
    args = parse_args()
    fleet = FakeFleet(args.names, args.domains, args.speed, args.fault, args.leaver)
    stop = False

    def handle_signal(signum, frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    print(f'[Fake] 모의 로봇 {len(args.names)}대 시작 (도메인 {args.domains}, 배속 {args.speed}x)', flush=True)
    print(f'[Fake] 시나리오: {"정상" if args.fault == "none" else args.fault}', flush=True)
    last = time.monotonic()
    try:
        while not stop:
            now = time.monotonic()
            dt = min(now - last, 0.25)
            last = now
            fleet.step(dt * args.speed)
            fleet.publish()
            time.sleep(1.0 / PUBLISH_HZ)
    finally:
        fleet.close()
        print('[Fake] 종료', flush=True)


if __name__ == '__main__':
    main()
