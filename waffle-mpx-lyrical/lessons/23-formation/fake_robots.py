"""모의 편대 로봇: ring 경로를 따라 /formation/state를 5 Hz로 발행한다."""

from __future__ import annotations

import argparse
import json
import math
import signal
import time
from pathlib import Path

from arena import load_arena
from formation_config import load as load_config

HERE = Path(__file__).resolve().parent
DEFAULT_CONFIG = HERE / 'config' / 'formation.yaml'

PUBLISH_HZ = 5
LEADER_SPEED = 0.20
FOLLOW_SPEED = 0.26
LEAVE_SPEED = 0.26
RETURN_SPEED = 0.26
CHARGE_WAIT_S = 8.0
JOIN_GAP_M = 0.8
JOIN_TOLERANCE_M = 0.66
ROOM_CLEAR_M = 0.5
DT_MAX = 0.05
SAFE_DIST_M = 0.6


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _move_toward(x, y, tx, ty, speed, dt):
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    if dist < 1e-9:
        return x, y, 0.0, 0.0
    step = min(speed * dt, dist)
    yaw = math.atan2(dy, dx)
    return x + dx / dist * step, y + dy / dist * step, step, yaw


class RingPath:
    def __init__(self, points):
        if len(points) < 2:
            raise ValueError('ring 점이 부족합니다.')
        self.points = [(float(x), float(y)) for x, y in points]
        self.seg_lens = []
        for i in range(len(self.points)):
            a = self.points[i]
            b = self.points[(i + 1) % len(self.points)]
            self.seg_lens.append(_dist(a, b))
        self.length = sum(self.seg_lens)
        if self.length <= 1e-9:
            raise ValueError('ring 길이가 0입니다.')
        self.cum = [0.0]
        for seg in self.seg_lens:
            self.cum.append(self.cum[-1] + seg)

    def wrap_s(self, s):
        s = s % self.length
        return s + self.length if s < 0 else s

    def point_at(self, s):
        s = self.wrap_s(s)
        for i, seg_len in enumerate(self.seg_lens):
            s0 = self.cum[i]
            if s <= s0 + seg_len or i == len(self.seg_lens) - 1:
                t = 0.0 if seg_len < 1e-9 else max(0.0, min(1.0, (s - s0) / seg_len))
                a = self.points[i]
                b = self.points[(i + 1) % len(self.points)]
                return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
        return self.points[0]

    def tangent_yaw(self, s):
        s = self.wrap_s(s)
        for i, seg_len in enumerate(self.seg_lens):
            s0 = self.cum[i]
            if s < s0 + seg_len - 1e-9 or i == len(self.seg_lens) - 1:
                a = self.points[i]
                b = self.points[(i + 1) % len(self.points)]
                return math.atan2(b[1] - a[1], b[0] - a[0])
        a = self.points[-1]
        b = self.points[0]
        return math.atan2(b[1] - a[1], b[0] - a[0])

    def point_behind_by_distance(self, front_s, gap_m):
        if gap_m <= 0:
            return self.wrap_s(front_s)
        front = self.point_at(front_s)
        step = 0.01
        prev_s = front_s
        prev_d = 0.0
        total = 0.0
        while total <= self.length + step:
            total += step
            cand_s = front_s - total
            d = _dist(front, self.point_at(cand_s))
            if d >= gap_m:
                if d - prev_d < 1e-9:
                    return self.wrap_s(cand_s)
                ratio = (gap_m - prev_d) / (d - prev_d)
                return self.wrap_s(prev_s - step * ratio)
            prev_s = cand_s
            prev_d = d
        return self.wrap_s(front_s - gap_m)

    def distance_along(self, from_s, to_s):
        d = self.wrap_s(to_s) - self.wrap_s(from_s)
        return d + self.length if d < 0 else d


class Simulation:
    def __init__(self, names, speed=1.0, fault='none', leaver=2, config=None, arena=None):
        self.names = list(names)
        if len(self.names) not in (3, 4):
            raise ValueError('로봇 수는 3 또는 4여야 합니다.')
        if not 1 <= leaver <= len(self.names):
            raise ValueError('이탈 로봇 번호가 올바르지 않습니다.')
        self.speed_mult = float(speed)
        if self.speed_mult <= 0:
            raise ValueError('배속은 0보다 커야 합니다.')
        self.fault = fault
        self.leaver_name = self.names[leaver - 1]

        config = load_config(DEFAULT_CONFIG) if config is None else config
        arena = load_arena() if arena is None else arena
        self.path = RingPath(arena['ring'])
        self.target_gap_m = float(config.get('target_gap_m', 0.8))
        self.leave_pct = float(config.get('leave_battery_pct', 40))

        self.sim_t = 0.0
        self.joined = False
        self.leave_count = 0
        self.line = list(self.names)
        self.pre_leave_line = None
        self.confirm_leaver = None

        self.room_points = {}
        self.home_points = {}
        for i, name in enumerate(self.names, start=1):
            ring_idx = (i - 1) * 2
            self.room_points[name] = tuple(self.path.points[ring_idx])
            home_name = f'home{i}'
            if home_name not in arena['homes']:
                raise ValueError(f'홈 좌표가 없습니다: {home_name}')
            self.home_points[name] = tuple(arena['homes'][home_name])

        s_positions = {self.names[0]: 0.0}
        for i in range(1, len(self.names)):
            s_positions[self.names[i]] = self.path.point_behind_by_distance(
                s_positions[self.names[i - 1]], self.target_gap_m)

        self.robots = {}
        for i, name in enumerate(self.names):
            s = s_positions[name]
            x, y = self.path.point_at(s)
            battery = 95.0 - i * 1.0
            if name == self.leaver_name:
                battery = self.leave_pct + 6.0
            self.robots[name] = {
                'x': x, 'y': y, 'yaw': self.path.tangent_yaw(s),
                's': self.path.wrap_s(s), 'on_path': True,
                'battery': battery, 'mode': 'FORMATION',
            }
        if self.fault == 'low-battery':
            non_leavers = [n for n in self.names if n != self.leaver_name]
            if non_leavers:
                self.robots[non_leavers[-1]]['battery'] = 45.0
                self.robots[non_leavers[-1]]['low_battery_victim'] = True

    def _room(self, name):
        return self.room_points[name]

    def _home(self, name):
        return self.home_points[name]

    def _s_for_room(self, name):
        idx = self.names.index(name)
        s = 0.0
        for i in range(idx * 2):
            s += self.path.seg_lens[i]
        return self.path.wrap_s(s)

    def _active_line(self):
        return [n for n in self.line if self.robots[n]['mode'] == 'FORMATION']

    def _tail_name(self):
        line = self._active_line()
        return line[-1] if line else None

    def _log(self, msg):
        print(f'[Fake] t={self.sim_t:.1f}s {msg}', flush=True)

    def _in_confirm_window(self):
        if self.confirm_leaver is None:
            return False
        name = self.confirm_leaver
        r = self.robots[name]
        # 해제 조건: 이탈 로봇이 경로를 벗어났고 roomN에서 충분히 멀어짐
        if r['mode'] != 'LEAVING':
            self._release_confirm()
            return False
        if (not r.get('on_path', True)) and _dist((r['x'], r['y']), self._room(name)) >= ROOM_CLEAR_M:
            self._release_confirm()
            return False
        return True

    def _release_confirm(self):
        name = self.confirm_leaver
        if name and name in self.line and self.robots[name]['mode'] != 'FORMATION':
            self.line = [n for n in self.line if n != name]
        self.confirm_leaver = None
        self.pre_leave_line = None

    def _start_leave(self, name):
        r = self.robots[name]
        if r['mode'] != 'FORMATION':
            return
        self.pre_leave_line = list(self.line)
        self.confirm_leaver = name
        r['mode'] = 'LEAVING'
        r['leave_phase'] = 'to_room'
        r['on_path'] = True
        self.leave_count += 1
        self._log(f'{name} 배터리 {r["battery"]:.1f}% -> 이탈')

    def step(self, dt):
        if dt <= 0:
            return
        remaining = dt * self.speed_mult
        while remaining > 1e-9:
            d = min(DT_MAX, remaining)
            self._step_once(d)
            remaining -= d

    def _step_once(self, dt):
        self.sim_t += dt
        for r in self.robots.values():
            r.pop('moved_this_step', None)
            r.pop('skip_formation_step', None)
        self._in_confirm_window()
        self._move_robots(dt)
        self._update_batteries(dt)
        self._maybe_finish_charge()
        self._in_confirm_window()

    def _path_blockers(self, name):
        # 경로 위 로봇이 피해야 하는 경로 밖 로봇(LEAVING/RETURNING)
        blockers = []
        for other in self.names:
            if other == name:
                continue
            ro = self.robots[other]
            if ro['mode'] in ('LEAVING', 'RETURNING') and not ro.get('on_path', False):
                blockers.append(other)
        return blockers

    def _would_get_too_close(self, name, new_pos):
        cur = (self.robots[name]['x'], self.robots[name]['y'])
        cur_d = None
        new_d = None
        for other in self._path_blockers(name):
            o = (self.robots[other]['x'], self.robots[other]['y'])
            d0 = _dist(cur, o)
            d1 = _dist(new_pos, o)
            cur_d = d0 if cur_d is None else min(cur_d, d0)
            new_d = d1 if new_d is None else min(new_d, d1)
        if new_d is None:
            return False
        # 가까워지고 있고, 결과 거리가 안전거리 미만이면 멈춤
        return new_d < cur_d - 1e-9 and new_d < SAFE_DIST_M

    def _move_robots(self, dt):
        # CHARGING 고정
        for name in self.names:
            r = self.robots[name]
            if r['mode'] == 'CHARGING':
                r['x'], r['y'] = self._home(name)
                r['yaw'] = 0.0
                r['on_path'] = False

        # RETURNING: 경로 위 로봇과 충돌 위험 시 대기
        for name in self.names:
            r = self.robots[name]
            if r['mode'] == 'RETURNING':
                self._move_returning(name, dt)

        # LEAVING 중 경로 밖 이동 (이번 스텝 시작 시 이미 경로 밖이던 경우만)
        offpath_leavers = [n for n in self.names
                           if self.robots[n]['mode'] == 'LEAVING' and not self.robots[n].get('on_path', False)]
        for name in offpath_leavers:
            self._move_leaving_offpath(name, dt)

        # 경로 위 로봇 이동
        self._move_formation(dt)

    def _formation_line(self):
        line = []
        for n in self.line:
            r = self.robots[n]
            if r['mode'] == 'FORMATION' and r.get('on_path', True):
                line.append(n)
            elif r['mode'] == 'LEAVING' and r.get('on_path', False):
                line.append(n)
        for n in self.names:
            r = self.robots[n]
            if r['mode'] == 'FORMATION' and r.get('on_path', True) and n not in line:
                line.append(n)
        return line

    def _move_formation(self, dt):
        line = self._formation_line()
        if not line:
            return
        targets = {}
        for i, name in enumerate(line):
            r = self.robots[name]
            if i == 0:
                targets[name] = self.path.wrap_s(r['s'] + LEADER_SPEED * dt)
            else:
                targets[name] = self.path.point_behind_by_distance(targets[line[i - 1]], self.target_gap_m)

        for i, name in enumerate(line):
            r = self.robots[name]
            if r.get('moved_this_step', 0.0) > 1e-9:
                continue
            cur_s = r['s']
            tgt_s = targets[name]
            forward = self.path.distance_along(cur_s, tgt_s)
            max_step = LEADER_SPEED * dt if i == 0 else FOLLOW_SPEED * dt
            if forward > self.path.length * 0.5:
                forward = 0.0
            step = min(forward, max_step)
            new_s = self.path.wrap_s(cur_s + step)
            p = self.path.point_at(new_s)

            # LEAVING: roomN 도달 시 경로 이탈
            if r['mode'] == 'LEAVING' and r.get('leave_phase') == 'to_room':
                room_s = self._s_for_room(name)
                dist_to_room = self.path.distance_along(cur_s, room_s)
                if dist_to_room <= max_step + 1e-9:
                    step_to_room = min(dist_to_room, max_step)
                    new_s2 = self.path.wrap_s(cur_s + step_to_room)
                    p2 = self.path.point_at(new_s2)
                    if _dist((r['x'], r['y']), p2) > 1e-9:
                        r['yaw'] = math.atan2(p2[1] - r['y'], p2[0] - r['x'])
                    r['x'], r['y'] = p2
                    r['s'] = new_s2
                    if dist_to_room <= 1e-6 or _dist((r['x'], r['y']), self._room(name)) <= max_step * 0.5 + 0.02:
                        room = self._room(name)
                        home = self._home(name)
                        r['x'], r['y'] = room
                        r['s'] = room_s
                        r['yaw'] = math.atan2(home[1] - room[1], home[0] - room[0])
                        r['leave_phase'] = 'to_home'
                        r['on_path'] = False
                    continue

            # 안전 거리: 경로 밖 로봇과 가까워지면 멈춤
            if step > 1e-9 and self._would_get_too_close(name, p):
                continue

            if step > 1e-9:
                old = (r['x'], r['y'])
                if _dist(old, p) > 1e-9:
                    r['yaw'] = math.atan2(p[1] - old[1], p[0] - old[0])
                r['moved_this_step'] = _dist(old, p)
            r['x'], r['y'] = p
            r['s'] = new_s
            r['on_path'] = True

    def _move_leaving_offpath(self, name, dt):
        r = self.robots[name]
        home = self._home(name)
        dx, dy = home[0] - r['x'], home[1] - r['y']
        dist = math.hypot(dx, dy)
        if dist <= LEAVE_SPEED * dt + 1e-9:
            if dist > 1e-9:
                r['yaw'] = math.atan2(dy, dx)
            r['moved_this_step'] = r.get('moved_this_step', 0.0) + dist
            r['x'], r['y'] = home
            r['mode'] = 'CHARGING'
            r['on_path'] = False
            r['yaw'] = 0.0
            r['charge_start_t'] = self.sim_t
            r['charge_done'] = False
            if self.confirm_leaver == name:
                self._release_confirm()
            self._log('배터리 교체 위치 도착')
            return
        nx, ny, moved, yaw = _move_toward(r['x'], r['y'], home[0], home[1], LEAVE_SPEED, dt)
        if moved > 1e-9:
            r['yaw'] = yaw
            r['moved_this_step'] = moved
        r['x'], r['y'] = nx, ny
        r['on_path'] = False

    def _move_returning(self, name, dt):
        r = self.robots[name]
        room = self._room(name)
        dx, dy = room[0] - r['x'], room[1] - r['y']
        dist = math.hypot(dx, dy)
        if dist <= RETURN_SPEED * dt + 1e-9:
            # 도착 전에 경로 위 로봇과 충돌 위험 확인
            for other in self.names:
                ro = self.robots[other]
                if other == name or ro['mode'] != 'FORMATION' or not ro.get('on_path', False):
                    continue
                d0 = _dist((r['x'], r['y']), (ro['x'], ro['y']))
                d1 = _dist(room, (ro['x'], ro['y']))
                if d1 < d0 - 1e-9 and d1 < SAFE_DIST_M:
                    return
            if dist > 1e-9:
                r['yaw'] = math.atan2(dy, dx)
            r['moved_this_step'] = r.get('moved_this_step', 0.0) + dist
            r['x'], r['y'] = room
            r['s'] = self._s_for_room(name)
            r['on_path'] = True
            r['mode'] = 'FORMATION'
            r['yaw'] = self.path.tangent_yaw(r['s'])
            self.line = [n for n in self.line if n != name] + [name]
            self.joined = True
            order = [n for n in self.line if self.robots[n]['mode'] == 'FORMATION']
            order_text = ','.join(str(self.names.index(n) + 1) for n in order)
            self._log(f'합류: {name} -> {len(order)}번 ({order_text})')
            return

        nx, ny, moved, yaw = _move_toward(r['x'], r['y'], room[0], room[1], RETURN_SPEED, dt)
        if moved > 1e-9:
            cur = (r['x'], r['y'])
            blocked = False
            for other in self.names:
                ro = self.robots[other]
                if other == name or ro['mode'] != 'FORMATION' or not ro.get('on_path', False):
                    continue
                d0 = _dist(cur, (ro['x'], ro['y']))
                d1 = _dist((nx, ny), (ro['x'], ro['y']))
                if d1 < d0 - 1e-9 and d1 < SAFE_DIST_M:
                    blocked = True
                    break
            if not blocked:
                r['x'], r['y'] = nx, ny
                r['yaw'] = yaw
                r['moved_this_step'] = moved
        r['on_path'] = False

    def _update_batteries(self, dt):
        for name in self.names:
            r = self.robots[name]
            if name == self.leaver_name:
                if r['mode'] == 'FORMATION':
                    rate = 0.8 if self.joined else 0.6
                    r['battery'] -= rate * dt
                    if r['battery'] <= self.leave_pct:
                        r['battery'] = self.leave_pct
                        self._start_leave(name)
                elif r['mode'] in ('LEAVING', 'RETURNING'):
                    r['battery'] = max(0.0, r['battery'] - 0.05 * dt)
            else:
                if r.get('low_battery_victim'):
                    r['battery'] = max(22.0, r['battery'] - 0.5 * dt)
                else:
                    r['battery'] = max(60.0, r['battery'] - 0.02 * dt)
            r['battery'] = max(0.0, min(100.0, r['battery']))

    def _can_start_return(self, name):
        tail = self._tail_name()
        if tail is None:
            return True
        tail_r = self.robots[tail]
        if not tail_r.get('on_path', False):
            return False
        behind_pt = self.path.point_at(self.path.point_behind_by_distance(tail_r['s'], JOIN_GAP_M))
        return _dist(behind_pt, self._room(name)) <= JOIN_TOLERANCE_M

    def _maybe_finish_charge(self):
        for name in self.names:
            r = self.robots[name]
            if r['mode'] != 'CHARGING' or r.get('charge_done'):
                continue
            if self.sim_t - r.get('charge_start_t', self.sim_t) < CHARGE_WAIT_S:
                continue
            r['charge_done'] = True
            if self.leave_count == 1:
                r['battery'] = 98.0
                self._log('배터리 교체 완료 98.0% -> 자동 복귀')
                if self._can_start_return(name):
                    r['mode'] = 'RETURNING'
                    r['on_path'] = False
                else:
                    r['waiting_return'] = True
            else:
                r['battery'] = 60.0
                self._log('배터리 교체 60.0% -> 관제 명령 복귀')
                if self._can_start_return(name):
                    r['mode'] = 'RETURNING'
                    r['on_path'] = False
                else:
                    r['waiting_return'] = True

        for name in self.names:
            r = self.robots[name]
            if r['mode'] == 'CHARGING' and r.get('waiting_return') and self._can_start_return(name):
                r['waiting_return'] = False
                r['mode'] = 'RETURNING'
                r['on_path'] = False

    def _orders(self):
        if self.fault == 'wrong-order' and self.joined and self.robots[self.leaver_name]['mode'] == 'FORMATION':
            return {name: (i + 1, '' if i == 0 else self.names[i - 1]) for i, name in enumerate(self.names)}

        self._in_confirm_window()
        if self.confirm_leaver is not None and self.pre_leave_line is not None:
            result = {name: (0, '') for name in self.names}
            for idx, name in enumerate(self.pre_leave_line):
                if name == self.confirm_leaver:
                    result[name] = (0, '')
                else:
                    result[name] = (idx + 1, '' if idx == 0 else self.pre_leave_line[idx - 1])
            return result

        active = [n for n in self.line if self.robots[n]['mode'] == 'FORMATION']
        result = {name: (0, '') for name in self.names}
        for idx, name in enumerate(active):
            result[name] = (idx + 1, '' if idx == 0 else active[idx - 1])
        return result

    def snapshot(self):
        orders = self._orders()
        out = {}
        for name in self.names:
            r = self.robots[name]
            order, target = orders[name]
            out[name] = {
                'robot': name,
                'state': r['mode'],
                'order': order,
                'target': target,
                'battery_pct': round(float(r['battery']), 1),
                'battery_simulated': True,
                'x': round(float(r['x']), 4),
                'y': round(float(r['y']), 4),
                'yaw': round(float(r['yaw']), 4),
            }
        return out


class FakeFleet:
    def __init__(self, names, domains, speed, fault, leaver=2):
        config = load_config(DEFAULT_CONFIG)
        arena = load_arena()
        self.sim = Simulation(names=names, speed=speed, fault=fault, leaver=leaver, config=config, arena=arena)
        self.names = list(names)
        self.domains = list(domains)
        self.fault = fault

        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String as RosString

        from mock_scan import MockLidar

        self._String = RosString
        self.lidar = MockLidar(arena['walls'], arena['bounds'])
        self.start = time.monotonic()
        self.scan_publishers = {}
        self.contexts = []
        self.publishers = {}
        for name, domain in zip(self.names, self.domains):
            ctx = Context()
            ctx.init(args=[], domain_id=domain)
            node = Node(f'{name}_formation_fake', context=ctx)
            pub = node.create_publisher(RosString, '/formation/state', 10)
            self.contexts.append((ctx, node, pub))
            self.publishers[name] = pub
            self.scan_publishers[name] = node.create_publisher(
                RosString, '/formation/scan', qos_profile_sensor_data)

    def step(self, dt):
        self.sim.step(dt)

    def publish(self):
        from mock_scan import mock_obstacle
        from scan_points import scan_json

        snap = self.sim.snapshot()
        obstacles = mock_obstacle(time.monotonic() - self.start)
        for name in self.names:
            if self.fault == 'dropout' and len(self.names) >= 3 and name == self.names[2] and self.sim.sim_t >= 20.0:
                continue
            msg = self._String()
            msg.data = json.dumps(snap[name], ensure_ascii=False)
            self.publishers[name].publish(msg)
            me = snap[name]
            others = [(snap[n]['x'], snap[n]['y']) for n in self.names if n != name]
            points = self.lidar.points(me['x'], me['y'], me['yaw'], others, obstacles)
            self.scan_publishers[name].publish(
                self._String(data=scan_json(name, True, points)))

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
    parser.add_argument('--leaver', type=int, default=2, help='이탈할 로봇 번호 (기본 2)')
    parser.add_argument('--fault', choices=['none', 'wrong-order', 'dropout', 'low-battery'], default='none')
    args = parser.parse_args()
    if args.speed <= 0:
        parser.error('--speed는 0보다 커야 합니다.')
    if args.names is None:
        args.names = ['waffle1', 'waffle2', 'waffle3', 'waffle4'][:args.robots]
    if args.domains is None:
        args.domains = [71, 72, 73, 74][:len(args.names)]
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
            fleet.step(dt)
            fleet.publish()
            time.sleep(1.0 / PUBLISH_HZ)
    finally:
        fleet.close()
        print('[Fake] 종료', flush=True)


if __name__ == '__main__':
    main()
