"""이탈·충전 대기·복귀·합류 판단 시험. 로봇 움직임은 단순한 바퀴 모형으로 흉내 낸다."""

import math
from pathlib import Path
import unittest

import yaml

from formation_logic import FormationTask, HoldTimer, RAIL, TOUR, check_settings
from membership import Membership
from ring import Ring
from train_control import Car, PERIOD_S, plan

HERE = Path(__file__).resolve().parent
GRAPH = HERE.parent / '19-open-rmf/lab_arena.yaml'
SETTINGS = {**yaml.safe_load((HERE / 'config/formation.yaml').read_text(encoding='utf-8')),
            **yaml.safe_load((HERE / 'config/task.yaml').read_text(encoding='utf-8'))}
NAMES = [f'waffle{i}' for i in range(1, 5)]
NAV2_MPS = 0.2
SUBSTEPS = 2
DT = SUBSTEPS * PERIOD_S
LOW = SETTINGS['leave_battery_pct'] - 1.0  # 이탈해야 하는 잔량
TARGET = SETTINGS['target_gap_m']


class World:
    """로봇 상태 노드(membership.py 실물 코드), RMF 이동, 기차 주행(train_control.py)을 한 시계로 돌린다."""

    def __init__(self, names=NAMES[:3], direction='ccw', **pct):
        self.ring = Ring(GRAPH, direction)
        self.task = FormationTask(names, self.ring, SETTINGS)
        self.names = list(names)
        order = names if direction == 'ccw' else list(reversed(names))
        self.members = {n: Membership(n, order) for n in names}
        self.pct = {n: pct.get(n, 90.0) for n in names}
        self.pose = {n: (*self.ring.homes[int(n[-1]) - 1], 0.0) for n in names}
        self.route = {}       # 충전 위치를 오가는 이동(Nav2)
        self.tour = None      # RMF 순찰을 맡은 선두
        self.speed = dict.fromkeys(names, 0.0)
        self.travelled = dict.fromkeys(names, 0.0)
        self.silent = set()
        self.localized = []
        self.now = 0.0
        self.log = []
        self.legs = []
        self.min_gap = math.inf
        self.gossip()
        self.step()

    def gossip(self):
        for sender in self.names:
            if sender in self.silent:
                continue
            records = {k: dict(v) for k, v in self.members[sender].records.items()}
            for name in self.names:
                if name != sender and name not in self.silent:
                    self.members[name].merge(sender, records)

    def drive_train(self):
        train = self.task.hint()['train']
        order = train['order'] if train['moving'] else []
        cars = {n: Car(self.pose[n], self.speed[n] if n in order else 0.0) for n in self.names}
        limit = 9.0 if order and self.tour == order[0] else 0.0
        commands = plan(self.ring, train['settings'], order, cars, limit, train['waiting'], train['stay'])
        for name in self.names:
            self.speed[name], turn = commands.get(name, (0.0, 0.0))
            x, y, yaw = self.pose[name]
            yaw += turn * PERIOD_S
            step = self.speed[name] * PERIOD_S
            self.pose[name] = (x + step * math.cos(yaw), y + step * math.sin(yaw), yaw)
            self.travelled[name] += step

    def drive_nav2(self):
        for name, target in list(self.route.items()):
            x, y, yaw = self.pose[name]
            left = math.dist((x, y), target)
            step = min(left, NAV2_MPS * DT)
            if left < 1e-6:
                del self.route[name]
                self.apply(self.task.leg_result(name, 'completed'))
                continue
            yaw = math.atan2(target[1] - y, target[0] - x)
            self.pose[name] = (x + step * math.cos(yaw), y + step * math.sin(yaw), yaw)

    def step(self):
        self.now += DT
        for _ in range(SUBSTEPS):
            self.drive_train()
        self.gossip()
        for name in self.names:
            if name in self.silent:
                continue
            order, target = self.members[name].order_target()
            x, y, yaw = self.pose[name]
            self.task.report(name, dict(
                robot=name, state=self.members[name].records[name]['state'], order=order, target=target,
                battery_pct=self.pct[name], x=x, y=y, yaw=yaw), self.now)
        self.drive_nav2()
        self.apply(self.task.tick(self.now))
        for i, a in enumerate(self.names):
            for b in self.names[i + 1:]:
                self.min_gap = min(self.min_gap, math.dist(self.pose[a][:2], self.pose[b][:2]))

    def apply(self, actions):
        for kind, name, *rest in actions:
            if kind == 'go':
                places = rest[0]
                self.legs.append((self.now, name, places[0]))
                if len(places) > 1:
                    assert self.tour is None, '순찰은 한 대만 맡는다'
                    self.tour = name
                else:
                    points = self.ring.homes if places[0].startswith('home') else self.ring.rooms
                    self.route[name] = points[int(places[0][4]) - 1]
            elif kind == 'cancel':
                self.route.pop(name, None)
                if self.tour == name:
                    self.tour = None
                self.apply(self.task.leg_result(name, 'canceled'))
            elif kind == 'state' and name not in self.silent:
                self.members[name].request(rest[0])
            elif kind == 'localize':
                self.localized.append((name, rest[0]))
                self.pose[name] = tuple(rest[0])
            elif kind == 'event':
                self.log.append((self.now, name, rest[0]))

    def run(self, seconds, until=None):
        end = self.now + seconds
        while self.now < end:
            self.step()
            if until and until():
                return True
        return False

    def start(self):
        """편대가 한 줄로 달리기 시작할 때까지 돌린다."""
        ok, text = self.task.request('start')
        assert ok, text
        assert self.run(90, lambda: self.task.formed), '줄을 만들지 못함'
        self.run(5)

    def state(self, name):
        return self.task.units[name].state

    def order(self):
        return [u.name for u in self.task.formation()]


class TrainCase(unittest.TestCase):
    def assert_train(self, world, names):
        """이 순서로 한 줄이고, 간격이 목표에 맞는다."""
        self.assertEqual([u.name for u in world.task.train()], names)
        for name, gap in world.task.gaps().items():
            self.assertAlmostEqual(gap, TARGET, delta=SETTINGS['gap_tolerance_m'], msg=name)

    def assert_clean(self, world):
        self.assertEqual([e for e in world.log if '오류' in e[2]], [])
        self.assertGreater(world.min_gap, SETTINGS['min_safe_distance_m'])


class BatteryTest(unittest.TestCase):
    def test_hold_timer_needs_unbroken_time(self):
        timer = HoldTimer()
        self.assertFalse(timer.held(True, 0, 5))
        self.assertFalse(timer.held(False, 3, 5))
        self.assertFalse(timer.held(True, 4, 5))
        self.assertTrue(timer.held(True, 9, 5))

    def test_settings_are_checked(self):
        check_settings(SETTINGS)
        for bad in ({'low_hold_s': 0}, {'max_mps': 0.5}, {'cruise_mps': 0.26}, {'ease_ratio': 1.5},
                    {'leave_battery_pct': 60}):
            with self.assertRaises(ValueError):
                check_settings({**SETTINGS, **bad})

    def test_short_voltage_dip_does_not_leave(self):
        w = World()
        w.start()
        w.pct['waffle2'] = LOW
        w.run(3)
        w.pct['waffle2'] = 80.0
        w.run(20)
        self.assertEqual(w.state('waffle2'), 'FORMATION')


class CruiseTest(TrainCase):
    def test_start_is_refused_when_order_and_places_differ(self):
        w = World(NAMES)
        w.task.ring = Ring(GRAPH, 'cw')
        self.assertFalse(w.task.request('start')[0])
        self.assertFalse(FormationTask(NAMES, w.ring, SETTINGS).request('start')[0])

    def test_does_not_move_before_start(self):
        w = World()
        w.run(10)
        self.assertEqual(w.legs, [])
        self.assertEqual(sum(w.travelled.values()), 0.0)

    def test_robots_run_in_one_line_without_stopping(self):
        for names, direction in ((NAMES[:3], 'ccw'), (NAMES, 'ccw'), (NAMES, 'cw')):
            with self.subTest(names=len(names), direction=direction):
                w = World(names, direction)
                w.start()
                line = names if direction == 'ccw' else names[::-1]
                for _ in range(int(100 / DT)):  # 두 바퀴 넘게
                    w.step()
                    self.assert_train(w, line)
                    self.assertGreater(min(w.speed.values()), 0.1)
                self.assertEqual([leg[1] for leg in w.legs].count(line[0]), 2)  # 나오기, 순찰 한 번
                self.assert_clean(w)

    def test_leader_waits_until_the_line_is_formed(self):
        w = World()
        w.task.request('start')
        self.assertTrue(w.run(60, lambda: w.tour))
        self.assertEqual(w.tour, 'waffle1')
        self.assertEqual(w.travelled['waffle1'], 0.0)
        self.assertLess(max(w.task.gaps().values()), TARGET + 0.3)

    def test_stop_and_start_again(self):
        w = World()
        w.start()
        w.task.request('stop')
        w.run(3)
        before = dict(w.travelled)
        w.run(20)
        self.assertEqual(w.travelled, before)
        self.assertIsNone(w.tour)
        w.start()
        w.run(20)
        self.assert_train(w, NAMES[:3])
        self.assert_clean(w)


class LeaveAndReturnTest(TrainCase):
    def cycle(self, name, names, after=0):
        w = World(names)
        w.start()
        w.run(after)
        w.pct[name] = LOW
        self.assertTrue(w.run(120, lambda: w.state(name) == 'CHARGING'), f'{name} 이탈 실패')
        rest = [n for n in names if n != name]
        self.assertLess(math.dist(w.pose[name][:2], w.ring.homes[int(name[-1]) - 1]), 0.01)

        # 기준 미달이면 충전 위치를 지키고, 나머지는 한 줄로 계속 달린다.
        w.pct[name] = 94.0
        before = dict(w.travelled)
        w.run(60)
        self.assertEqual(w.state(name), 'CHARGING')
        self.assertEqual(w.travelled[name], before[name])
        self.assertGreater(min(w.travelled[n] - before[n] for n in rest), 9.0)
        self.assert_train(w, rest)

        # 완충 기준을 10초 채우면 명령 없이 복귀해 맨 뒤에 붙는다.
        w.pct[name] = 96.0
        full_at = w.now
        self.assertTrue(w.run(120, lambda: w.state(name) == 'RETURNING'))
        self.assertGreaterEqual(w.now - full_at, SETTINGS['full_hold_s'] - DT)
        self.assertTrue(w.run(120, lambda: w.state(name) == 'FORMATION'), f'{name} 합류 실패')
        self.assertTrue(w.run(60, lambda: w.task.disturbed is None), '간격 회복 실패')
        self.assertEqual(w.order(), rest + [name])
        w.run(60)
        self.assert_train(w, rest + [name])
        self.assert_clean(w)
        return w

    def test_any_of_three_can_leave_at_any_time(self):
        for name in NAMES[:3]:
            for after in (0, 13, 26):
                with self.subTest(name=name, after=after):
                    self.cycle(name, NAMES[:3], after)

    def test_four_robots(self):
        for name in ('waffle1', 'waffle3'):
            with self.subTest(name=name):
                self.cycle(name, NAMES)

    def test_the_rest_keep_moving_while_one_leaves(self):
        w = World()
        w.start()
        w.pct['waffle2'] = LOW
        unit, leader_speeds = w.task.units['waffle2'], []
        while w.state('waffle2') != 'CHARGING':
            w.step()
            if unit.leg == 'home':
                leader_speeds.append(w.speed['waffle1'])
        self.assertGreater(min(leader_speeds), 0.04)

    def test_two_low_robots_go_to_their_own_homes(self):
        w = World(NAMES)
        w.start()
        w.pct.update(waffle1=LOW, waffle3=LOW)

        def both(state):
            return all(w.state(n) == state for n in ('waffle1', 'waffle3'))

        self.assertTrue(w.run(120, lambda: both('CHARGING')))
        w.pct.update(waffle1=100.0, waffle3=100.0)
        self.assertTrue(w.run(240, lambda: both('FORMATION') and w.task.disturbed is None))
        self.assertEqual(w.order()[:2], ['waffle2', 'waffle4'])
        self.assert_train(w, w.order())
        self.assert_clean(w)

    def test_all_low_then_all_return(self):
        w = World()
        w.start()
        w.pct = dict.fromkeys(w.names, LOW)
        self.assertTrue(w.run(200, lambda: all(w.state(n) == 'CHARGING' for n in w.names)))
        w.pct = dict.fromkeys(w.names, 100.0)
        self.assertTrue(w.run(300, lambda: all(w.state(n) == 'FORMATION' for n in w.names)
                              and w.task.disturbed is None))
        self.assert_train(w, w.order())
        self.assert_clean(w)

    def test_low_robot_at_start_stays_home(self):
        w = World(waffle2=LOW)
        w.run(10)
        w.start()
        w.run(30)
        self.assertEqual(w.state('waffle2'), 'CHARGING')
        self.assertNotIn('waffle2', [leg[1] for leg in w.legs])
        self.assert_train(w, ['waffle1', 'waffle3'])

    def test_manual_leave_and_early_return(self):
        w = World()
        w.start()
        self.assertTrue(w.task.request('leave', 'waffle3')[0])
        self.assertTrue(w.run(120, lambda: w.state('waffle3') == 'CHARGING'))
        w.pct['waffle3'] = 45.0
        w.run(2)
        self.assertFalse(w.task.request('return', 'waffle3')[0])
        w.pct['waffle3'] = 60.0
        w.run(2)
        self.assertTrue(w.task.request('return', 'waffle3')[0])
        self.assertTrue(w.run(120, lambda: w.state('waffle3') == 'FORMATION'))
        self.assertFalse(w.task.request('return', 'waffle1')[0])
        self.assertFalse(w.task.request('leave', 'waffle9')[0])


class FaultTest(TrainCase):
    def charge(self, name, names=NAMES[:3]):
        w = World(names)
        w.start()
        w.pct[name] = LOW
        self.assertTrue(w.run(120, lambda: w.state(name) == 'CHARGING'))
        w.run(5)
        return w

    def test_battery_swap_with_power_off(self):
        w = self.charge('waffle3')
        parked = w.pose['waffle3']
        w.silent.add('waffle3')
        before = w.travelled['waffle1']
        w.run(40)
        self.assertGreater(w.travelled['waffle1'], before + 5, '교체 중에도 나머지는 달려야 한다')
        self.assertIn('waffle3', w.task.hint()['parked'])

        # 전원을 켜면 소속 기록은 초기값, 위치는 엉뚱한 값에서 시작한다.
        w.silent.discard('waffle3')
        w.members['waffle3'] = Membership('waffle3', w.names)
        w.pose['waffle3'] = (parked[0], parked[1], 2.0)
        w.pct['waffle3'] = 100.0
        w.run(5)
        self.assertEqual(w.localized[0], ('waffle3', parked))
        self.assertTrue(w.run(200, lambda: w.state('waffle3') == 'FORMATION'))
        self.assertEqual(w.order()[-1], 'waffle3')

    def test_lost_report_stops_everyone_until_it_returns(self):
        w = World()
        w.start()
        w.silent.add('waffle2')
        w.run(5)
        before = dict(w.travelled)
        w.run(20)
        self.assertEqual(w.travelled, before)
        self.assertIn('waffle2', w.task.hold)
        w.silent.discard('waffle2')
        w.run(20)
        self.assertGreater(w.travelled['waffle1'], before['waffle1'] + 2)
        self.assert_train(w, NAMES[:3])

    def test_arrival_while_reports_are_lost_is_not_a_fault(self):
        w = self.charge('waffle2')
        unit = w.task.units['waffle2']
        w.pct['waffle2'] = 100.0
        self.assertTrue(w.run(120, lambda: unit.leg == 'room'))
        w.silent.add('waffle2')
        w.run(20)
        self.assertIsNone(unit.leg)
        w.silent.discard('waffle2')
        w.step()
        self.assertEqual((unit.fault, unit.place), ('', RAIL))
        self.assertTrue(w.run(60, lambda: w.state('waffle2') == 'FORMATION'))

    def test_failed_leg_needs_a_new_start(self):
        w = World()
        w.start()
        w.tour = None
        w.apply(w.task.leg_result('waffle1', 'failed'))
        w.run(3)
        before = dict(w.travelled)
        w.run(20)
        self.assertEqual(w.travelled, before)
        w.start()
        self.assertGreater(w.travelled['waffle1'], before['waffle1'])

    def test_canceled_by_someone_else_is_reported(self):
        w = World()
        w.start()
        unit = w.task.units['waffle1']
        for ending, status, fault in ((True, 'canceled', False), (False, 'canceled', True), (True, 'failed', True)):
            unit.leg, unit.ending, unit.fault = TOUR, ending, ''
            w.task.leg_result('waffle1', status)
            self.assertEqual(bool(unit.fault), fault, (ending, status))

    def test_robot_pushed_off_the_rail_stops_the_train(self):
        w = World()
        w.start()
        x, y, yaw = w.pose['waffle2']
        w.pose['waffle2'] = (*w.ring.homes[0], yaw)
        w.run(3)
        self.assertIn('벗어남', w.task.hold)
        before = dict(w.travelled)
        w.run(5)
        self.assertEqual(w.travelled, before)

    def test_start_reads_positions_again_after_robots_were_moved(self):
        w = World()
        w.start()
        w.task.request('stop')
        w.run(5)
        for i, name in enumerate(w.names):
            w.pose[name] = (*w.ring.homes[i], 0.0)
        w.run(1)
        before = len(w.legs)
        self.assertTrue(w.task.request('start')[0])
        w.run(2)
        self.assertEqual({leg[1:] for leg in w.legs[before:]}, {(f'waffle{i}', f'room{i}') for i in range(1, 4)})

    def test_charging_robot_found_in_a_room_recovers_once_moved_home(self):
        w = World()
        w.members['waffle2'].records['waffle2']['state'] = 'CHARGING'
        w.members['waffle2'].records['waffle2']['seq'] += 1
        w.pose['waffle2'] = (*w.ring.rooms[1], 0.0)
        w.task = FormationTask(w.names, w.ring, SETTINGS)
        w.run(2)
        w.task.request('start')
        w.run(5)
        self.assertIn('충전 위치에 없음', w.task.hold)
        self.assertEqual(w.legs, [])
        w.task.request('stop')
        w.pose['waffle2'] = (*w.ring.homes[1], 0.0)
        w.run(1)
        w.start()
        self.assertEqual(w.task.hold, '')

    def test_unknown_parked_heading_waits_for_a_person(self):
        w = self.charge('waffle3')
        w.silent.add('waffle3')
        w.run(5)
        w.task.units['waffle3'].parked = None
        home, w.pose['waffle3'] = w.pose['waffle3'], (2.0, 1.5, 0.0)
        w.silent.discard('waffle3')
        w.run(30)
        self.assertEqual(w.localized, [])
        self.assertIsNotNone(w.task.units['waffle3'].lost_since)
        w.pose['waffle3'] = home  # 사람이 RViz에서 지정했다
        w.run(2)
        self.assertIsNone(w.task.units['waffle3'].lost_since)

    def test_restart_uses_reported_state_and_position(self):
        w = self.charge('waffle1')
        w.route.clear()
        w.tour = None
        w.task = FormationTask(w.names, w.ring, SETTINGS)  # 관제 쪽만 다시 시작
        w.run(2)
        w.task.request('start')
        w.pct['waffle1'] = 100.0
        self.assertTrue(w.run(200, lambda: w.state('waffle1') == 'FORMATION'))
        self.assertEqual(w.order(), ['waffle2', 'waffle3', 'waffle1'])
        self.assert_clean(w)


if __name__ == '__main__':
    unittest.main()
