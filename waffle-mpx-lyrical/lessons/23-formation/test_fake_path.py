import math
import unittest

from arena import load_arena
from fake_robots import Simulation


def point_in_wall(x, y, walls):
    for wx, wy, ww, wh in walls:
        if wx <= x <= wx + ww and wy <= y <= wy + wh:
            return True
    return False


def dist(a, b):
    return math.hypot(a['x'] - b['x'], a['y'] - b['y'])


class FakePathTest(unittest.TestCase):
    def _run_case(self, names, leaver):
        arena = load_arena()
        config = {
            'target_gap_m': 0.8,
            'gap_tolerance_m': 0.1,
            'min_safe_distance_m': 0.5,
            'leave_battery_pct': 30,
            'full_battery_pct': 95,
            'manual_return_min_pct': 50,
        }
        sim = Simulation(names=names, speed=1.0, fault='none', leaver=leaver, config=config, arena=arena)
        walls = arena['walls']
        dt = 0.1
        prev = sim.snapshot()
        joined = False
        first_join_order = None
        saw_charging_at_home = False

        for _ in range(int(400 / dt)):
            sim.step(dt)
            snap = sim.snapshot()
            # 벽 충돌 없음
            for name in names:
                r = snap[name]
                self.assertFalse(point_in_wall(r['x'], r['y'], walls),
                                 f'{name}가 벽 안에 있음: ({r["x"]}, {r["y"]}) t={sim.sim_t:.1f}')
            # 한 스텝 이동 거리
            for name in names:
                a = prev[name]
                b = snap[name]
                d = math.hypot(b['x'] - a['x'], b['y'] - a['y'])
                self.assertLessEqual(d, 0.26 * dt + 0.001,
                                     f'{name} 이동 거리 초과: {d} t={sim.sim_t:.1f}')
            # 로봇 간 최소 거리
            for i in range(len(names)):
                for j in range(i + 1, len(names)):
                    d = dist(snap[names[i]], snap[names[j]])
                    self.assertGreaterEqual(d, 0.55,
                                            f'{names[i]}-{names[j]} 거리 너무 가까움: {d} t={sim.sim_t:.1f}')

            # CHARGING 위치 확인
            for i, name in enumerate(names, start=1):
                r = snap[name]
                if r['state'] == 'CHARGING':
                    home = arena['homes'][f'home{i}']
                    self.assertAlmostEqual(r['x'], home[0], delta=0.05, msg=f'{name} CHARGING x')
                    self.assertAlmostEqual(r['y'], home[1], delta=0.05, msg=f'{name} CHARGING y')
                    saw_charging_at_home = True

            # 합류 감지
            leaver_name = names[leaver - 1]
            if (not joined and prev[leaver_name]['state'] == 'RETURNING'
                    and snap[leaver_name]['state'] == 'FORMATION'):
                joined = True
                # 첫 합류 뒤 순번
                order = []
                for name in names:
                    o = snap[name]['order']
                    if o and o > 0:
                        order.append((o, name))
                order.sort()
                first_join_order = [name for _, name in order]

            prev = snap

        self.assertTrue(joined, f'합류가 발생하지 않음 (leaver={leaver}, n={len(names)})')
        leaver_name = names[leaver - 1]
        expected = [n for n in names if n != leaver_name] + [leaver_name]
        self.assertEqual(first_join_order, expected,
                         f'첫 합류 뒤 순번이 기대와 다름: {first_join_order} != {expected}')
        self.assertTrue(saw_charging_at_home, 'CHARGING 위치 확인 못 함')

    def test_3robots_leavers(self):
        for leaver in range(1, 4):
            with self.subTest(leaver=leaver, robots=3):
                self._run_case(['waffle1', 'waffle2', 'waffle3'], leaver)

    def test_4robots_leavers(self):
        for leaver in range(1, 5):
            with self.subTest(leaver=leaver, robots=4):
                self._run_case(['waffle1', 'waffle2', 'waffle3', 'waffle4'], leaver)

    def test_low_battery_fault(self):
        arena = load_arena()
        config = {
            'target_gap_m': 0.8,
            'gap_tolerance_m': 0.1,
            'min_safe_distance_m': 0.5,
            'leave_battery_pct': 30,
            'full_battery_pct': 95,
            'manual_return_min_pct': 50,
        }
        names = ['waffle1', 'waffle2', 'waffle3', 'waffle4']
        sim = Simulation(names=names, speed=1.0, fault='low-battery', leaver=2, config=config, arena=arena)
        # victim is non-leaver among tail: names without leaver(waffle2) -> waffle1,waffle3,waffle4, tail is waffle4
        victim = 'waffle4'
        saw_low = False
        for _ in range(int(400 / 0.1)):
            sim.step(0.1)
            snap = sim.snapshot()
            if snap[victim]['battery_pct'] < 25.0:
                saw_low = True
            # victim must remain FORMATION even when low
            if snap[victim]['battery_pct'] <= 25.0:
                self.assertEqual(snap[victim]['state'], 'FORMATION',
                                 f'low-battery 로봇이 이탈함: {snap[victim]}')
        self.assertTrue(saw_low, 'low-battery 로봇이 25% 아래로 내려가지 않음')
        # 끝까지 FORMATION
        snap = sim.snapshot()
        self.assertEqual(snap[victim]['state'], 'FORMATION')

    def test_snapshot_stable_during_leaving(self):
        arena = load_arena()
        config = {
            'target_gap_m': 0.8,
            'gap_tolerance_m': 0.1,
            'min_safe_distance_m': 0.5,
            'leave_battery_pct': 30,
            'full_battery_pct': 95,
            'manual_return_min_pct': 50,
        }
        names = ['waffle1', 'waffle2', 'waffle3', 'waffle4']
        sim = Simulation(names=names, speed=1.0, fault='none', leaver=2, config=config, arena=arena)
        dt = 0.1
        seen = False
        for _ in range(int(400 / dt)):
            sim.step(dt)
            snap = sim.snapshot()
            if snap['waffle2']['state'] == 'LEAVING':
                snap2 = sim.snapshot()
                self.assertEqual(snap, snap2)
                seen = True
                break
        self.assertTrue(seen, 'LEAVING 상태를 보지 못함')

    def test_order_preserved_while_leaver_still_on_path(self):
        arena = load_arena()
        config = {
            'target_gap_m': 0.8,
            'gap_tolerance_m': 0.1,
            'min_safe_distance_m': 0.5,
            'leave_battery_pct': 30,
            'full_battery_pct': 95,
            'manual_return_min_pct': 50,
        }
        names = ['waffle1', 'waffle2', 'waffle3', 'waffle4']
        sim = Simulation(names=names, speed=1.0, fault='none', leaver=2, config=config, arena=arena)
        dt = 0.1
        before = None
        checked = False
        for _ in range(int(400 / dt)):
            sim.step(dt)
            snap = sim.snapshot()
            if before is None and snap['waffle2']['state'] == 'FORMATION':
                before = {n: (snap[n]['order'], snap[n]['target']) for n in names}
            leaver = snap['waffle2']
            if leaver['state'] == 'LEAVING' and leaver['order'] == 0:
                # 이탈 로봇이 아직 줄에서 빠지기 전(경로 위)인 동안 나머지 순번/target 유지
                # confirm window는 on_path인 동안 유지됨
                if sim.robots['waffle2'].get('on_path', False):
                    for n in ['waffle1', 'waffle3', 'waffle4']:
                        self.assertEqual((snap[n]['order'], snap[n]['target']), before[n],
                                         f'{n} 순번/target 변경됨 t={sim.sim_t:.1f}')
                    checked = True
                    break
        self.assertTrue(checked, '이탈 중 경로 위 상태를 확인하지 못함')

    def test_leaver_state_sequence_and_returning_duration(self):
        arena = load_arena()
        config = {
            'target_gap_m': 0.8,
            'gap_tolerance_m': 0.1,
            'min_safe_distance_m': 0.5,
            'leave_battery_pct': 30,
            'full_battery_pct': 95,
            'manual_return_min_pct': 50,
        }
        names = ['waffle1', 'waffle2', 'waffle3', 'waffle4']
        sim = Simulation(names=names, speed=1.0, fault='none', leaver=2, config=config, arena=arena)
        dt = 0.1
        seq = []
        returning_seen = 0.0
        for _ in range(int(400 / dt)):
            sim.step(dt)
            snap = sim.snapshot()
            st = snap['waffle2']['state']
            if not seq or seq[-1] != st:
                seq.append(st)
            if st == 'RETURNING':
                returning_seen += dt
        required = ['LEAVING', 'CHARGING', 'RETURNING', 'FORMATION']
        pos = 0
        for s in seq:
            if pos < len(required) and s == required[pos]:
                pos += 1
        self.assertEqual(pos, len(required), f'상태 순서 누락: {seq}')
        self.assertGreaterEqual(returning_seen, 1.0, f'RETURNING 누적 {returning_seen:.1f}s')


if __name__ == '__main__':
    unittest.main()
