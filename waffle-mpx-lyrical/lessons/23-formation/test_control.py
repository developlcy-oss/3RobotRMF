import unittest

from control import ACTIVE, CHECKS, PLACES, ControlCore

NAMES = ['waffle1', 'waffle2', 'waffle3', 'waffle4']
PLACES_XY = {
    'home1': (0.0, 0.0), 'home2': (10.0, 0.0),
    'home3': (10.0, 10.0), 'home4': (0.0, 10.0),
    'goal1': (2.0, 2.0), 'goal2': (8.0, 2.0),
    'goal3': (8.0, 8.0), 'goal4': (2.0, 8.0),
}
BOUNDS = (-1.0, -1.0, 11.0, 11.0)


class FakeTransport:
    def __init__(self, fail=False):
        self.calls = []
        self.n = 0
        self.fail = fail

    def move(self, robot, place):
        if self.fail:
            raise RuntimeError('전송 실패')
        self.n += 1
        rid = f'formation_{self.n}'
        self.calls.append(('move', rid, robot, place))
        return rid

    def cancel(self, task_id):
        if self.fail:
            raise RuntimeError('전송 실패')
        self.n += 1
        rid = f'formation_{self.n}'
        self.calls.append(('cancel', rid, task_id))
        return rid

    def last_rid(self):
        return self.calls[-1][1]


class CoreTest(unittest.TestCase):
    def setUp(self):
        self.tr = FakeTransport()
        self.core = ControlCore(NAMES, PLACES_XY, BOUNDS, self.tr, False)

    def report(self, name, now, xy=None, state='FORMATION', battery=80.0):
        if xy is None:
            xy = PLACES_XY[f'home{name[-1]}']
        track = self.core.r[name]['track']
        if track and track[-1][0] == now:
            track.pop()  # 같은 시각의 재배치는 이동이 아니다
        self.core.observe_report(name, {
            'robot': name, 'state': state, 'order': int(name[-1]),
            'target': '' if name == 'waffle1' else f'waffle{int(name[-1]) - 1}',
            'battery_pct': battery, 'battery_simulated': False,
            'x': xy[0], 'y': xy[1], 'yaw': 0.0,
        }, now)

    def fleet(self, now, overrides=None):
        data = {}
        for i, name in enumerate(NAMES, start=1):
            xy = PLACES_XY[f'home{i}']
            data[name] = {'task_id': '', 'x': xy[0], 'y': xy[1]}
            if overrides and name in overrides:
                data[name].update(overrides[name])
        self.core.observe_fleet(data, now)
        return data

    def ready_all(self, now, skip=()):
        for name in NAMES:
            if name in skip:
                continue
            self.report(name, now)
            self.core.observe_nav2(name, True, now)
        self.fleet(now)
        self.core.tick(now)

    def steady_all(self, now, skip=()):
        for t in (now - 1.95, now - 1.0, now):
            for name in NAMES:
                if name in skip:
                    continue
                self.report(name, t)
                self.core.observe_nav2(name, True, t)
            self.fleet(t)
        self.core.tick(now)

    def check(self, name, now, key):
        return next(c for c in self.core.checks(name, now) if c['key'] == key)

    def test_places_and_active(self):
        self.assertEqual(len(PLACES), 8)
        self.assertEqual(PLACES[:4], ['home1', 'home2', 'home3', 'home4'])
        for status in ('completed', 'canceled', 'cancelled', 'killed', 'failed', 'skipped'):
            self.assertFalse(ACTIVE(status))
        for status in ('queued', 'standby', 'underway', 'paused'):
            self.assertTrue(ACTIVE(status))

    def test_checks_order_and_home_advisory(self):
        self.ready_all(0)
        self.assertEqual([c['key'] for c in self.core.checks('waffle1', 0)],
                         [k for k, _ in CHECKS])
        self.assertTrue(all(c['ok'] is True for c in self.core.checks('waffle1', 0)))
        self.report('waffle1', 0, xy=(1.20, 0.0))
        self.fleet(0, {'waffle1': {'x': 1.20, 'y': 0.0}})
        home = self.check('waffle1', 0, 'home')
        self.assertIsNone(home['ok'])
        self.assertEqual(home['detail'], '출발 위치에서 1.20 m')
        self.assertTrue(self.core.ready('waffle1'))
        self.assertTrue(self.core.all_ready(0))

    def test_one_disconnected_blocks_move(self):
        self.ready_all(0)
        self.assertTrue(self.core.all_ready(0))
        for name in NAMES:
            if name != 'waffle3':
                self.report(name, 3)
                self.core.observe_nav2(name, True, 3)
        self.fleet(3)
        self.assertTrue(self.check('waffle3', 3, 'pi')['ok'] is False)
        self.assertFalse(self.core.ready('waffle3'))
        self.assertFalse(self.core.all_ready(3))
        ok, msg = self.core.move('waffle1', 'goal1', 3)
        self.assertFalse(ok)
        self.assertIn('3호기', msg)
        self.assertEqual(self.tr.calls, [])

    def test_battery_position_nav2_rmf_checks(self):
        self.ready_all(0)
        self.report('waffle1', 0, battery=30.0)
        self.assertIs(self.check('waffle1', 0, 'battery')['ok'], False)
        ok, _ = self.core.move('waffle1', 'goal1', 0)
        self.assertFalse(ok)
        self.report('waffle1', 0, battery=30.1)
        self.assertTrue(self.check('waffle1', 0, 'battery')['ok'])
        self.assertTrue(self.core.all_ready(0))

        self.report('waffle1', 0, xy=(12.0, 0.0))
        self.fleet(0, {'waffle1': {'x': 12.0, 'y': 0.0}})
        self.assertIs(self.check('waffle1', 0, 'position')['ok'], False)
        self.assertIs(self.check('waffle1', 0, 'rmf')['ok'], True)

        self.report('waffle1', 0, xy=(0.0, 0.0))
        self.fleet(0, {'waffle1': {'x': 0.8, 'y': 0.0}})
        self.assertIs(self.check('waffle1', 0, 'rmf')['ok'], False)
        self.fleet(0)
        self.core.observe_nav2('waffle1', False, 0)
        self.assertIs(self.check('waffle1', 0, 'nav2')['ok'], False)
        ok, _ = self.core.move('waffle1', 'goal1', 0)
        self.assertFalse(ok)
        self.core.observe_nav2('waffle1', True, 0)
        self.assertTrue(self.core.all_ready(0))

    def test_simulated_nav2_excluded(self):
        tr = FakeTransport()
        core = ControlCore(NAMES, PLACES_XY, BOUNDS, tr, True)
        self.core = core
        self.ready_all(0)
        nav = self.check('waffle1', 0, 'nav2')
        self.assertIsNone(nav['ok'])
        self.assertEqual(nav['detail'], '모의라 확인 제외')
        self.assertTrue(core.ready('waffle1'))
        ok, _ = core.move('waffle1', 'goal1', 0)
        self.assertTrue(ok)

    def test_swap_exception(self):
        self.ready_all(0)
        self.report('waffle2', 0, state='CHARGING')
        for name in ('waffle1', 'waffle3', 'waffle4'):
            self.report(name, 3)
            self.core.observe_nav2(name, True, 3)
        self.fleet(3)
        st = self.core.status(3)
        self.assertTrue(st['robots']['waffle2']['swapping'])
        self.assertEqual(self.check('waffle2', 3, 'pi')['detail'], '배터리 교체 중')
        self.assertTrue(st['all_ready'])
        ok, msg = self.core.move('waffle1', 'goal1', 3)
        self.assertTrue(ok, msg)
        ok, msg = self.core.move('waffle2', 'goal2', 3)
        self.assertFalse(ok)
        self.assertIn('배터리 교체 중', msg)
        # 전원이 켜진 채 교체해도, 배터리가 낮아도 다른 로봇을 막지 않는다
        self.report('waffle2', 3, state='CHARGING', battery=20.0)
        self.assertTrue(self.core.status(3)['robots']['waffle2']['swapping'])
        self.assertTrue(self.core.all_ready(3))
        self.report('waffle2', 3, state='RETURNING')
        self.assertFalse(self.core.status(3)['robots']['waffle2']['swapping'])

    def test_pending_move_counts_as_moving(self):
        self.ready_all(0)
        spots = {'waffle1': (5.0, 5.0), 'waffle2': (5.0, 0.0), 'waffle3': (5.0, 9.0)}
        for name, xy in spots.items():
            self.report(name, 0, xy=xy)
        self.fleet(0, {n: {'x': x, 'y': y} for n, (x, y) in spots.items()})
        self.assertTrue(self.core.move('waffle1', 'home1', 0)[0])
        self.assertFalse(self.core.move('waffle2', 'home2', 0)[0])

    def test_late_response_keeps_newer_status(self):
        self.ready_all(0)
        self.core.move('waffle1', 'goal1', 0)
        self.core.observe_task('waffle1', 't1', 'completed', 1)
        self.core.on_response(self.tr.last_rid(), True, 't1', 'queued', '', 1)
        self.assertEqual(self.core.status(1)['robots']['waffle1']['task_status'], 'completed')
        self.assertEqual(self.core._active_tasks(), {})

    def test_stop_not_confirmed_while_move_pending_or_rmf_lost(self):
        self.steady_all(0)
        self.core.move('waffle1', 'goal1', 0)
        self.core.stop_all(0)
        self.steady_all(4)
        self.assertEqual(self.core.tick(4)['stop']['state'], 'requested')
        self.core.on_response(self.tr.last_rid(), False, '', '', 'x', 4)
        self.assertEqual(self.core.tick(4)['stop']['state'], 'confirmed')
        for name in NAMES:
            for t in (6, 7, 8):
                self.report(name, t)
        self.assertEqual(self.core.tick(8)['stop']['state'], 'requested')

    def test_stop_confirmed_is_stable_at_5hz(self):
        t = 0.0
        self.core.stop_all(0)
        states = []
        while t < 8:
            for name in NAMES:
                self.report(name, t)
            self.fleet(t)
            for k in range(4):
                states.append(self.core.tick(t + k * 0.05)['stop']['state'])
            t += 0.2
        self.assertEqual(set(states[states.index('confirmed'):]), {'confirmed'})

    def test_off_home_blocks_and_return_home_allowed(self):
        self.ready_all(0)
        self.report('waffle2', 0, xy=(5.0, 0.0))
        self.fleet(0, {'waffle2': {'x': 5.0, 'y': 0.0}})
        ok, msg = self.core.move('waffle1', 'goal1', 0)
        self.assertFalse(ok)
        self.assertEqual(msg,
                         '2호기가 출발 위치가 아닌 곳에 서 있습니다. 먼저 출발 위치로 보내세요.')

        self.report('waffle1', 0, xy=(5.0, 5.0))
        self.fleet(0, {'waffle1': {'x': 5.0, 'y': 5.0},
                       'waffle2': {'x': 5.0, 'y': 0.0}})
        ok, msg = self.core.move('waffle2', 'home2', 0)
        self.assertTrue(ok, msg)

    def test_return_home_blocked_if_anyone_moving(self):
        self.ready_all(0)
        self.report('waffle1', 0, xy=(5.0, 5.0))
        self.report('waffle2', 0, xy=(5.0, 0.0))
        self.core.observe_task('waffle3', 't3', 'underway', 0)
        self.fleet(0, {'waffle1': {'x': 5.0, 'y': 5.0},
                       'waffle2': {'x': 5.0, 'y': 0.0},
                       'waffle3': {'task_id': 't3'}})
        ok, msg = self.core.move('waffle2', 'home2', 0)
        self.assertFalse(ok)
        self.assertIn('출발 위치가 아닌 곳', msg)

    def test_destination_and_goal_rules(self):
        self.ready_all(0)
        self.core.observe_task('waffle2', 't2', 'underway', 0)
        self.report('waffle2', 0, xy=(2.0, 2.0))
        self.fleet(0, {'waffle2': {'task_id': 't2', 'x': 2.0, 'y': 2.0}})
        ok, msg = self.core.move('waffle1', 'goal1', 0)
        self.assertFalse(ok)
        self.assertIn('목적지 goal1 근처', msg)

        self.setUp()
        self.ready_all(0)
        self.core.observe_task('waffle2', 't2', 'underway', 0)
        self.core.observe_fleet({
            'waffle1': {'task_id': '', 'x': 0.0, 'y': 0.0},
            'waffle2': {'task_id': 't2', 'x': 10.0, 'y': 0.0},
            'waffle3': {'task_id': '', 'x': 10.0, 'y': 10.0},
            'waffle4': {'task_id': '', 'x': 0.0, 'y': 10.0},
        }, 0)
        ok, msg = self.core.move('waffle1', 'home1', 0)
        self.assertTrue(ok, msg)
        self.core.on_response(self.tr.last_rid(), True, 't1', 'queued', '', 0)
        self.core.tasks['t2']['goal'] = 'goal2'
        self.core.r['waffle2']['goal'] = 'goal2'
        ok, msg = self.core.move('waffle3', 'home3', 0)
        self.assertFalse(ok)
        self.assertIn('goal로 가는 중', msg)

        self.setUp()
        self.ready_all(0)
        self.core.observe_fleet({
            'waffle1': {'task_id': '', 'x': 0.0, 'y': 0.0},
            'waffle2': {'task_id': '', 'x': 10.0, 'y': 0.0},
            'waffle3': {'task_id': '', 'x': 10.0, 'y': 10.0},
            'waffle4': {'task_id': '', 'x': 0.0, 'y': 10.0},
        }, 0)
        # RMF 작업이 없어도 위치가 바뀌는 중이면 움직이는 로봇으로 본다
        self.report('waffle2', -0.4, xy=(10.0, 0.2))
        self.report('waffle2', 0)
        ok, msg = self.core.move('waffle1', 'goal1', 0)
        self.assertFalse(ok)
        self.assertIn('움직이는 중', msg)

    def test_duplicate_destination_and_home_ownership(self):
        self.ready_all(0)
        self.core.observe_task('waffle2', 't2', 'underway', 0)
        self.core.r['waffle2']['goal'] = 'home1'
        ok, msg = self.core.move('waffle1', 'home1', 0)
        self.assertFalse(ok)
        self.assertIn('home1로 이동 중', msg)

        ok, msg = self.core.move('waffle1', 'home2', 0)
        self.assertFalse(ok)
        self.assertIn('homeN은 waffleN만', msg)

    def test_duplicate_click(self):
        self.ready_all(0)
        ok, msg = self.core.move('waffle1', 'goal1', 0)
        self.assertTrue(ok, msg)
        self.assertEqual(self.core.status(0)['robots']['waffle1']['goal'], 'goal1')
        ok, msg = self.core.move('waffle1', 'goal1', 0)
        self.assertFalse(ok)
        self.assertIn('진행 중인 작업이나 응답 대기 요청', msg)
        self.core.on_response(self.tr.last_rid(), True, 't1', 'queued', '', 0)
        ok, msg = self.core.move('waffle1', 'goal2', 0)
        self.assertFalse(ok)
        self.assertEqual(self.core.status(0)['robots']['waffle1']['task_id'], 't1')
        self.assertEqual(len([c for c in self.tr.calls if c[0] == 'move']), 1)

    def test_no_response(self):
        self.ready_all(0)
        ok, _ = self.core.move('waffle1', 'goal1', 0)
        self.assertTrue(ok)
        self.ready_all(11)
        st = self.core.status(11)
        self.assertTrue(any('확인 안 됨' in h['text'] for h in st['history']))
        ok, msg = self.core.move('waffle1', 'goal2', 11)
        self.assertFalse(ok)
        self.assertIn('확인 안 됨', msg)
        self.core.on_response(self.tr.last_rid(), True, 't1', 'underway', '', 11)
        self.ready_all(11)
        ok, _ = self.core.move('waffle1', 'goal2', 11)
        self.assertFalse(ok)
        self.core.observe_task('waffle1', 't1', 'completed', 12)
        self.ready_all(12)
        self.ready_all(16)
        ok, _ = self.core.move('waffle1', 'goal2', 16)
        self.assertFalse(ok)
        self.ready_all(17)
        ok, msg = self.core.move('waffle1', 'goal2', 17)
        self.assertTrue(ok, msg)

    def test_cancel(self):
        self.ready_all(0)
        ok, msg = self.core.cancel('unknown', 0)
        self.assertFalse(ok)
        self.core.observe_task('waffle1', 't1', 'underway', 0)
        ok, msg = self.core.cancel('t1', 0)
        self.assertTrue(ok, msg)
        self.assertEqual(self.tr.calls[-1], ('cancel', 'formation_1', 't1'))
        self.core.tick(5)
        ok, msg = self.core.cancel('t1', 5)
        self.assertFalse(ok)
        self.assertIn('Open-RMF 연결', msg)

    def test_stop_all_when_not_ready(self):
        ok, msg = self.core.stop_all(0)
        self.assertTrue(ok, msg)
        self.assertTrue(self.core.move('waffle1', 'goal1', 0)[0] is False)
        ok, msg = self.core.release_stop(0)
        self.assertFalse(ok)
        self.assertEqual(self.core.status(0)['stop']['state'], 'requested')
        self.steady_all(0)
        self.assertEqual(self.core.tick(0)['stop']['state'], 'confirmed')
        ok, msg = self.core.release_stop(0)
        self.assertTrue(ok, msg)
        ok, msg = self.core.move('waffle1', 'goal1', 0)
        self.assertTrue(ok, msg)

    def test_stop_cancels_late_task_and_retries(self):
        self.ready_all(0)
        self.assertTrue(self.core.move('waffle1', 'goal1', 0)[0])
        rid = self.tr.last_rid()
        self.core.stop_all(0)
        self.core.on_response(rid, True, 't1', 'underway', '', 0)
        cancels = [c[2] for c in self.tr.calls if c[0] == 'cancel']
        self.assertIn('t1', cancels)
        self.core.observe_task('waffle2', 't2', 'queued', 0)
        self.core.tick(0)
        cancels = [c[2] for c in self.tr.calls if c[0] == 'cancel']
        self.assertIn('t2', cancels)
        self.core.tick(2.1)
        cancels = [c[2] for c in self.tr.calls if c[0] == 'cancel']
        self.assertGreaterEqual(cancels.count('t1'), 2)

    def test_stop_unconfirmed_when_disconnected_then_confirmed(self):
        self.steady_all(0)
        self.core.stop_all(0)
        self.steady_all(10, skip=('waffle3',))
        st = self.core.tick(10)
        self.assertEqual(st['stop']['state'], 'unconfirmed')
        self.assertEqual(st['stop']['message'],
                         '정지가 확인되지 않았습니다. 현장에서 비상정지하세요.')
        self.steady_all(12)
        self.assertEqual(self.core.tick(12)['stop']['state'], 'confirmed')

    def test_stop_confirmed_with_swapping_robot(self):
        self.steady_all(0)
        self.report('waffle4', 0, state='CHARGING')
        self.core.stop_all(0)
        self.steady_all(10, skip=('waffle4',))
        self.assertEqual(self.core.tick(10)['stop']['state'], 'confirmed')

    def test_history_limit_and_transport_failure(self):
        self.tr = FakeTransport(fail=True)
        self.core = ControlCore(NAMES, PLACES_XY, BOUNDS, self.tr, False)
        self.ready_all(0)
        ok, msg = self.core.move('waffle1', 'goal1', 0)
        self.assertFalse(ok)
        self.assertIn('이동 요청', msg)
        for i in range(40):
            self.core.tick(i)
        self.assertLessEqual(len(self.core.status(40)['history']), 30)


if __name__ == '__main__':
    unittest.main()
