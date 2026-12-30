"""OrderChecker 단위 시험."""

import unittest

from order_check import OrderChecker, valid_report

NAMES = ['waffle1', 'waffle2', 'waffle3']


def report(name, state, order, target, battery=80.0, x=0.0, y=0.0, yaw=0.0):
    return {
        'robot': name,
        'state': state,
        'order': order,
        'target': target,
        'battery_pct': battery,
        'battery_simulated': True,
        'x': x,
        'y': y,
        'yaw': yaw,
    }


class OrderCheckerTest(unittest.TestCase):
    def setUp(self):
        self.checker = OrderChecker(NAMES, grace_s=3.0, stale_s=2.0)
        self.t = 10.0
        self.last = {}
        self.send('waffle1', 'FORMATION', 1, '', 90.0)
        self.send('waffle2', 'FORMATION', 2, 'waffle1', 45.0)
        self.send('waffle3', 'FORMATION', 3, 'waffle2', 88.0)
        self.assertEqual(self.checker.evaluate(self.t)['verdict'], 'PASS')

    def send(self, name, state, order, target, battery=80.0, x=0.0, y=0.0, yaw=0.0):
        rep = report(name, state, order, target, battery, x, y, yaw)
        ok = self.checker.update(name, rep, self.t)
        self.assertTrue(ok, f'invalid report for {name}')
        self.last[name] = rep
        return self.checker.evaluate(self.t)

    def tick(self, seconds):
        steps = max(1, int(round(seconds / 0.2)))
        for _ in range(steps):
            self.t += seconds / steps
            for name, rep in self.last.items():
                self.checker.update(name, rep, self.t)
        return self.checker.evaluate(self.t)

    def test_waffle2_leave_and_return_expects_1_3_2(self):
        self.tick(0.2)
        self.send('waffle2', 'LEAVING', 0, '', 29.5)
        self.tick(0.2)
        self.send('waffle3', 'FORMATION', 2, 'waffle1')
        self.assertEqual(self.checker.baseline, ['waffle1', 'waffle3'])
        self.tick(3.5)
        self.send('waffle2', 'CHARGING', 0, '', 28.0)
        self.send('waffle2', 'RETURNING', 0, '', 95.0)
        self.assertEqual(self.checker.evaluate(self.t)['verdict'], 'PASS')

        self.tick(0.2)
        res = self.send('waffle2', 'FORMATION', 3, 'waffle3', 95.0)
        self.assertEqual(self.checker.baseline, ['waffle1', 'waffle3', 'waffle2'])
        self.assertEqual(res['verdict'], 'PASS')
        joins = [ev for ev in self.checker.events if ev['kind'] == '합류']
        self.assertEqual(len(joins), 1)
        self.assertEqual(joins[0]['verdict'], 'PASS')
        self.assertEqual(joins[0]['order'], 3)

    def test_return_with_1_2_3_fails_after_grace(self):
        self.tick(0.2)
        self.send('waffle2', 'LEAVING', 0, '', 29.0)
        self.send('waffle3', 'FORMATION', 2, 'waffle1')
        self.send('waffle2', 'CHARGING', 0, '', 25.0)
        self.send('waffle2', 'RETURNING', 0, '', 95.0)
        self.tick(0.2)
        res = self.send('waffle2', 'FORMATION', 2, 'waffle1', 95.0)
        self.assertEqual(self.checker.baseline, ['waffle1', 'waffle3', 'waffle2'])
        self.assertEqual(res['verdict'], 'TRANSITION')
        self.tick(0.2)
        self.send('waffle3', 'FORMATION', 3, 'waffle2', 86.0)
        res = self.checker.evaluate(self.t + 1.0)
        self.assertEqual(res['verdict'], 'TRANSITION')
        res = self.tick(3.5)
        self.assertEqual(res['verdict'], 'FAIL')
        self.assertIn('waffle2: 기대 3번 / 실제 2번', res['reason'])
        joins = [ev for ev in self.checker.events if ev['kind'] == '합류']
        self.assertEqual(joins[0]['verdict'], 'FAIL')

    def test_leader_leave_and_return_expects_2_3_1(self):
        self.tick(0.2)
        self.send('waffle1', 'LEAVING', 0, '', 29.0)
        self.send('waffle2', 'FORMATION', 1, '', 44.0)
        self.send('waffle3', 'FORMATION', 2, 'waffle2')
        self.assertEqual(self.checker.baseline, ['waffle2', 'waffle3'])
        self.send('waffle1', 'CHARGING', 0, '', 25.0)
        self.send('waffle1', 'RETURNING', 0, '', 95.0)
        self.tick(0.2)
        res = self.send('waffle1', 'FORMATION', 3, 'waffle3', 95.0)
        self.assertEqual(self.checker.baseline, ['waffle2', 'waffle3', 'waffle1'])
        self.assertEqual(res['verdict'], 'PASS')

    def test_wrong_target_only_fails(self):
        self.tick(0.2)
        self.checker.update('waffle3', report('waffle3', 'FORMATION', 3, 'waffle1'), self.t)
        res = self.checker.evaluate(self.t)
        self.assertEqual(res['verdict'], 'FAIL')
        self.assertIn('waffle3: 기대 추종 대상 waffle2 / 실제 waffle1', res['reason'])

    def test_dropout_is_unknown_with_reason(self):
        before = [ev['kind'] for ev in self.checker.events]
        self.t += 3.0
        res = self.checker.evaluate(self.t)
        self.assertEqual(res['verdict'], 'UNKNOWN')
        self.assertIn('waffle1: 마지막 수신', res['reason'])
        kinds = [ev['kind'] for ev in self.checker.events][len(before):]
        self.assertEqual(kinds.count('통신 두절'), 3)
        self.t += 0.1
        self.send('waffle1', 'FORMATION', 1, '', 89.0)
        kinds = [ev['kind'] for ev in self.checker.events][len(before):]
        self.assertEqual(kinds.count('통신 회복'), 1)
        self.assertEqual(self.checker.evaluate(self.t)['verdict'], 'UNKNOWN')

    def test_leaving_is_transition(self):
        self.tick(0.2)
        res = self.send('waffle2', 'LEAVING', 2, 'waffle1', 29.0)
        self.assertEqual(res['verdict'], 'TRANSITION')
        self.tick(0.2)
        res = self.send('waffle3', 'FORMATION', 2, 'waffle1', 86.0)
        self.assertEqual(res['verdict'], 'TRANSITION')

    def test_duplicate_order_fails(self):
        self.tick(0.2)
        self.send('waffle2', 'FORMATION', 1, 'waffle1', 44.0)
        self.send('waffle3', 'FORMATION', 2, 'waffle2', 86.0)
        res = self.checker.evaluate(self.t)
        self.assertEqual(res['verdict'], 'FAIL')
        self.assertIn('waffle2: 기대 2번 / 실제 1번', res['reason'])

    def test_rebase_rejects_duplicate_and_gap(self):
        self.tick(0.2)
        self.send('waffle1', 'FORMATION', 1, '', 89.0)
        self.send('waffle2', 'FORMATION', 1, 'waffle1', 44.0)
        self.send('waffle3', 'FORMATION', 3, 'waffle2', 86.0)
        self.assertFalse(self.checker.rebase(self.t)['ok'])
        self.assertEqual(self.checker.baseline, NAMES)

        self.send('waffle3', 'FORMATION', 0, '', 86.0)
        self.assertFalse(self.checker.rebase(self.t)['ok'])
        self.assertEqual(self.checker.baseline, NAMES)
        self.assertEqual([ev['kind'] for ev in self.checker.events].count('기준 재설정 거부'), 2)

    def test_rebase_accepts_contiguous_orders(self):
        self.tick(0.2)
        self.send('waffle1', 'FORMATION', 3, 'waffle3', 89.0)
        self.send('waffle2', 'FORMATION', 1, '', 44.0)
        self.send('waffle3', 'FORMATION', 2, 'waffle2', 86.0)
        result = self.checker.rebase(self.t)
        self.assertTrue(result['ok'])
        self.assertEqual(self.checker.baseline, ['waffle2', 'waffle3', 'waffle1'])
        self.assertEqual(self.checker.evaluate(self.t)['verdict'], 'PASS')

    def test_invalid_report_ignored(self):
        self.assertFalse(self.checker.update('waffle1', {}, self.t))
        bad = report('waffle1', 'FORMATION', 1, '', 90.0)
        bad['x'] = float('nan')
        self.assertFalse(self.checker.update('waffle1', bad, self.t))
        bad = report('waffle2', 'FORMATION', 1, '', 90.0)
        self.assertFalse(self.checker.update('waffle1', bad, self.t))
        self.assertEqual(self.checker.evaluate(self.t)['verdict'], 'PASS')

    def test_missed_leaving_removes_from_baseline(self):
        self.tick(0.2)
        self.send('waffle2', 'CHARGING', 0, '', 28.0)
        self.send('waffle3', 'FORMATION', 2, 'waffle1')
        self.assertEqual(self.checker.baseline, ['waffle1', 'waffle3'])
        kinds = [ev['kind'] for ev in self.checker.events]
        self.assertIn('이탈 시작', kinds)
        self.assertIn('교체 위치 도착', kinds)


    def test_leaving_wrong_order_stays_transition_then_fails_after_grace(self):
        self.tick(0.2)
        self.send('waffle2', 'LEAVING', 0, '', 29.5)
        self.tick(0.2)
        res = self.send('waffle3', 'FORMATION', 7, 'waffle1', 88.0)
        self.assertEqual(res['verdict'], 'TRANSITION')
        res = self.tick(3.5)
        self.assertEqual(res['verdict'], 'FAIL')
        self.assertIn('waffle3: 기대 2번 / 실제 7번', res['reason'])

    def test_leaving_robot_keeps_pre_leave_value_beyond_grace_stays_transition(self):
        self.tick(0.2)
        res = self.send('waffle2', 'LEAVING', 2, 'waffle1', 29.5)
        self.assertEqual(res['verdict'], 'TRANSITION')
        res = self.tick(5.2)
        self.assertEqual(res['verdict'], 'TRANSITION')
        self.assertIn('이탈 진행 중', res['reason'])

    def test_wrong_join_releave_becomes_unconfirmed_and_stays_unconfirmed(self):
        self.tick(0.2)
        self.send('waffle2', 'LEAVING', 0, '', 29.5)
        self.tick(0.2)
        self.send('waffle3', 'FORMATION', 2, 'waffle1', 88.0)
        self.send('waffle2', 'CHARGING', 0, '', 25.0)
        self.send('waffle2', 'RETURNING', 0, '', 95.0)
        self.tick(0.2)
        res = self.send('waffle2', 'FORMATION', 2, 'waffle1', 95.0)
        self.assertEqual(res['verdict'], 'TRANSITION')
        self.tick(1.0)
        res = self.send('waffle2', 'LEAVING', 0, '', 94.0)
        joins = [ev for ev in self.checker.events if ev['kind'] == '합류']
        self.assertEqual(len(joins), 1)
        self.assertEqual(joins[0]['verdict'], '미확정')
        res = self.tick(0.2)
        res = self.send('waffle3', 'FORMATION', 2, 'waffle1', 88.0)
        res = self.tick(3.5)
        self.assertEqual(res['verdict'], 'PASS')
        joins = [ev for ev in self.checker.events if ev['kind'] == '합류']
        self.assertEqual(len(joins), 1)
        self.assertEqual(joins[0]['verdict'], '미확정')

    def test_two_robots_leave_back_to_back_and_reports_follow_each_step(self):
        self.tick(0.2)
        self.send('waffle1', 'LEAVING', 0, '', 29.0)
        self.tick(0.2)
        res = self.send('waffle2', 'FORMATION', 1, '', 44.0)
        res = self.send('waffle3', 'FORMATION', 2, 'waffle2', 86.0)
        self.assertEqual(res['verdict'], 'PASS')
        self.send('waffle2', 'LEAVING', 0, '', 28.0)
        self.tick(0.2)
        res = self.send('waffle3', 'FORMATION', 1, '', 86.0)
        self.assertEqual(res['verdict'], 'PASS')
        self.tick(3.5)
        res = self.checker.evaluate(self.t)
        self.assertEqual(res['verdict'], 'PASS')
        self.assertEqual(self.checker.baseline, ['waffle3'])

    def test_leaving_robot_order_zero_other_keeps_old_value_stays_transition(self):
        self.tick(0.2)
        self.send('waffle2', 'LEAVING', 0, '', 29.5)
        self.tick(0.2)
        res = self.send('waffle3', 'FORMATION', 3, 'waffle2', 86.0)
        self.assertEqual(res['verdict'], 'TRANSITION')
        res = self.tick(10.0)
        self.assertEqual(res['verdict'], 'TRANSITION')
        self.assertIn('이탈 진행 중', res['reason'])

    def test_leaving_robot_charging_but_other_still_old_value_fails(self):
        self.tick(0.2)
        self.send('waffle2', 'LEAVING', 0, '', 29.5)
        self.tick(0.2)
        res = self.send('waffle3', 'FORMATION', 3, 'waffle2', 86.0)
        self.assertEqual(res['verdict'], 'TRANSITION')
        self.tick(10.0)
        res = self.send('waffle2', 'CHARGING', 0, '', 28.0)
        self.assertEqual(res['verdict'], 'FAIL')
        self.assertIn('waffle3', res['reason'])

    def test_leaving_robot_order_zero_other_wrong_value_fails_after_grace(self):
        self.tick(0.2)
        self.send('waffle2', 'LEAVING', 0, '', 29.5)
        self.tick(0.2)
        res = self.send('waffle3', 'FORMATION', 7, 'waffle1', 86.0)
        self.assertEqual(res['verdict'], 'TRANSITION')
        res = self.tick(3.5)
        self.assertEqual(res['verdict'], 'FAIL')
        self.assertIn('waffle3', res['reason'])

    def test_valid_report_null_rules(self):
        base = report('waffle1', 'FORMATION', 1, '')
        self.assertTrue(valid_report(base))
        self.assertTrue(valid_report(dict(base, battery_pct=None)))
        self.assertTrue(valid_report(dict(base, x=None, y=None, yaw=None)))
        self.assertTrue(valid_report(dict(base, order=None, target=None)))
        self.assertFalse(valid_report(dict(base, order=None)))
        self.assertFalse(valid_report(dict(base, target=None)))
        self.assertFalse(valid_report(dict(base, x=None)))
        self.assertFalse(valid_report(dict(base, x=None, y=None)))
        self.assertFalse(valid_report(dict(base, y=None, yaw=0.0)))
        self.assertFalse(valid_report(dict(base, battery_pct=float('nan'))))
        self.assertFalse(valid_report(dict(base, battery_pct=101.0)))
        self.assertFalse(valid_report(dict(base, x=float('nan'), y=None, yaw=None)))

    def test_undecided_order_is_unknown_not_dropout_and_rebase_rejected(self):
        self.tick(0.2)
        before = [ev['kind'] for ev in self.checker.events]
        rep = report('waffle2', 'FORMATION', None, None, None, None, None, None)
        self.assertTrue(self.checker.update('waffle2', rep, self.t))
        self.last['waffle2'] = rep
        res = self.checker.evaluate(self.t)
        self.assertEqual(res['verdict'], 'UNKNOWN')
        self.assertEqual(res['reason'], 'waffle2: 순번 미정(다른 로봇의 보고를 기다리는 중)')
        kinds = [ev['kind'] for ev in self.checker.events][len(before):]
        self.assertEqual(kinds.count('통신 두절'), 0)
        self.assertFalse(self.checker.rebase(self.t)['ok'])
        self.assertEqual(self.checker.baseline, NAMES)
        kinds = [ev['kind'] for ev in self.checker.events][len(before):]
        self.assertIn('기준 재설정 거부', kinds)
        res = self.tick(3.5)
        self.assertEqual(res['verdict'], 'UNKNOWN')
        self.assertIn('순번 미정', res['reason'])
        kinds = [ev['kind'] for ev in self.checker.events][len(before):]
        self.assertEqual(kinds.count('통신 두절'), 0)

    def test_null_battery_and_pose_keep_state_events_and_baseline(self):
        self.tick(0.2)
        res = self.send('waffle2', 'LEAVING', 0, '', None, None, None, None)
        self.assertEqual(self.checker.baseline, ['waffle1', 'waffle3'])
        ev = self.checker.events[-1]
        self.assertEqual(ev['kind'], '이탈 시작')
        self.assertIn('측정값 없음', ev['detail'])
        self.assertIsNone(ev['battery_pct'])
        self.assertIn('이탈 진행 중', res['reason'])

        res = self.send('waffle3', 'FORMATION', 2, 'waffle1', None, None, None, None)
        self.assertEqual(res['verdict'], 'PASS')
        self.send('waffle2', 'CHARGING', 0, '', None, None, None, None)
        self.assertEqual(self.checker.events[-1]['kind'], '교체 위치 도착')
        self.assertEqual(self.checker.events[-1]['detail'],
                         '배터리 교체 위치 도착 (배터리 측정값 없음)')
        self.send('waffle2', 'RETURNING', 0, '', None, None, None, None)
        self.assertEqual(self.checker.events[-1]['kind'], '복귀 시작')
        self.assertEqual(self.checker.events[-1]['detail'],
                         '배터리 교체 후 복귀 시작 (배터리 측정값 없음)')
        self.tick(0.2)
        res = self.send('waffle2', 'FORMATION', 3, 'waffle3', None, None, None, None)
        self.assertEqual(res['verdict'], 'PASS')
        self.assertEqual(self.checker.baseline, ['waffle1', 'waffle3', 'waffle2'])
        joins = [ev for ev in self.checker.events if ev['kind'] == '합류']
        self.assertEqual(len(joins), 1)
        self.assertIn('측정값 없음', joins[0]['detail'])
        self.assertEqual(joins[0]['verdict'], 'PASS')


class FourRobotOrderCheckerTest(unittest.TestCase):
    def test_four_robot_waffle2_leave_and_rejoin_pass(self):
        names = ['waffle1', 'waffle2', 'waffle3', 'waffle4']
        checker = OrderChecker(names, grace_s=3.0, stale_s=2.0)
        t = 10.0
        last = {}
        def send(name, state, order, target, battery=80.0):
            rep = report(name, state, order, target, battery)
            self.assertTrue(checker.update(name, rep, t))
            last[name] = rep
            return checker.evaluate(t)
        def tick(seconds):
            nonlocal t
            steps = max(1, int(round(seconds / 0.2)))
            for _ in range(steps):
                t += seconds / steps
                for name, rep in last.items():
                    checker.update(name, rep, t)
            return checker.evaluate(t)

        send('waffle1', 'FORMATION', 1, '', 90.0)
        send('waffle2', 'FORMATION', 2, 'waffle1', 45.0)
        send('waffle3', 'FORMATION', 3, 'waffle2', 88.0)
        send('waffle4', 'FORMATION', 4, 'waffle3', 87.0)
        self.assertEqual(checker.evaluate(t)['verdict'], 'PASS')

        tick(0.2)
        send('waffle2', 'LEAVING', 0, '', 29.5)
        tick(0.2)
        send('waffle3', 'FORMATION', 2, 'waffle1', 88.0)
        send('waffle4', 'FORMATION', 3, 'waffle3', 87.0)
        self.assertEqual(checker.baseline, ['waffle1', 'waffle3', 'waffle4'])
        tick(3.5)
        send('waffle2', 'CHARGING', 0, '', 28.0)
        send('waffle2', 'RETURNING', 0, '', 95.0)
        tick(0.2)
        res = send('waffle2', 'FORMATION', 4, 'waffle4', 95.0)
        self.assertEqual(checker.baseline, ['waffle1', 'waffle3', 'waffle4', 'waffle2'])
        self.assertEqual(res['verdict'], 'PASS')

    def test_four_robot_wrong_order_after_rejoin_fails(self):
        names = ['waffle1', 'waffle2', 'waffle3', 'waffle4']
        checker = OrderChecker(names, grace_s=3.0, stale_s=2.0)
        t = 10.0
        last = {}
        def send(name, state, order, target, battery=80.0):
            rep = report(name, state, order, target, battery)
            self.assertTrue(checker.update(name, rep, t))
            last[name] = rep
            return checker.evaluate(t)
        def tick(seconds):
            nonlocal t
            steps = max(1, int(round(seconds / 0.2)))
            for _ in range(steps):
                t += seconds / steps
                for name, rep in last.items():
                    checker.update(name, rep, t)
            return checker.evaluate(t)

        send('waffle1', 'FORMATION', 1, '', 90.0)
        send('waffle2', 'FORMATION', 2, 'waffle1', 45.0)
        send('waffle3', 'FORMATION', 3, 'waffle2', 88.0)
        send('waffle4', 'FORMATION', 4, 'waffle3', 87.0)
        tick(0.2)
        send('waffle2', 'LEAVING', 0, '', 29.5)
        send('waffle3', 'FORMATION', 2, 'waffle1', 88.0)
        send('waffle4', 'FORMATION', 3, 'waffle3', 87.0)
        send('waffle2', 'CHARGING', 0, '', 25.0)
        send('waffle2', 'RETURNING', 0, '', 95.0)
        tick(0.2)
        # 잘못된 순번: 모두 원래 순번으로 보고
        send('waffle2', 'FORMATION', 2, 'waffle1', 95.0)
        send('waffle3', 'FORMATION', 3, 'waffle2', 88.0)
        send('waffle4', 'FORMATION', 4, 'waffle3', 87.0)
        res = tick(3.5)
        self.assertEqual(res['verdict'], 'FAIL')


class FourRobotOrderCheckerTest(unittest.TestCase):
    def test_four_robot_waffle2_leave_and_rejoin_pass(self):
        names = ['waffle1', 'waffle2', 'waffle3', 'waffle4']
        checker = OrderChecker(names, grace_s=3.0, stale_s=2.0)
        t = 10.0
        last = {}
        def send(name, state, order, target, battery=80.0):
            rep = report(name, state, order, target, battery)
            self.assertTrue(checker.update(name, rep, t))
            last[name] = rep
            return checker.evaluate(t)
        def tick(seconds):
            nonlocal t
            steps = max(1, int(round(seconds / 0.2)))
            for _ in range(steps):
                t += seconds / steps
                for name, rep in last.items():
                    checker.update(name, rep, t)
            return checker.evaluate(t)

        send('waffle1', 'FORMATION', 1, '', 90.0)
        send('waffle2', 'FORMATION', 2, 'waffle1', 45.0)
        send('waffle3', 'FORMATION', 3, 'waffle2', 88.0)
        send('waffle4', 'FORMATION', 4, 'waffle3', 87.0)
        self.assertEqual(checker.evaluate(t)['verdict'], 'PASS')

        tick(0.2)
        send('waffle2', 'LEAVING', 0, '', 29.5)
        tick(0.2)
        send('waffle3', 'FORMATION', 2, 'waffle1', 88.0)
        send('waffle4', 'FORMATION', 3, 'waffle3', 87.0)
        self.assertEqual(checker.baseline, ['waffle1', 'waffle3', 'waffle4'])
        tick(3.5)
        send('waffle2', 'CHARGING', 0, '', 28.0)
        send('waffle2', 'RETURNING', 0, '', 95.0)
        tick(0.2)
        res = send('waffle2', 'FORMATION', 4, 'waffle4', 95.0)
        self.assertEqual(checker.baseline, ['waffle1', 'waffle3', 'waffle4', 'waffle2'])
        self.assertEqual(res['verdict'], 'PASS')

    def test_four_robot_wrong_order_after_rejoin_fails(self):
        names = ['waffle1', 'waffle2', 'waffle3', 'waffle4']
        checker = OrderChecker(names, grace_s=3.0, stale_s=2.0)
        t = 10.0
        last = {}
        def send(name, state, order, target, battery=80.0):
            rep = report(name, state, order, target, battery)
            self.assertTrue(checker.update(name, rep, t))
            last[name] = rep
            return checker.evaluate(t)
        def tick(seconds):
            nonlocal t
            steps = max(1, int(round(seconds / 0.2)))
            for _ in range(steps):
                t += seconds / steps
                for name, rep in last.items():
                    checker.update(name, rep, t)
            return checker.evaluate(t)

        send('waffle1', 'FORMATION', 1, '', 90.0)
        send('waffle2', 'FORMATION', 2, 'waffle1', 45.0)
        send('waffle3', 'FORMATION', 3, 'waffle2', 88.0)
        send('waffle4', 'FORMATION', 4, 'waffle3', 87.0)
        tick(0.2)
        send('waffle2', 'LEAVING', 0, '', 29.5)
        send('waffle3', 'FORMATION', 2, 'waffle1', 88.0)
        send('waffle4', 'FORMATION', 3, 'waffle3', 87.0)
        send('waffle2', 'CHARGING', 0, '', 25.0)
        send('waffle2', 'RETURNING', 0, '', 95.0)
        tick(0.2)
        # 잘못된 순번: 모두 원래 순번으로 보고
        send('waffle2', 'FORMATION', 2, 'waffle1', 95.0)
        send('waffle3', 'FORMATION', 3, 'waffle2', 88.0)
        send('waffle4', 'FORMATION', 4, 'waffle3', 87.0)
        res = tick(3.5)
        self.assertEqual(res['verdict'], 'FAIL')


class RestartEventTest(unittest.TestCase):
    def test_unsettled_state_after_restart_makes_no_events(self):
        names = ['waffle1', 'waffle2', 'waffle3']
        checker = OrderChecker(names)

        def send(name, state, order, target, now):
            checker.update(name, {
                'robot': name, 'state': state, 'order': order, 'target': target,
                'battery_pct': 50.0, 'battery_simulated': True,
                'x': None, 'y': None, 'yaw': None}, now)
        for name, order, target in zip(names, (1, 2, 3), ('', 'waffle1', 'waffle2')):
            send(name, 'FORMATION', order, target, 0.0)
        send('waffle2', 'LEAVING', 0, '', 1.0)
        send('waffle2', 'CHARGING', 0, '', 2.0)
        before = len(checker.events)
        send('waffle2', 'FORMATION', None, None, 3.0)
        send('waffle2', 'CHARGING', 0, '', 3.2)
        self.assertEqual(len(checker.events), before)
        self.assertEqual(checker.baseline, ['waffle1', 'waffle3'])


    def test_leaving_wrong_order_stays_transition_then_fails_after_grace(self):
        self.tick(0.2)
        self.send('waffle2', 'LEAVING', 0, '', 29.5)
        self.tick(0.2)
        res = self.send('waffle3', 'FORMATION', 7, 'waffle1', 88.0)
        self.assertEqual(res['verdict'], 'TRANSITION')
        res = self.tick(3.5)
        self.assertEqual(res['verdict'], 'FAIL')
        self.assertIn('waffle3: 기대 2번 / 실제 7번', res['reason'])

    def test_leaving_robot_keeps_pre_leave_value_beyond_grace_stays_transition(self):
        self.tick(0.2)
        res = self.send('waffle2', 'LEAVING', 2, 'waffle1', 29.5)
        self.assertEqual(res['verdict'], 'TRANSITION')
        res = self.tick(5.2)
        self.assertEqual(res['verdict'], 'TRANSITION')
        self.assertIn('이탈 진행 중', res['reason'])

    def test_wrong_join_releave_becomes_unconfirmed_and_stays_unconfirmed(self):
        self.tick(0.2)
        self.send('waffle2', 'LEAVING', 0, '', 29.5)
        self.tick(0.2)
        self.send('waffle3', 'FORMATION', 2, 'waffle1', 88.0)
        self.send('waffle2', 'CHARGING', 0, '', 25.0)
        self.send('waffle2', 'RETURNING', 0, '', 95.0)
        self.tick(0.2)
        res = self.send('waffle2', 'FORMATION', 2, 'waffle1', 95.0)
        self.assertEqual(res['verdict'], 'TRANSITION')
        self.tick(1.0)
        res = self.send('waffle2', 'LEAVING', 0, '', 94.0)
        self.assertEqual(res['verdict'], 'TRANSITION')
        joins = [ev for ev in self.checker.events if ev['kind'] == '합류']
        self.assertEqual(len(joins), 1)
        self.assertEqual(joins[0]['verdict'], '미확정')
        res = self.tick(0.2)
        res = self.send('waffle3', 'FORMATION', 2, 'waffle1', 88.0)
        res = self.tick(3.5)
        self.assertEqual(res['verdict'], 'PASS')
        joins = [ev for ev in self.checker.events if ev['kind'] == '합류']
        self.assertEqual(len(joins), 1)
        self.assertEqual(joins[0]['verdict'], '미확정')

    def test_two_robots_leave_back_to_back_and_reports_follow_each_step(self):
        self.tick(0.2)
        self.send('waffle1', 'LEAVING', 0, '', 29.0)
        self.tick(0.2)
        res = self.send('waffle2', 'FORMATION', 1, '', 44.0)
        self.assertEqual(res['verdict'], 'TRANSITION')
        res = self.send('waffle3', 'FORMATION', 2, 'waffle2', 86.0)
        self.assertEqual(res['verdict'], 'TRANSITION')
        self.send('waffle2', 'LEAVING', 0, '', 28.0)
        self.tick(0.2)
        res = self.send('waffle3', 'FORMATION', 1, '', 86.0)
        self.assertEqual(res['verdict'], 'TRANSITION')
        self.tick(3.5)
        res = self.checker.evaluate(self.t)
        self.assertEqual(res['verdict'], 'PASS')
        self.assertEqual(self.checker.baseline, ['waffle3'])


if __name__ == '__main__':
    unittest.main()
