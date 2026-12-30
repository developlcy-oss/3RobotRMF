"""Membership 순수 로직 단위 시험."""

import unittest

from membership import Membership, battery_percent

NAMES = ['waffle1', 'waffle2', 'waffle3']


def snapshot(membership):
    return {name: dict(rec) for name, rec in membership.records.items()}


class MembershipTest(unittest.TestCase):
    def setUp(self):
        self.m = {name: Membership(name, NAMES) for name in NAMES}

    def exchange(self, sender, target=None):
        records = snapshot(self.m[sender])
        targets = [target] if target else [n for n in NAMES if n != sender]
        for name in targets:
            self.assertTrue(self.m[name].merge(sender, records))
        return records

    def gossip(self):
        for sender in NAMES:
            self.exchange(sender)
        for name in NAMES:
            self.assertTrue(self.m[name].ready)

    def apply(self, name, cmd):
        ok, reason = self.m[name].request(cmd)
        self.assertTrue(ok, reason)
        self.gossip()
        return reason

    def orders(self):
        return {name: self.m[name].order_target() for name in NAMES}

    def test_initial_records_and_ready_gate(self):
        expected = {
            'waffle1': {'rev': 0, 'state': 'FORMATION', 'cleared': False, 'seq': 0},
            'waffle2': {'rev': 0, 'state': 'FORMATION', 'cleared': False, 'seq': 1},
            'waffle3': {'rev': 0, 'state': 'FORMATION', 'cleared': False, 'seq': 2},
        }
        for name, membership in self.m.items():
            self.assertEqual(membership.records, expected)
            self.assertFalse(membership.ready)
            self.assertEqual(membership.order_target(), (None, None))
            ok, reason = membership.request('LEAVING')
            self.assertFalse(ok)
            self.assertIn('ready 전', reason)
            self.assertEqual(membership.records[name]['rev'], 0)

        self.assertTrue(self.m['waffle1'].merge('waffle2', snapshot(self.m['waffle2'])))
        self.assertFalse(self.m['waffle1'].ready)
        self.assertTrue(self.m['waffle1'].merge('waffle3', snapshot(self.m['waffle3'])))
        self.assertTrue(self.m['waffle1'].ready)
        self.assertEqual(self.m['waffle1'].order_target(), (1, ''))

        single = Membership('waffle1', ['waffle1'])
        self.assertTrue(single.ready)
        self.assertEqual(single.order_target(), (1, ''))

    def test_waffle2_leave_cleared_and_rejoin(self):
        self.gossip()
        self.assertEqual(self.orders(), {
            'waffle1': (1, ''), 'waffle2': (2, 'waffle1'), 'waffle3': (3, 'waffle2'),
        })

        self.apply('waffle2', 'LEAVING')
        self.assertEqual(self.m['waffle2'].order_target(), (0, ''))
        self.assertFalse(self.m['waffle2'].records['waffle2']['cleared'])
        self.assertEqual(self.m['waffle3'].order_target(), (3, 'waffle2'))
        self.assertEqual(self.m['waffle1'].order_target(), (1, ''))

        self.apply('waffle2', 'CLEARED')
        self.assertTrue(self.m['waffle2'].records['waffle2']['cleared'])
        self.assertEqual(self.m['waffle2'].order_target(), (0, ''))
        self.assertEqual(self.m['waffle3'].order_target(), (2, 'waffle1'))

        self.apply('waffle2', 'CHARGING')
        self.apply('waffle2', 'RETURNING')
        self.apply('waffle2', 'FORMATION')
        self.assertEqual(self.m['waffle2'].records['waffle2']['seq'], 3)
        self.assertEqual(self.orders(), {
            'waffle1': (1, ''), 'waffle3': (2, 'waffle1'), 'waffle2': (3, 'waffle3'),
        })

    def test_leader_leave_cleared_and_rejoin(self):
        self.gossip()
        self.apply('waffle1', 'LEAVING')
        self.assertEqual(self.m['waffle1'].order_target(), (0, ''))
        self.assertEqual(self.m['waffle3'].order_target(), (3, 'waffle2'))
        self.apply('waffle1', 'CLEARED')
        self.assertEqual(self.m['waffle2'].order_target(), (1, ''))
        self.assertEqual(self.m['waffle3'].order_target(), (2, 'waffle2'))
        self.apply('waffle1', 'CHARGING')
        self.apply('waffle1', 'RETURNING')
        self.apply('waffle1', 'FORMATION')
        self.assertEqual(self.orders(), {
            'waffle2': (1, ''), 'waffle3': (2, 'waffle2'), 'waffle1': (3, 'waffle3'),
        })

    def test_restart_while_charging_recovers_own_state_from_peers(self):
        self.gossip()
        self.apply('waffle2', 'LEAVING')
        self.apply('waffle2', 'CLEARED')
        self.apply('waffle2', 'CHARGING')
        old_rev = self.m['waffle2'].records['waffle2']['rev']

        self.m['waffle2'] = Membership('waffle2', NAMES)
        self.assertEqual(self.m['waffle2'].records['waffle2']['state'], 'FORMATION')
        self.gossip()
        self.assertEqual(self.m['waffle2'].records['waffle2']['state'], 'CHARGING')
        self.assertEqual(self.m['waffle2'].records['waffle2']['rev'], old_rev)
        self.assertEqual(self.m['waffle2'].order_target(), (0, ''))
        self.assertEqual(self.m['waffle3'].order_target(), (2, 'waffle1'))

        self.apply('waffle2', 'RETURNING')
        self.apply('waffle2', 'FORMATION')
        self.assertEqual(self.m['waffle2'].order_target(), (3, 'waffle3'))

    def test_restart_after_join_keeps_third_order(self):
        self.gossip()
        self.apply('waffle2', 'LEAVING')
        self.apply('waffle2', 'CLEARED')
        self.apply('waffle2', 'CHARGING')
        self.apply('waffle2', 'RETURNING')
        self.apply('waffle2', 'FORMATION')

        self.m['waffle2'] = Membership('waffle2', NAMES)
        self.gossip()
        self.assertEqual(self.m['waffle2'].records['waffle2']['seq'], 3)
        self.assertEqual(self.m['waffle2'].order_target(), (3, 'waffle3'))
        self.assertEqual(self.orders(), {
            'waffle1': (1, ''), 'waffle3': (2, 'waffle1'), 'waffle2': (3, 'waffle3'),
        })

    def test_partial_records_do_not_make_ready(self):
        names = ['waffle1', 'waffle2', 'waffle3']
        member = Membership('waffle1', names)
        full = Membership('waffle2', names).records
        for sender in ('waffle2', 'waffle3'):
            self.assertFalse(member.merge(sender, {}))
            self.assertFalse(member.merge(sender, {'waffle2': full['waffle2']}))
        self.assertFalse(member.ready)

    def test_stale_rev_ignored(self):
        self.gossip()
        initial = snapshot(self.m['waffle2'])
        self.apply('waffle2', 'LEAVING')
        self.apply('waffle2', 'CLEARED')
        after = snapshot(self.m['waffle2'])

        self.assertTrue(self.m['waffle1'].merge('waffle2', initial))
        self.assertEqual(snapshot(self.m['waffle1']), after)
        older = {n: dict(r) for n, r in after.items()}
        older['waffle2']['rev'] -= 1
        older['waffle2']['state'] = 'FORMATION'
        older['waffle2']['cleared'] = False
        self.assertTrue(self.m['waffle1'].merge('waffle2', older))
        self.assertEqual(snapshot(self.m['waffle1']), after)

    def test_malformed_messages_ignored(self):
        target = Membership('waffle1', NAMES)
        valid = snapshot(self.m['waffle2'])
        bad_records = [None, '문자열', [], {'waffle4': dict(valid['waffle2'])}]
        for field in ('rev', 'state', 'cleared', 'seq'):
            incomplete = {n: dict(r) for n, r in valid.items()}
            del incomplete['waffle2'][field]
            bad_records.append(incomplete)
        extra = {n: dict(r) for n, r in valid.items()}
        extra['waffle2']['extra'] = 1
        bad_records.append(extra)
        for rev in (True, -1, 1.5, float('nan'), '1'):
            variant = {n: dict(r) for n, r in valid.items()}
            variant['waffle2']['rev'] = rev
            bad_records.append(variant)
        for state in ('IDLE', None, 1):
            variant = {n: dict(r) for n, r in valid.items()}
            variant['waffle2']['state'] = state
            bad_records.append(variant)
        for cleared in (1, 'False', None):
            variant = {n: dict(r) for n, r in valid.items()}
            variant['waffle2']['cleared'] = cleared
            bad_records.append(variant)
        for seq in (-1, 1.0, float('nan'), '1'):
            variant = {n: dict(r) for n, r in valid.items()}
            variant['waffle2']['seq'] = seq
            bad_records.append(variant)

        before = snapshot(target)
        heard = set(target.heard)
        for sender in ('outsider', None, 1, ''):
            self.assertFalse(target.merge(sender, valid))
        for records in bad_records:
            self.assertFalse(target.merge('waffle2', records))
        self.assertEqual(snapshot(target), before)
        self.assertEqual(target.heard, heard)

    def test_invalid_and_duplicate_transitions_rejected(self):
        self.gossip()

        def reject(membership, cmd):
            before = snapshot(membership)
            ok, reason = membership.request(cmd)
            self.assertFalse(ok, f'{cmd}가 허용되면 안 됩니다')
            self.assertTrue(reason)
            self.assertEqual(snapshot(membership), before)

        reject(self.m['waffle2'], 'FORMATION')
        reject(self.m['waffle2'], 'CHARGING')
        reject(self.m['waffle2'], 'RETURNING')
        reject(self.m['waffle2'], 'CLEARED')
        reject(self.m['waffle2'], 'UNKNOWN')
        reject(self.m['waffle2'], None)
        reject(self.m['waffle2'], 1)

        self.apply('waffle2', 'LEAVING')
        reject(self.m['waffle2'], 'LEAVING')
        reject(self.m['waffle2'], 'FORMATION')
        reject(self.m['waffle2'], 'RETURNING')
        self.apply('waffle2', 'CLEARED')
        reject(self.m['waffle2'], 'CLEARED')
        reject(self.m['waffle2'], 'FORMATION')

        self.apply('waffle2', 'CHARGING')
        reject(self.m['waffle2'], 'CHARGING')
        reject(self.m['waffle2'], 'LEAVING')
        reject(self.m['waffle2'], 'FORMATION')
        reject(self.m['waffle2'], 'CLEARED')

        self.apply('waffle2', 'RETURNING')
        reject(self.m['waffle2'], 'RETURNING')
        reject(self.m['waffle2'], 'CHARGING')
        reject(self.m['waffle2'], 'LEAVING')
        reject(self.m['waffle2'], 'CLEARED')

    def test_four_robots_waffle2_leave_and_rejoin_1_3_4_2(self):
        names = ['waffle1', 'waffle2', 'waffle3', 'waffle4']
        m = {name: Membership(name, names) for name in names}
        def gossip():
            for sender in names:
                rec = {k: dict(v) for k, v in m[sender].records.items()}
                for target in names:
                    if target != sender:
                        self.assertTrue(m[target].merge(sender, rec))
            for name in names:
                self.assertTrue(m[name].ready)
        def apply(name, cmd):
            ok, reason = m[name].request(cmd)
            self.assertTrue(ok, reason)
            gossip()
        gossip()
        apply('waffle2', 'LEAVING')
        apply('waffle2', 'CLEARED')
        # 3,4가 한 칸씩 당김
        self.assertEqual(m['waffle3'].order_target(), (2, 'waffle1'))
        self.assertEqual(m['waffle4'].order_target(), (3, 'waffle3'))
        apply('waffle2', 'CHARGING')
        apply('waffle2', 'RETURNING')
        apply('waffle2', 'FORMATION')
        self.assertEqual(m['waffle1'].order_target(), (1, ''))
        self.assertEqual(m['waffle3'].order_target(), (2, 'waffle1'))
        self.assertEqual(m['waffle4'].order_target(), (3, 'waffle3'))
        self.assertEqual(m['waffle2'].order_target(), (4, 'waffle4'))

    def test_four_robots_two_leave_then_rejoin_3_then_2_results_1_4_3_2(self):
        names = ['waffle1', 'waffle2', 'waffle3', 'waffle4']
        m = {name: Membership(name, names) for name in names}
        def gossip():
            for sender in names:
                rec = {k: dict(v) for k, v in m[sender].records.items()}
                for target in names:
                    if target != sender:
                        self.assertTrue(m[target].merge(sender, rec))
        def apply(name, cmd):
            ok, reason = m[name].request(cmd)
            self.assertTrue(ok, reason)
            gossip()
        gossip()
        # waffle2 이탈/cleared
        apply('waffle2', 'LEAVING')
        apply('waffle2', 'CLEARED')
        # waffle3 연달아 이탈/cleared (맨 뒤에서 나감)
        apply('waffle3', 'LEAVING')
        apply('waffle3', 'CLEARED')
        self.assertEqual(m['waffle1'].order_target(), (1, ''))
        self.assertEqual(m['waffle4'].order_target(), (2, 'waffle1'))
        # 3 복귀 후 2 복귀
        apply('waffle3', 'CHARGING')
        apply('waffle3', 'RETURNING')
        apply('waffle3', 'FORMATION')
        apply('waffle2', 'CHARGING')
        apply('waffle2', 'RETURNING')
        apply('waffle2', 'FORMATION')
        self.assertEqual(m['waffle1'].order_target(), (1, ''))
        self.assertEqual(m['waffle4'].order_target(), (2, 'waffle1'))
        self.assertEqual(m['waffle3'].order_target(), (3, 'waffle4'))
        self.assertEqual(m['waffle2'].order_target(), (4, 'waffle3'))

    def test_battery_percent(self):
        self.assertEqual(battery_percent(10.5, 10.5, 12.3), 0.0)
        self.assertAlmostEqual(battery_percent(12.3, 10.5, 12.3), 100.0)
        self.assertAlmostEqual(battery_percent(11.4, 10.5, 12.3), 50.0)
        self.assertEqual(battery_percent(12.6, 10.5, 12.3), 100.0)
        self.assertEqual(battery_percent(9.0, 10.5, 12.3), 0.0)
        self.assertIsNone(battery_percent(0.0, 10.5, 12.3))
        self.assertIsNone(battery_percent(7.0, 10.5, 12.3))
        self.assertIsNone(battery_percent(float('nan'), 10.5, 12.3))
        self.assertIsNone(battery_percent(float('inf'), 10.5, 12.3))
        self.assertIsNone(battery_percent(None, 10.5, 12.3))
        self.assertIsNone(battery_percent(11.4, 12.3, 10.5))
        self.assertAlmostEqual(Membership.battery_percent(11.4, 10.5, 12.3), 50.0)


if __name__ == '__main__':
    unittest.main()
