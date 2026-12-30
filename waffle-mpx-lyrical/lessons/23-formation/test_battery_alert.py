"""battery_alerts 단위 시험."""

import unittest
from pathlib import Path

from battery_alert import battery_alerts
from formation_config import load as load_config

CONFIG = load_config(Path(__file__).resolve().parent / 'config' / 'formation.yaml')


def robot(hub, state='FORMATION', pct=80.0, fresh=True):
    return {
        'name': f'waffle{hub[0]}',
        'hub': hub,
        'state': state,
        'battery_pct': pct,
        'fresh': fresh,
    }


class BatteryAlertsTest(unittest.TestCase):
    def test_leave_boundary(self):
        self.assertEqual(battery_alerts({'waffle1': robot('1호기', pct=40.0)}, CONFIG), [{
            'level': 'low', 'name': '1호기',
            'text': '1호기 40.0%: 이탈 기준 40% 이하인데 아직 편대에 있습니다',
        }])
        self.assertEqual(battery_alerts({'waffle1': robot('1호기', pct=40.1)}, CONFIG), [])

    def test_cutoff_boundary(self):
        cutoff = (CONFIG['motor_cutoff_v'] - CONFIG['battery_empty_v']) / (
            CONFIG['battery_full_v'] - CONFIG['battery_empty_v']) * 100
        self.assertAlmostEqual(cutoff, 27.7778, places=3)
        below = battery_alerts({'waffle1': robot('1호기', state='LEAVING', pct=27.7)}, CONFIG)
        above = battery_alerts({'waffle1': robot('1호기', state='LEAVING', pct=cutoff + 0.1)}, CONFIG)
        self.assertEqual(below, [{
            'level': 'critical', 'name': '1호기',
            'text': '1호기 27.7%: 모터 전원이 꺼질 수 있습니다',
        }])
        self.assertEqual(above, [])

    def test_charging_and_none_state_excluded(self):
        for state in ('CHARGING', None):
            for pct in (20.0, None):
                self.assertEqual(battery_alerts({
                    'waffle1': robot('1호기', state=state, pct=pct),
                }, CONFIG), [])

    def test_leaving_states(self):
        self.assertEqual(battery_alerts({'waffle1': robot('1호기', 'LEAVING', 30.0)}, CONFIG), [])
        alerts = battery_alerts({'waffle1': robot('1호기', 'LEAVING', 20.0)}, CONFIG)
        self.assertEqual([a['level'] for a in alerts], ['critical'])
        self.assertEqual(alerts[0]['text'], '1호기 20.0%: 모터 전원이 꺼질 수 있습니다')

    def test_none_battery_is_unknown(self):
        self.assertEqual(battery_alerts({'waffle2': robot('2호기', 'LEAVING', None)}, CONFIG), [{
            'level': 'unknown', 'name': '2호기', 'text': '2호기 배터리 측정값 없음',
        }])

    def test_stale_robot_excluded(self):
        self.assertEqual(battery_alerts({
            'waffle1': robot('1호기', 'FORMATION', 20.0, fresh=False),
            'waffle2': robot('2호기', 'FORMATION', None, fresh=False),
        }, CONFIG), [])

    def test_sort_order(self):
        robots = {
            'waffle1': robot('1호기', 'FORMATION', None),
            'waffle2': robot('2호기', 'FORMATION', 35.0),
            'waffle3': robot('3호기', 'LEAVING', 20.0),
            'waffle4': robot('4호기', 'CHARGING', 10.0),
        }
        alerts = battery_alerts(robots, CONFIG)
        self.assertEqual([a['level'] for a in alerts], ['critical', 'low', 'unknown'])
        self.assertEqual([a['name'] for a in alerts], ['3호기', '2호기', '1호기'])


if __name__ == '__main__':
    unittest.main()
