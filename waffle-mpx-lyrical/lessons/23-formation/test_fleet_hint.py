"""fleet.py에 추가한 속도 비율과 배터리 교체 중 신호 끊김 허용 시험. 주행 없이 가짜 drive를 쓴다."""

from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / '19-open-rmf'))
try:
    import fleet
except ImportError as exc:
    raise unittest.SkipTest(f'Open-RMF 환경이 필요합니다: {exc}')


class Drive:
    def __init__(self):
        self.pose = (0.2, 3.0, 0.0)
        self.stale = self.busy = False
        self.fail = False      # True면 read()가 신호 끊김처럼 실패한다
        self.next_pose = None  # 다음 read()에서 읽힐 위치
        self.limits = []       # 받은 속도 비율 기록

    def read(self):
        if self.fail:
            raise RuntimeError('TF age 9.99s')
        if self.next_pose:
            self.pose = self.next_pose

    def limit(self, percent):
        self.limits.append(percent)


class FleetHintTest(unittest.TestCase):
    def setUp(self):
        self.robot = fleet.Robot('waffle1', Drive())
        self.hint = fleet.FormationHint(SimpleNamespace(create_subscription=lambda *_: None), ['waffle1'])

    def send(self, **data):
        with redirect_stdout(StringIO()):
            self.hint.update(SimpleNamespace(data=json.dumps(
                {'speed': {}, 'parked': [], 'soc': {}, **data})))

    def observe(self, *parked):
        with redirect_stdout(StringIO()):
            self.robot.observe(set(parked))

    def test_running_robot_still_stops_the_fleet(self):
        self.robot.drive.fail = True
        with self.assertRaises(RuntimeError):
            self.observe()

    def test_parked_robot_with_a_goal_still_stops_the_fleet(self):
        self.robot.drive.fail = self.robot.drive.busy = True
        with self.assertRaises(RuntimeError):
            self.observe('waffle1')

    def test_parked_robot_may_lose_power_and_return(self):
        drive = self.robot.drive
        drive.fail = True
        self.observe('waffle1')
        self.assertTrue(self.robot.offline and drive.stale)
        # 다시 켠 직후 엉뚱한 위치는 RMF에 넘기지 않는다.
        drive.fail, drive.next_pose = False, (2.0, 1.0, 0.0)
        self.observe('waffle1')
        self.assertTrue(self.robot.offline)
        self.assertEqual(drive.pose, (0.2, 3.0, 0.0))
        drive.next_pose = (0.25, 3.05, 0.1)
        self.observe('waffle1')
        self.assertFalse(self.robot.offline or drive.stale)

    def test_speed_and_battery_are_applied_then_released(self):
        self.hint.apply([self.robot])
        self.assertEqual(self.robot.drive.limits, [])  # 편대 노드가 없으면 기존 동작 그대로
        self.send(speed={'waffle1': 60, 'waffle9': 60}, soc={'waffle1': 0.4})
        self.hint.apply([self.robot])
        self.assertEqual((self.robot.drive.limits, self.robot.soc), ([60.0], 0.4))
        self.hint.received -= 6
        self.hint.apply([self.robot])
        self.hint.apply([self.robot])
        self.assertEqual(self.robot.drive.limits, [60.0, 0])

    def test_bad_hint_is_ignored(self):
        for bad in ({'speed': {'waffle1': 5}}, {'soc': {'waffle1': 2}}, {'speed': None}):
            self.send(**bad)
            self.assertIsNone(self.hint.received)


if __name__ == '__main__':
    unittest.main()
