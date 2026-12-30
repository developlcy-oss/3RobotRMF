"""레일(ring.py)과 간격 제어(train_control.py) 시험."""

import math
from pathlib import Path
import sys
import unittest

HERE = Path(__file__).resolve().parent
LESSON19 = HERE.parent / '19-open-rmf'
sys.path.insert(0, str(LESSON19))

from arena_map import wall_boxes  # noqa: E402  (19강)
from ring import Ring  # noqa: E402
from train_control import Car, leader_speed, plan, wall_shift, MAX_SHIFT_M  # noqa: E402

GRAPH = LESSON19 / 'lab_arena.yaml'
CFG = dict(target_gap_m=0.8, min_safe_distance_m=0.5, cruise_mps=0.2, max_mps=0.26, gap_gain=0.8, ease_ratio=0.3)
BODY = (-0.205, 0.125, 0.16)  # nav2.yaml의 차체: 뒤, 앞, 옆 (m)


def on_rail(ring, s, speed=0.0):
    (x, y), (x2, y2) = ring.at(s), ring.at(s + 0.05)
    return Car((x, y, math.atan2(y2 - y, x2 - x)), speed)


class RailTest(unittest.TestCase):
    def test_body_stays_clear_of_the_walls(self):
        boxes = list(wall_boxes())
        ring = Ring(GRAPH, 'ccw')
        for i in range(int(ring.length / 0.05)):
            x, y, yaw = on_rail(ring, i * 0.05).pose
            back, front, side = BODY
            edge = [(back + (front - back) * k / 6, sign * side) for k in range(7) for sign in (-1, 1)]
            for u, v in edge:
                px, py = x + u * math.cos(yaw) - v * math.sin(yaw), y + u * math.sin(yaw) + v * math.cos(yaw)
                room = min(math.hypot(max(a - px, 0, px - c), max(b - py, 0, py - d)) for a, b, c, d in boxes)
                self.assertGreater(room, 0.12, (round(x, 2), round(y, 2)))

    def test_turns_are_gentle(self):
        ring = Ring(GRAPH, 'ccw')
        for i in range(int(ring.length / 0.05)):
            a, b = on_rail(ring, i * 0.05).pose[2], on_rail(ring, i * 0.05 + 0.1).pose[2]
            self.assertLess(abs(math.remainder(b - a, math.tau)) / 0.1, 1 / 0.3)

    def test_positions_and_directions(self):
        for direction, rooms in (('ccw', [0, 3, 2, 1]), ('cw', [0, 1, 2, 3])):
            ring = Ring(GRAPH, direction)
            self.assertEqual(ring.next_rooms(ring.room_s[0], skip_m=-0.01), rooms)
            for s in (0.0, 1.7, ring.length - 0.01):
                found, off = ring.project(ring.at(s))
                self.assertAlmostEqual(abs(ring.offset(s, found)) + off, 0.0, places=6)
        self.assertAlmostEqual(ring.offset(0.2, ring.length - 0.1), -0.3)

    def test_rmf_graph_is_a_one_way_loop_through_every_room(self):
        ring = Ring(GRAPH, 'ccw')
        level = ring.rmf_graph()['levels']['L1']
        names = [v[2].get('name') for v in level['vertices']]
        self.assertEqual(names[:4], ['home1', 'home2', 'home3', 'home4'])  # fleet.py의 조건
        self.assertFalse([v for v in level['vertices'] if 'mutex' in v[2]])
        following = {a: b for a, b, _ in level['lanes'] if not (names[a] or '').startswith(('home', 'goal'))
                     and not (names[b] or '').startswith(('home', 'goal'))}
        at, seen = names.index('room1'), []
        for _ in following:
            seen.append(names[at])
            at = following[at]
        self.assertEqual(at, names.index('room1'))
        self.assertEqual([n for n in seen if n], ['room1', 'room4', 'room3', 'room2'])


class SpeedTest(unittest.TestCase):
    def setUp(self):
        self.ring = Ring(GRAPH, 'ccw')

    def speeds(self, gaps, limit=9.0, waiting=False, stay=(), others=None, start=0.2):
        s, cars = 5.0, {}
        for i, gap in enumerate((0.0, *gaps)):
            s -= gap
            cars[f'waffle{i + 1}'] = on_rail(self.ring, s, start)
        train = list(cars)
        cars.update(others or {})
        for _ in range(40):  # 가속 제한이 끝날 때까지. 위치는 그대로 둔다
            commands = plan(self.ring, CFG, train, cars, limit, waiting, stay)
        return [commands[name][0] for name in train]

    def test_followers_match_the_front_robot_at_the_target_gap(self):
        for speed in self.speeds((0.8, 0.8)):
            self.assertAlmostEqual(speed, 0.2, places=2)

    def test_far_is_faster_and_near_is_slower(self):
        self.assertGreater(self.speeds((0.9,))[1], 0.25)
        self.assertLess(self.speeds((0.7,))[1], 0.15)
        self.assertEqual(self.speeds((0.52,))[1], 0.0)

    def test_leader_eases_for_a_gap_or_a_joiner(self):
        self.assertAlmostEqual(leader_speed(CFG, [0.8, 0.85], False), 0.2)
        self.assertAlmostEqual(leader_speed(CFG, [0.8, 1.6], False), 0.1)
        self.assertAlmostEqual(leader_speed(CFG, [3.0], False), 0.06)
        self.assertAlmostEqual(leader_speed(CFG, [], True), 0.06)

    def test_leader_needs_permission_from_rmf(self):
        self.assertEqual(self.speeds((0.8,), limit=0.0)[0], 0.0)

    def test_staying_robot_stops_and_the_next_one_waits(self):
        front, middle, rear = self.speeds((0.8, 0.8), stay=['waffle2'])
        self.assertGreater(front, 0.15)
        self.assertEqual((middle, rear), (0.0, 0.0))

    def test_robot_crossing_the_rail_blocks_until_it_is_off(self):
        s = 5.0 + 0.6
        x, y, yaw = on_rail(self.ring, s).pose
        for off, stopped in ((0.3, True), (0.7, False)):
            other = Car((x + off * math.sin(yaw), y - off * math.cos(yaw), 0.0))
            self.assertEqual(self.speeds((0.8,), others={'waffle9': other})[0] == 0.0, stopped, off)

    def test_lidar_moves_the_line_away_from_the_near_wall(self):
        self.assertEqual(wall_shift([]), 0.0)
        self.assertAlmostEqual(wall_shift([(0.0, 0.40), (0.0, -0.40)]), 0.0)
        self.assertAlmostEqual(wall_shift([(0.0, -0.21)]), MAX_SHIFT_M)      # 오른쪽 벽까지 5 cm
        self.assertAlmostEqual(wall_shift([(0.1, 0.32), (0.1, -0.40)]), -0.04)
        self.assertEqual(wall_shift([(0.6, 0.2), (0.25, 0.02)]), 0.0)        # 더 앞쪽, 바로 앞 로봇은 보지 않는다

    def test_wrong_position_does_not_push_the_robot_into_the_wall(self):
        boxes = list(wall_boxes())
        error = -0.12  # AMCL이 실제보다 안쪽에 있다고 보는 경우 (오른쪽 벽으로 붙는다)
        for corrected, enough in ((False, False), (True, True)):
            x, y, yaw = on_rail(self.ring, 3.5).pose
            nearest, speed = 9.0, 0.2
            for _ in range(900):
                seen = [(a + k * (c - a) / 40, b + j * (d - b) / 40) for a, b, c, d in boxes
                        if math.hypot(max(a - x, 0, x - c), max(b - y, 0, y - d)) < 0.6
                        for k in range(41) for j in range(41) if k in (0, 40) or j in (0, 40)]
                points = [((u - x) * math.cos(yaw) + (v - y) * math.sin(yaw),
                           (v - y) * math.cos(yaw) - (u - x) * math.sin(yaw)) for u, v in seen]
                nearest = min([nearest] + [max(-0.205 - u, u - 0.125, abs(v) - 0.16) for u, v in points])
                belief = (x + error * math.sin(yaw), y - error * math.cos(yaw), yaw)
                car = Car(belief, speed, wall_shift(points) if corrected else 0.0)
                speed, turn = plan(self.ring, CFG, ['waffle1'], {'waffle1': car}, 9.0, False)['waffle1']
                yaw += turn * 0.05
                x, y = x + speed * 0.05 * math.cos(yaw), y + speed * 0.05 * math.sin(yaw)
            self.assertEqual(nearest > 0.05, enough, round(nearest, 3))

    def test_turns_in_place_when_facing_away(self):
        x, y, yaw = on_rail(self.ring, 5.0).pose
        speed, turn = plan(self.ring, CFG, ['waffle1'], {'waffle1': Car((x, y, yaw + 2.0))}, 9.0, False)['waffle1']
        self.assertEqual(speed, 0.0)
        self.assertLess(turn, 0.0)


if __name__ == '__main__':
    unittest.main()
