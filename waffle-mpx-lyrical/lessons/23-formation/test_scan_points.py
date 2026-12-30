import array
import json
import math
import unittest

from arena import load_arena
from mock_scan import MockLidar, OBSTACLE_R, PATH, mock_obstacle
from scan_points import (MAX_POINTS, ObstacleFinder, clusters, mismatch, parse_scan, project,
                         scan_json)


class ProjectTest(unittest.TestCase):
    def test_yaw_and_filtering(self):
        ranges = array.array('f', [1.0, 0.05, math.inf, math.nan, 9.0])
        self.assertEqual(project(ranges, 0.0, 0.1, 0.05, 12.0, 2.0, 1.0, math.pi / 2), [[2.0, 2.0]])

    def test_thinning(self):
        self.assertEqual(len(project([1.0] * 720, 0, 0.01, 0.1, 5, 0, 0, 0)), MAX_POINTS)


class ParseTest(unittest.TestCase):
    def test_round_trip(self):
        self.assertEqual(parse_scan('waffle1', scan_json('waffle1', True, [[1, 2.5]]))['points'],
                         [[1, 2.5]])

    def test_rejects_bad_messages(self):
        good = {'robot': 'waffle1', 'simulated': False, 'points': []}
        for change in ({'robot': 'waffle2'}, {'simulated': 1}, {'points': None},
                       {'points': [[1]]}, {'points': [[1, True]]}, {'points': [[1, math.nan]]},
                       {'points': [[0, 0]] * (MAX_POINTS + 1)}):
            with self.subTest(change=str(change)[:40]):
                self.assertIsNone(parse_scan('waffle1', json.dumps({**good, **change})))
        self.assertIsNone(parse_scan('waffle1', '{'))
        self.assertIsNone(parse_scan('waffle1', '[]'))


class ArenaTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arena = load_arena()
        cls.finder = ObstacleFinder(cls.arena['walls'], cls.arena['bounds'])
        cls.lidar = MockLidar(cls.arena['walls'], cls.arena['bounds'])
        cls.homes = {f'waffle{i}': tuple(cls.arena['homes'][f'home{i}']) for i in range(1, 5)}

    def look(self, positions, obstacles, yaw=0.0):
        seen = {}
        for name, (x, y) in positions.items():
            others = [p for n, p in positions.items() if n != name]
            seen[name] = self.finder.classify(self.lidar.points(x, y, yaw, others, obstacles), others)
        return seen, clusters({n: s['obstacle'] for n, s in seen.items()}, positions)

    def test_classify(self):
        x, y, w, h = self.arena['walls'][0]
        out = self.finder.classify([[x + w / 2, y + h / 2], [1.5, 2.4], [1.2, 2.4], [99, 99]],
                                   [(1.55, 2.4)])
        self.assertEqual([len(out[k]) for k in ('wall', 'robot', 'obstacle')], [1, 1, 1])

    def test_noise_is_dropped_and_distance(self):
        self.assertEqual(clusters({'waffle1': [[1, 1], [1.05, 1]]}, {'waffle1': (0, 1)}), [])
        found = clusters({'waffle1': [[1, 1], [1.05, 1], [1.1, 1]]}, {'waffle1': (0, 1)})
        self.assertEqual((found[0]['nearest'], found[0]['distance_m']), ('waffle1', 1.0))

    def test_empty_arena_has_no_obstacle(self):
        places = [self.homes, {f'waffle{i}': tuple(self.arena['goals'][f'goal{i}'])
                               for i in range(1, 5)}]
        for positions in places:
            for yaw in (0.0, 0.7, 2.5):
                seen, found = self.look(positions, [], yaw)
                self.assertEqual(found, [])
                self.assertFalse(any(mismatch(s) for s in seen.values()))
                self.assertTrue(all(len(s['wall']) > 50 for s in seen.values()))

    def test_obstacle_is_found_along_its_path(self):
        for t in (0, 3, 6, 9, 17.9):
            (ox, oy, _), = mock_obstacle(t)
            robots = {'waffle1': (0.75, 2.35), 'waffle2': self.homes['waffle2']}
            _, found = self.look(robots, mock_obstacle(t))
            self.assertEqual(len(found), 1, t)
            self.assertLess(math.hypot(found[0]['x'] - ox, found[0]['y'] - oy), 0.12)
            self.assertAlmostEqual(found[0]['distance_m'],
                                   math.hypot(ox - 0.75, oy - 2.35) - OBSTACLE_R, delta=0.05)
        self.assertEqual(mock_obstacle(20), [])
        self.assertTrue(all(self.finder.classify([list(p)], [])['obstacle'] for p in PATH))

    def test_other_robots_are_not_obstacles(self):
        line = {'waffle1': (1.5, 2.5), 'waffle2': (0.8, 2.4), 'waffle3': (0.85, 1.7)}
        seen, found = self.look(line, [])
        self.assertTrue(all(len(s['robot']) >= 5 for s in seen.values()))
        self.assertEqual(found, [])

    def test_wrong_pose_is_reported(self):
        x, y = 0.75, 2.35
        shifted = []
        for px, py in self.lidar.points(x, y, 0.0, [], []):
            a = math.radians(20)
            dx, dy = px - x, py - y
            shifted.append([x + 0.4 + dx * math.cos(a) - dy * math.sin(a),
                            y - 0.3 + dx * math.sin(a) + dy * math.cos(a)])
        self.assertTrue(mismatch(self.finder.classify(shifted, [])))


if __name__ == '__main__':
    unittest.main()
