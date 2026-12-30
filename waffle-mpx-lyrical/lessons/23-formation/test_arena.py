import math
import unittest
from pathlib import Path

from arena import load_arena


class ArenaTest(unittest.TestCase):
    def test_load_arena(self):
        arena = load_arena()
        ring = arena['ring']
        homes = arena['homes']
        goals = arena['goals']
        walls = arena['walls']
        bounds = arena['bounds']

        self.assertEqual(len(ring), 8)
        # ring length
        total = 0.0
        for i in range(len(ring)):
            a = ring[i]
            b = ring[(i + 1) % len(ring)]
            total += math.hypot(b[0] - a[0], b[1] - a[1])
        self.assertAlmostEqual(total, 9.56, delta=0.05)

        self.assertEqual(len(homes), 4)
        self.assertEqual(len(goals), 4)
        for name in ['home1', 'home2', 'home3', 'home4']:
            self.assertIn(name, homes)
            self.assertEqual(len(homes[name]), 2)
        for name in ['goal1', 'goal2', 'goal3', 'goal4']:
            self.assertIn(name, goals)
            self.assertEqual(len(goals[name]), 2)

        self.assertIsInstance(walls, list)
        self.assertGreater(len(walls), 0)
        for w in walls:
            self.assertEqual(len(w), 4)
            x, y, ww, hh = w
            self.assertGreater(ww, 0)
            self.assertGreater(hh, 0)

        self.assertEqual(len(bounds), 4)
        xmin, ymin, xmax, ymax = bounds
        self.assertLess(xmin, xmax)
        self.assertLess(ymin, ymax)

        # 모든 ring/home 점이 벽 직사각형 밖
        def inside_wall(px, py):
            for x, y, ww, hh in walls:
                if x <= px <= x + ww and y <= py <= y + hh:
                    return True
            return False

        for i, p in enumerate(ring):
            self.assertFalse(inside_wall(p[0], p[1]), f'ring[{i}]가 벽 안에 있음: {p}')
        for name, p in homes.items():
            self.assertFalse(inside_wall(p[0], p[1]), f'{name}이 벽 안에 있음: {p}')

    def test_missing_file(self):
        with self.assertRaises(ValueError):
            load_arena(graph='/no/such/graph.yaml')
        with self.assertRaises(ValueError):
            load_arena(map_yaml='/no/such/map.yaml')


if __name__ == '__main__':
    unittest.main()
