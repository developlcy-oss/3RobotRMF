"""모의 라이다: 지도 벽, 다른 로봇, 움직이는 모의 장애물까지의 거리를 만든다. 실물에서는 쓰지 않는다."""

import math

import numpy as np

from scan_points import project

LIDAR_X = -0.024         # base_link에서 라이다까지 (URDF scan_joint)
BEAMS = 180
STEP = 0.0125
MAX_R = 6.0
ROBOT_R = 0.14
OBSTACLE_R = 0.12
# 1번 방 안의 빈 곳을 왕복한다.
PATH = ((1.2, 2.4), (1.6, 2.4))


def mock_obstacle(t):
    """24초 중 18초 동안 왕복하고 6초 동안 사라진다. [(x, y, 반지름)]"""
    if t % 24.0 >= 18.0:
        return []
    s = (1 - math.cos(2 * math.pi * t / 12.0)) / 2
    (x0, y0), (x1, y1) = PATH
    return [(x0 + s * (x1 - x0), y0 + s * (y1 - y0), OBSTACLE_R)]


class MockLidar:
    def __init__(self, walls, bounds, seed=0):
        x0, y0, x1, y1 = bounds
        self.origin = np.array([x0, y0])
        self.shape = (round((y1 - y0) / STEP) + 1, round((x1 - x0) / STEP) + 1)
        self.grid = np.zeros(self.shape, bool)
        for x, y, w, h in walls:
            c0, r0 = round((x - x0) / STEP), round((y - y0) / STEP)
            self.grid[r0:r0 + round(h / STEP), c0:c0 + round(w / STEP)] = True
        self.angles = np.arange(BEAMS) * 2 * math.pi / BEAMS
        self.steps = np.arange(1, int(MAX_R / STEP)) * STEP
        self.rng = np.random.default_rng(seed)

    def points(self, x, y, yaw, others, obstacles):
        """로봇 자세에서 본 지도 좌표 점. 실물과 같은 project()를 거친다."""
        lx, ly = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
        d = np.stack([np.cos(self.angles + yaw), np.sin(self.angles + yaw)], 1)
        cells = np.floor((np.array([lx, ly]) + d[:, None] * self.steps[None, :, None]
                          - self.origin) / STEP).astype(int)
        c, r = cells[..., 0], cells[..., 1]
        inside = (c >= 0) & (r >= 0) & (c < self.shape[1]) & (r < self.shape[0])
        hit = np.zeros_like(inside)
        hit[inside] = self.grid[r[inside], c[inside]]
        ranges = np.where(hit.any(1), self.steps[hit.argmax(1)], np.inf)
        for ox, oy, radius in [(a, b, ROBOT_R) for a, b in others] + list(obstacles):
            v = np.array([ox - lx, oy - ly])
            along = d @ v
            under = radius ** 2 - (v @ v - along ** 2)
            dist = along - np.sqrt(np.maximum(under, 0))
            ranges = np.where((under > 0) & (dist > 0), np.minimum(ranges, dist), ranges)
        ranges = ranges + self.rng.normal(0, 0.005, BEAMS)
        return project(ranges.tolist(), 0.0, 2 * math.pi / BEAMS, 0.05, MAX_R, lx, ly, yaw)
