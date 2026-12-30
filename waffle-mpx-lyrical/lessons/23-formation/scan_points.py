"""라이다 점을 지도 좌표로 바꾸고 벽·로봇·장애물로 나눈다. ROS에 의존하지 않는다."""

import json
import math

MAX_RANGE_M = 6.0
SELF_RANGE_M = 0.12      # 이보다 가까우면 로봇 자기 몸 (19강 scan_filter.py와 같은 값)
MAX_POINTS = 180
WALL_MARGIN_M = 0.15     # 지도 벽에서 이 안쪽이면 벽
ROBOT_RADIUS_M = 0.35    # 다른 로봇 중심에서 이 안쪽이면 그 로봇
LINK_M = 0.15            # 이 안쪽으로 이어진 점은 같은 물체
MIN_POINTS = 3           # 이보다 적은 묶음은 잡음
CELL_M = 0.025


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def project(ranges, angle_min, angle_increment, range_min, range_max, x, y, yaw):
    """LaserScan 거리 목록을 지도 좌표 점(최대 MAX_POINTS개)으로 바꾼다. (x, y, yaw)는 라이다 자세."""
    low, high = max(range_min, SELF_RANGE_M), min(range_max, MAX_RANGE_M)
    points = []
    for i, r in enumerate(ranges):
        if low <= r <= high:  # nan과 inf는 여기서 걸러진다
            a = yaw + angle_min + i * angle_increment
            points.append([round(x + r * math.cos(a), 3), round(y + r * math.sin(a), 3)])
    step = len(points) / MAX_POINTS
    return points if step <= 1 else [points[int(i * step)] for i in range(MAX_POINTS)]


def scan_json(robot, simulated, points):
    return json.dumps({'robot': robot, 'simulated': simulated, 'points': points})


def parse_scan(name, raw):
    """/formation/scan 메시지를 검사한다. 틀리면 None."""
    try:
        data = json.loads(raw)
    except (TypeError, ValueError):
        return None
    if (not isinstance(data, dict) or data.get('robot') != name
            or not isinstance(data.get('simulated'), bool)):
        return None
    points = data.get('points')
    if not isinstance(points, list) or len(points) > MAX_POINTS:
        return None
    if not all(isinstance(p, list) and len(p) == 2 and _num(p[0]) and _num(p[1]) for p in points):
        return None
    return data


class ObstacleFinder:
    """지도 벽 주변을 격자에 미리 칠해 두고 점을 나눈다."""

    def __init__(self, walls, bounds):
        self.bounds = bounds
        x0, y0, x1, y1 = bounds
        self.cols = int((x1 - x0) / CELL_M) + 1
        self.rows = int((y1 - y0) / CELL_M) + 1
        self.near_wall = bytearray(self.cols * self.rows)
        for wx, wy, ww, wh in walls:
            c0, r0 = self._cell(wx - WALL_MARGIN_M, wy - WALL_MARGIN_M)
            c1, r1 = self._cell(wx + ww + WALL_MARGIN_M, wy + wh + WALL_MARGIN_M)
            for r in range(max(0, r0), min(self.rows - 1, r1) + 1):
                for c in range(max(0, c0), min(self.cols - 1, c1) + 1):
                    px, py = x0 + (c + .5) * CELL_M, y0 + (r + .5) * CELL_M
                    gap = math.hypot(max(wx - px, 0, px - wx - ww), max(wy - py, 0, py - wy - wh))
                    if gap <= WALL_MARGIN_M:
                        self.near_wall[r * self.cols + c] = 1

    def _cell(self, x, y):
        return (math.floor((x - self.bounds[0]) / CELL_M),
                math.floor((y - self.bounds[1]) / CELL_M))

    def classify(self, points, others):
        """others는 다른 로봇의 (x, y). 경기장 밖의 점은 버린다."""
        out = {'wall': [], 'robot': [], 'obstacle': []}
        x0, y0, x1, y1 = self.bounds
        for x, y in points:
            if not (x0 <= x <= x1 and y0 <= y <= y1):
                continue
            c, r = self._cell(x, y)
            if self.near_wall[r * self.cols + c]:
                kind = 'wall'
            elif any(math.hypot(x - ox, y - oy) <= ROBOT_RADIUS_M for ox, oy in others):
                kind = 'robot'
            else:
                kind = 'obstacle'
            out[kind].append([x, y])
        return out


def mismatch(classified):
    """벽이 아닌 점이 너무 많으면 True: 위치 추정이 틀어져 벽이 장애물로 보일 수 있다."""
    wall, obstacle = len(classified['wall']), len(classified['obstacle'])
    return wall + obstacle >= 20 and obstacle > 0.4 * (wall + obstacle)


def clusters(points_by_robot, positions):
    """장애물 점을 물체별로 묶는다. 로봇 중심에서 가까운 순서."""
    todo = [(x, y, name) for name, pts in points_by_robot.items() for x, y in pts]
    found = []
    while todo:
        group, frontier = [], [todo.pop()]
        while frontier:
            p = frontier.pop()
            group.append(p)
            near = [q for q in todo if math.hypot(q[0] - p[0], q[1] - p[1]) <= LINK_M]
            if near:
                todo = [q for q in todo if math.hypot(q[0] - p[0], q[1] - p[1]) > LINK_M]
                frontier += near
        if len(group) < MIN_POINTS:
            continue
        xs, ys = [p[0] for p in group], [p[1] for p in group]
        cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        distance, nearest = min(
            ((min(math.hypot(x - rx, y - ry) for x, y, _ in group), name)
             for name, (rx, ry) in positions.items()), default=(None, None))
        found.append({
            'x': round(cx, 3), 'y': round(cy, 3),
            'r': round(max(0.05, max(math.hypot(x - cx, y - cy) for x, y, _ in group)), 3),
            'seen_by': sorted({p[2] for p in group}),
            'nearest': nearest,
            'distance_m': None if distance is None else round(distance, 2),
        })
    return sorted(found, key=lambda o: (o['distance_m'] is None, o['distance_m']))
