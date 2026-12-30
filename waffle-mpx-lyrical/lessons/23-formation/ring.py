"""편대가 도는 순환 길(레일)의 위치와 거리 계산, RMF에 줄 경로 그래프. ROS에 의존하지 않는다."""

from bisect import bisect_right
import math
from pathlib import Path

import numpy as np
import yaml

ROOMS = 4
RAIL = Path(__file__).resolve().parent / 'config/rail.yaml'
STEPS = 12  # 제어점 사이를 잇는 짧은 선분 수
LANE_M = 0.55  # RMF 경로 그래프에서 레일 위 지점 사이의 최대 거리


def smooth(points):
    """점들을 차례로 지나는 닫힌 곡선(Catmull-Rom)을 짧은 선분으로 나눈다."""
    curve = []
    for i in range(len(points)):
        p0, p1, p2, p3 = (points[(i + k) % len(points)] for k in (-1, 0, 1, 2))
        for step in range(STEPS):
            t = step / STEPS
            curve.append(tuple(
                0.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t ** 2
                       + (3 * b - a - 3 * c + d) * t ** 3)
                for a, b, c, d in zip(p0, p1, p2, p3)))
    return curve


class Ring:
    """한 방향으로 도는 닫힌 길. s는 길의 시작점에서 주행 방향으로 잰 거리(m)다.

    방은 0~3 번호로 다룬다(room1 = 0). room_s는 각 방 앞을 지나는 지점의 s다.
    """

    def __init__(self, graph_path, direction, rail_path=RAIL):
        if direction not in ('cw', 'ccw'):
            raise ValueError(f'direction은 cw 또는 ccw여야 합니다: {direction!r}')
        level = yaml.safe_load(Path(graph_path).read_text(encoding='utf-8'))['levels']['L1']
        places = {v[2]['name']: (float(v[0]), float(v[1])) for v in level['vertices'] if v[2].get('name')}
        missing = [f'{kind}{i}' for kind in ('home', 'room') for i in range(1, ROOMS + 1)
                   if f'{kind}{i}' not in places]
        if missing:
            raise ValueError(f'경로 그래프에 {", ".join(missing)}이 없습니다: {graph_path}')
        self.homes = [places[f'home{i + 1}'] for i in range(ROOMS)]

        points = yaml.safe_load(Path(rail_path).read_text(encoding='utf-8'))['points']
        self.points = smooth(points if direction == 'ccw' else points[::-1])
        self.starts = [0.0]
        for a, b in zip(self.points, self.points[1:] + self.points[:1]):
            self.starts.append(self.starts[-1] + math.dist(a, b))
        self.length = self.starts.pop()
        self._a = np.array(self.points)                      # 각 선분의 시작점
        self._ab = np.roll(self._a, -1, axis=0) - self._a    # 각 선분의 방향과 길이
        self._long = np.hypot(*self._ab.T)
        # 방 앞을 지나는 지점. 충전 위치에서 나온 로봇은 여기서 레일에 오른다.
        self.room_s = [self.project(places[f'room{i + 1}'])[0] for i in range(ROOMS)]
        self.rooms = [self.at(s) for s in self.room_s]
        self.level = level

    def ahead(self, s, other):
        """s에서 주행 방향으로 other까지의 거리(m)."""
        return (other - s) % self.length

    def offset(self, s, other):
        """s에서 본 other의 위치(m). 앞이면 양수, 뒤면 음수다."""
        distance = self.ahead(s, other)
        return distance if distance <= self.length / 2 else distance - self.length

    def at(self, s):
        """s 지점의 좌표."""
        s %= self.length
        i = bisect_right(self.starts, s) - 1
        a, b = self.points[i], self.points[(i + 1) % len(self.points)]
        t = (s - self.starts[i]) / math.dist(a, b)
        return a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])

    def project(self, xy):
        """가장 가까운 길 위 지점의 s와 그 지점까지의 거리(m)."""
        to = np.asarray(xy, dtype=float) - self._a
        part = np.clip((to * self._ab).sum(axis=1) / self._long ** 2, 0.0, 1.0)
        away = np.hypot(*(to - part[:, None] * self._ab).T)
        i = int(away.argmin())
        return float(self.starts[i] + part[i] * self._long[i]) % self.length, float(away[i])

    def next_rooms(self, s, skip_m):
        """s에서 skip_m보다 앞에 있는 방부터 주행 방향 순서로 늘어놓은 방 번호 네 개."""
        return sorted(range(ROOMS), key=lambda room: self.ahead(s + skip_m, self.room_s[room]))

    def rmf_graph(self):
        """RMF용 경로 그래프. 원래 그래프에서 방 사이의 길을 레일로 바꾼다.

        레일은 한 방향으로만 달리므로 마주 오는 로봇이 없고, 통로 잠금(mutex)도 필요 없다.
        """
        vertices, lanes, number = [], [], {}

        def add(x, y, options):
            vertices.append([round(x, 3), round(y, 3), options])
            return len(vertices) - 1

        for x, y, options in self.level['vertices']:
            name = options.get('name', '')
            if name.startswith(('home', 'goal')):  # home1~4가 맨 앞이어야 한다 (fleet.py)
                number[name] = add(x, y, options)
        rooms = self.next_rooms(self.room_s[0], skip_m=-0.01)
        ring = []
        for room, following in zip(rooms, rooms[1:] + rooms[:1]):
            start = self.room_s[room]
            distance = self.ahead(start, self.room_s[following])
            count = math.ceil(distance / LANE_M)
            for i in range(count):
                options = {} if i else {'name': f'room{room + 1}', 'is_holding_point': True}
                ring.append(add(*self.at(start + distance * i / count), options))
            number[f'room{room + 1}'] = ring[-count]
        lanes += [[a, b, {}] for a, b in zip(ring, ring[1:] + ring[:1])]
        for i in range(1, ROOMS + 1):
            for place in (f'home{i}', f'goal{i}'):
                if place in number:
                    a, b = number[place], number[f'room{i}']
                    lanes += [[a, b, {}], [b, a, {}]]
        return {'levels': {'L1': {'vertices': vertices, 'lanes': lanes}}, 'lifts': {}, 'doors': {}}
