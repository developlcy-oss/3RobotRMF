"""맵/그래프에서 벽과 경로를 읽는다. ROS에 의존하지 않는다."""

from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
DEFAULT_GRAPH = HERE / '..' / '19-open-rmf' / 'lab_arena.yaml'
DEFAULT_MAP = HERE / '..' / '19-open-rmf' / 'maps' / 'arena_1216_final.yaml'

RING_NAMES = ['room1', 'north', 'room2', 'east', 'room3', 'south', 'room4', 'west']
HOME_NAMES = ['home1', 'home2', 'home3', 'home4']
GOAL_NAMES = ['goal1', 'goal2', 'goal3', 'goal4']


def _err(msg):
    raise ValueError(msg)


def _load_yaml(path, label):
    path = Path(path)
    try:
        text = path.read_text(encoding='utf-8')
    except OSError as exc:
        _err(f'{label} 파일을 읽을 수 없습니다: {path} ({exc})')
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as exc:
        _err(f'{label} YAML 형식이 올바르지 않습니다: {path} ({exc})')
    if not isinstance(data, dict):
        _err(f'{label} 형식이 올바르지 않습니다: 최상위는 매핑이어야 합니다 ({path})')
    return data


def _read_pgm(path):
    path = Path(path)
    try:
        raw = path.read_bytes()
    except OSError as exc:
        _err(f'PGM 파일을 읽을 수 없습니다: {path} ({exc})')
    if not raw.startswith(b'P5'):
        _err(f'PGM 형식이 올바르지 않습니다(P5 아님): {path}')

    # 헤더 파싱 (주석 허용)
    i = 2
    tokens = []
    length = len(raw)
    def skip_ws_and_comments(idx):
        while idx < length:
            c = raw[idx:idx + 1]
            if c in b' \t\r\n':
                idx += 1
                continue
            if c == b'#':
                while idx < length and raw[idx:idx + 1] != b'\n':
                    idx += 1
                continue
            break
        return idx

    while len(tokens) < 3:
        i = skip_ws_and_comments(i)
        if i >= length:
            _err(f'PGM 헤더가 올바르지 않습니다: {path}')
        j = i
        while j < length and raw[j:j + 1] not in b' \t\r\n#':
            j += 1
        try:
            tokens.append(int(raw[i:j]))
        except ValueError:
            _err(f'PGM 헤더 숫자가 올바르지 않습니다: {path}')
        i = j

    width, height, maxval = tokens
    if width <= 0 or height <= 0 or maxval <= 0:
        _err(f'PGM 헤더 값이 올바르지 않습니다: {path}')
    # maxval 뒤의 공백 1개 건너뜀
    if i < length and raw[i:i + 1] in b' \t\r\n':
        i += 1
    pixel_bytes = 1 if maxval < 256 else 2
    expected = width * height * pixel_bytes
    data = raw[i:]
    if len(data) < expected:
        _err(f'PGM 픽셀 데이터가 부족합니다: {path}')
    if pixel_bytes == 1:
        values = list(data[:expected])
    else:
        values = []
        for k in range(0, expected, 2):
            values.append((data[k] << 8) | data[k + 1])
    return width, height, maxval, values


def _point_from_vertex(vertex, name, graph_path):
    if not isinstance(vertex, (list, tuple)) or len(vertex) < 3:
        _err(f'그래프 꼭짓점 형식이 올바르지 않습니다: {name} ({graph_path})')
    x, y = vertex[0], vertex[1]
    if isinstance(x, bool) or isinstance(y, bool) or not isinstance(x, (int, float)) or not isinstance(y, (int, float)):
        _err(f'그래프 좌표가 숫자가 아닙니다: {name} ({graph_path})')
    return [float(x), float(y)]


def _load_graph(graph_path):
    data = _load_yaml(graph_path, '그래프')
    levels = data.get('levels')
    if not isinstance(levels, dict) or not levels:
        _err(f'그래프에 levels가 없습니다: {graph_path}')
    # L1 우선, 없으면 첫 레벨
    level = levels.get('L1')
    if level is None:
        level = next(iter(levels.values()))
    if not isinstance(level, dict):
        _err(f'그래프 레벨 형식이 올바르지 않습니다: {graph_path}')
    vertices = level.get('vertices')
    if not isinstance(vertices, list):
        _err(f'그래프에 vertices가 없습니다: {graph_path}')

    found = {}
    for v in vertices:
        if not isinstance(v, (list, tuple)) or len(v) < 3:
            continue
        meta = v[2]
        if not isinstance(meta, dict):
            continue
        name = meta.get('name')
        if isinstance(name, str) and name:
            found[name] = _point_from_vertex(v, name, graph_path)

    ring = []
    for name in RING_NAMES:
        if name not in found:
            _err(f'그래프에 필수 꼭짓점이 없습니다: {name} ({graph_path})')
        ring.append(found[name])
    homes = {}
    for name in HOME_NAMES:
        if name not in found:
            _err(f'그래프에 필수 꼭짓점이 없습니다: {name} ({graph_path})')
        homes[name] = found[name]
    goals = {}
    for name in GOAL_NAMES:
        if name not in found:
            _err(f'그래프에 필수 꼭짓점이 없습니다: {name} ({graph_path})')
        goals[name] = found[name]
    return ring, homes, goals


def _build_walls(map_yaml_path):
    info = _load_yaml(map_yaml_path, '맵')
    for key in ('image', 'resolution', 'origin', 'occupied_thresh'):
        if key not in info:
            _err(f'맵 설정에 필수 항목이 없습니다: {key} ({map_yaml_path})')

    image = info['image']
    if not isinstance(image, str) or not image:
        _err(f'맵 image 값이 올바르지 않습니다: {map_yaml_path}')
    resolution = info['resolution']
    if isinstance(resolution, bool) or not isinstance(resolution, (int, float)) or resolution <= 0:
        _err(f'맵 resolution 값이 올바르지 않습니다: {map_yaml_path}')
    origin = info['origin']
    if (not isinstance(origin, (list, tuple)) or len(origin) < 2 or
            any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in origin[:2])):
        _err(f'맵 origin 값이 올바르지 않습니다: {map_yaml_path}')
    occ_thresh = info['occupied_thresh']
    if isinstance(occ_thresh, bool) or not isinstance(occ_thresh, (int, float)):
        _err(f'맵 occupied_thresh 값이 올바르지 않습니다: {map_yaml_path}')
    negate = int(info.get('negate', 0))

    pgm_path = Path(map_yaml_path).resolve().parent / image
    width, height, maxval, values = _read_pgm(pgm_path)

    ox, oy = float(origin[0]), float(origin[1])
    res = float(resolution)

    # 점유 셀 수집. 그림 첫 행이 y 최대.
    occupied = [[False] * width for _ in range(height)]
    any_occ = False
    for r in range(height):  # r=0 is top (y max)
        row_off = r * width
        for c in range(width):
            v = values[row_off + c]
            if negate:
                v = maxval - v
            occ = (maxval - v) / maxval > float(occ_thresh)
            occupied[r][c] = occ
            if occ:
                any_occ = True

    if not any_occ:
        return [], [ox, oy, ox, oy]

    # 가로 합치기: 각 행에서 연속 점유 셀을 스트립으로
    strips_by_row = {}
    for r in range(height):
        strips = []
        c = 0
        while c < width:
            if not occupied[r][c]:
                c += 1
                continue
            start = c
            while c < width and occupied[r][c]:
                c += 1
            x = ox + start * res
            y = oy + (height - 1 - r) * res
            w = (c - start) * res
            strips.append([x, y, w, res])
            strips_by_row.setdefault(r, []).append([x, y, w, res])
        strips_by_row[r] = strips

    # 위아래(지도 기준) 같은 폭이면 합치기.
    # r(위쪽, y 큼) 스트립과 r+1(아래쪽, y 한 칸 작음) 스트립이 같은 x,w면 합친다.
    # 아래쪽 스트립의 y는 위쪽보다 res 작고, 합치면 아래쪽 y를 유지하고 h를 늘린다.
    merged = []
    # active: 현재 아래로 확장 중인 스트립들, key=(x,w) -> strip
    active = {}
    # 행을 위(y 큰 쪽, r=0)에서 아래로 내려가며 합친다.
    for r in range(height):
        row_strips = strips_by_row.get(r, [])
        new_active = {}
        used = set()
        for strip in row_strips:
            x, y, w, h = strip
            key = (x, w)
            # 이 스트립이 바로 위(active)에 같은 x,w가 있고, 위 스트립의 y == y + res 인 경우 합침
            # active에 있는 것은 r-1 행의 스트립(더 위, y가 res 큼)
            if key in active:
                prev = active[key]
                # prev는 위쪽 스트립: prev.y == y + res 이어야 인접
                if abs(prev[1] - (y + res)) < res * 0.001:
                    prev[1] = y  # 아래쪽 y로 내림
                    prev[3] = prev[3] + h
                    new_active[key] = prev
                    used.add(id(prev))
                    continue
            # 새 스트립 시작
            new_strip = [x, y, w, h]
            new_active[key] = new_strip
            merged.append(new_strip)
            used.add(id(new_strip))
        # active 중 이번 행에서 이어지지 않은 것은 그대로 종료(이미 merged에 있음)
        active = new_active

    # bounds: 점유 셀 전체 범위
    min_x = min(x for x, y, w, h in merged)
    min_y = min(y for x, y, w, h in merged)
    max_x = max(x + w for x, y, w, h in merged)
    max_y = max(y + h for x, y, w, h in merged)
    bounds = [min_x, min_y, max_x, max_y]

    # 직사각형 좌표를 보기 좋게 반올림(부동소수 오차 방지)
    def r6(v):
        return round(v + 0.0, 6)
    walls = [[r6(x), r6(y), r6(w), r6(h)] for x, y, w, h in merged]
    bounds = [r6(v) for v in bounds]
    return walls, bounds


def load_arena(graph=DEFAULT_GRAPH, map_yaml=DEFAULT_MAP):
    """그래프와 지도를 읽어 ring/homes/goals/벽을 돌려준다."""
    ring, homes, goals = _load_graph(graph)
    walls, bounds = _build_walls(map_yaml)
    return {
        'walls': walls,
        'bounds': bounds,
        'ring': ring,
        'homes': homes,
        'goals': goals,
    }
