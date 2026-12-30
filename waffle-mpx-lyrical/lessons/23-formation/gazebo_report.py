"""Gazebo 실행 기록 요약: 통로 통과, 벽까지 여유, 로봇 사이 거리, 충전 위치 정차 오차, AMCL 위치 오차.

  python3 gazebo_report.py logs/gazebo71

truth_*.csv(Gazebo의 실제 위치)와 *_task_states.csv(로봇이 보고한 위치) 중 가장 최근 실행을 비교한다.
"""

import csv
from datetime import datetime
from itertools import combinations
import math
from pathlib import Path
import statistics
import sys

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / '19-open-rmf'))
from arena_map import clearance, wall_boxes  # noqa: E402

FRONT, REAR, SIDE = 0.125, -0.205, 0.16  # nav2.yaml의 footprint
GATES = ('north', 'east', 'south', 'west')
GATE_RADIUS_M = 0.6  # 통로 지점에서 이 안에 있는 동안을 한 번의 통과로 본다
TIGHT_M = 0.03


def footprint(x, y, yaw):
    """차체 둘레를 약 4 cm 간격으로 나눈 점."""
    points = []
    for i in range(9):
        u = REAR + (FRONT - REAR) * i / 8
        v = -SIDE + 2 * SIDE * i / 8
        points += [(u, -SIDE), (u, SIDE), (REAR, v), (FRONT, v)]
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + u * c - v * s, y + u * s + v * c) for u, v in points]


def wall_gap(pose, walls):
    return min(clearance(*p, walls) for p in footprint(*pose))


def gate_passes(track, gates, walls):
    """[(통로 이름, 지나는 동안 차체와 벽의 최소 여유 m)]  통로 안에서 기록이 끝난 경우(끼임 포함)도 센다."""
    passes = []
    current, gap = None, math.inf
    for _, x, y, yaw in track[::2]:
        gate = next((n for n, xy in gates.items() if math.dist(xy, (x, y)) < GATE_RADIUS_M), None)
        if gate != current:
            if current:
                passes.append((current, gap))
            current, gap = gate, math.inf
        if gate:
            gap = min(gap, wall_gap((x, y, yaw), walls))
    if current:
        passes.append((current, gap))
    return passes


def count_lines(paths, text):
    return sum(line.count(text) for path in paths
               for line in path.read_text(encoding='utf-8', errors='replace').splitlines())


def nearest(track, t):
    return min(track, key=lambda row: abs(row[0] - t))


def read_tracks(folder):
    """{로봇 이름: [(시각, x, y, yaw), ...]}  Gazebo의 실제 위치"""
    tracks = {}
    for path in sorted(folder.glob('truth_*.csv')):
        with open(path, encoding='utf-8') as file:
            tracks[path.stem.removeprefix('truth_')] = [
                tuple(map(float, r)) for r in csv.reader(file) if len(r) == 4]
    return tracks


def by_tenth(track):
    """{0.1초로 반올림한 시각: (x, y)}  두 기록에서 같은 시각의 위치를 찾을 때 쓴다."""
    return {round(t, 1): (x, y) for t, x, y, _ in track}


def position_errors(reports, actual, shift):
    """보고한 위치와 그 shift초 뒤 실제 위치(by_tenth 결과) 사이의 거리(m) 목록"""
    pairs = [(actual.get(round(t + shift, 1)), (x, y)) for t, x, y, _ in reports]
    return [math.dist(a, b) for a, b in pairs if a]


def print_gates(tracks, gates, walls):
    passes = [p for track in tracks.values() for p in gate_passes(track, gates, walls)]
    if not passes:
        return
    gaps = [gap for _, gap in passes]
    print(f'통로 통과 {len(gaps)}회: 차체와 벽 여유 중앙값 {statistics.median(gaps) * 100:.0f} cm, '
          f'최소 {min(gaps) * 100:.0f} cm, {TIGHT_M * 100:.0f} cm 미만 {sum(g < TIGHT_M for g in gaps)}회')
    for gate in gates:
        print(f'  {gate:5}', ' '.join(f'{gap * 100:.0f}' for name, gap in passes if name == gate))


def print_robot(name, track, reports, home, walls, began):
    """reports는 로봇이 보고한 [(시각, x, y, 상태), ...], home은 충전 위치 (x, y)"""
    # 파일 이름의 시작 시각은 초 단위이고 보고도 조금 늦으므로, 두 궤적이 가장 잘 겹치는 시간 차를 쓴다.
    actual = by_tenth(track)
    shift = min((i / 10 for i in range(-10, 21)),
                key=lambda s: statistics.median(position_errors(reports, actual, s) or [math.inf]))
    errors = position_errors(reports, actual, shift)
    if not errors:
        print(f'{name}: 실제 위치와 보고한 위치의 시각이 겹치지 않습니다. Task가 시작되기 전에 끝난 실행인지 확인하세요.')
        return
    wall, t, x, y = min((wall_gap((x, y, yaw), walls), t, x, y) for t, x, y, yaw in track[::3])
    print(f'{name}: 차체와 벽 최소 {wall * 100:.0f} cm (위치 {x:.2f}, {y:.2f}, {t - began:.0f}초), '
          f'AMCL 오차 중앙값 {statistics.median(errors) * 100:.0f} cm, 최대 {max(errors) * 100:.0f} cm')

    charging = [t for t, _, _, state in reports if state == 'CHARGING']
    if charging:
        _, x, y, yaw = nearest(track, charging[0] + shift + 1)
        print(f'  충전 위치 정차: 목표에서 {math.dist((x, y), home) * 100:.0f} cm, '
              f'벽까지 {wall_gap((x, y, yaw), walls) * 100:.0f} cm, 방향 {math.degrees(yaw):.0f}도')


def print_closest(tracks, began):
    """로봇 두 대씩 묶어 같은 시각의 중심 간 거리가 가장 짧았던 순간을 출력한다."""
    for a, b in combinations(tracks, 2):
        other = by_tenth(tracks[b])
        distances = [(math.dist((x, y), other[round(t, 1)]), t)
                     for t, x, y, _ in tracks[a] if round(t, 1) in other]
        if distances:
            distance, t = min(distances)
            print(f'{a}-{b} 중심 간 최소 {distance:.2f} m ({t - began:.0f}초)')


def main():
    folder = Path(sys.argv[1])
    states_file = max(folder.glob('*_task_states.csv'))
    began = datetime.strptime(states_file.name[:15], '%Y%m%d_%H%M%S').timestamp()
    with open(states_file, encoding='utf-8') as file:
        rows = [r for r in csv.DictReader(file) if r['x']]
    walls = list(wall_boxes())
    graph = yaml.safe_load((HERE.parent / '19-open-rmf/lab_arena.yaml').read_text(encoding='utf-8'))
    places = {v[2]['name']: v[:2] for v in graph['levels']['L1']['vertices']}
    tracks = read_tracks(folder)

    print_gates(tracks, {gate: places[gate] for gate in GATES}, walls)
    stuck = count_lines(folder.glob('nav2_*.log'), '[controller_server]: Failed to make progress')
    print(f'Nav2 진행 실패 {stuck}회, 관제 정지 {count_lines([folder / "fleet.log"], "FLEET STOP")}회')
    for name, track in tracks.items():
        reports = [(began + float(r['경과 s']), float(r['x']), float(r['y']), r['상태'])
                   for r in rows if r['로봇'] == name]
        print_robot(name, track, reports, places['home' + name[-1]], walls, began)
    print_closest(tracks, began)


if __name__ == '__main__':
    main()
