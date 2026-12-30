"""기차처럼 한 줄로 달리는 속도 계산. ROS에 의존하지 않는다.

모든 로봇이 같은 레일(ring.py) 위를 달린다. 선두는 정해진 속도로, 뒤 로봇은 앞 로봇과의 거리를 맞추며 간다.
"""

from dataclasses import dataclass
import math

PERIOD_S = 0.05         # 계산 주기
LOOKAHEAD_M = 0.28      # 레일에서 이만큼 앞을 보고 방향을 잡는다
TURN_FIRST = 0.7        # 방향이 이보다 틀어졌으면 제자리에서 먼저 돈다 (rad)
MAX_TURN = 1.0          # rad/s
SPEED_UP, SLOW_DOWN = 0.25, 0.6  # m/s^2
ON_RAIL_M = 0.45        # 레일에서 이 안에 있는 로봇은 길을 막고 있는 것으로 본다
STILL = 0.015           # 이보다 느린 명령은 정지로 본다 (m/s)

# 라이다로 본 옆 벽과의 거리로 레일을 옆으로 옮긴다. AMCL 위치가 10 cm쯤 틀려도 벽에 붙지 않게 한다.
SIDE_M = 0.16           # 차체 폭의 절반
BESIDE_M = (-0.25, 0.30)  # 로봇 중심에서 앞뒤로 이 구간에 있는 벽만 본다
WANT_CLEAR_M = 0.20     # 벽과 이만큼 떨어지면 충분하다
MAX_SHIFT_M = 0.12


@dataclass
class Car:
    """로봇 한 대의 지금 상태."""
    pose: tuple          # (x, y, yaw)
    speed: float = 0.0   # 직전에 보낸 속도 명령. 레일을 타지 않는 로봇은 0
    shift: float = 0.0   # 벽을 피해 레일을 옆으로 옮길 거리(m). 왼쪽이 +


def wall_shift(points):
    """로봇 기준 라이다 점 (앞, 왼쪽)에서, 양옆이 비슷하게 비도록 옮길 거리(m)를 구한다."""
    left = right = WANT_CLEAR_M
    for ahead, side in points:
        if BESIDE_M[0] <= ahead <= BESIDE_M[1] and abs(side) > SIDE_M / 2:
            if side > 0:
                left = min(left, side - SIDE_M)
            else:
                right = min(right, -side - SIDE_M)
    return max(-MAX_SHIFT_M, min(MAX_SHIFT_M, left - right))


def steer(ring, car, s, speed):
    """레일 위 조금 앞의 점을 향하는 (전진 속도, 회전 속도)."""
    x, y, yaw = car.pose
    tx, ty = ring.at(s + LOOKAHEAD_M)
    tx, ty = tx - car.shift * math.sin(yaw), ty + car.shift * math.cos(yaw)
    angle = math.remainder(math.atan2(ty - y, tx - x) - yaw, math.tau)
    if speed <= 0:
        return 0.0, 0.0
    if abs(angle) > TURN_FIRST:
        return 0.0, max(-MAX_TURN, min(MAX_TURN, 1.5 * angle))
    turn = 2 * speed * math.sin(angle) / math.dist((x, y), (tx, ty))
    return speed, max(-MAX_TURN, min(MAX_TURN, turn))


def front_gap(ring, name, s, cars):
    """레일을 따라 가장 가까운 앞 로봇까지의 (거리, 그 로봇의 속도). 앞에 없으면 (무한대, 0)."""
    best = (math.inf, 0.0)
    for other, car in cars.items():
        if other == name:
            continue
        other_s, off = ring.project(car.pose[:2])
        distance = ring.offset(s, other_s)
        if off <= ON_RAIL_M and 0 < distance < best[0]:
            best = (distance, car.speed)
    return best


def too_close(name, cars, safe_m):
    """진행 방향 앞쪽에 안전거리보다 가까운 로봇이 있다."""
    x, y, yaw = cars[name].pose
    for other, car in cars.items():
        dx, dy = car.pose[0] - x, car.pose[1] - y
        if other != name and math.hypot(dx, dy) < safe_m and dx * math.cos(yaw) + dy * math.sin(yaw) > 0:
            return True
    return False


def leader_speed(cfg, gaps, waiting):
    """뒤가 벌어졌거나 합류하는 로봇이 있으면 선두가 천천히 달려 기다려 준다."""
    slack = max([gap - cfg['target_gap_m'] for gap in gaps], default=0.0)
    ratio = 1.0 - (slack - 0.3)  # 0.3 m까지는 그대로, 1 m 더 벌어질 때마다 100% 줄인다
    if waiting:
        ratio = 0.0
    return cfg['cruise_mps'] * max(cfg['ease_ratio'], min(1.0, ratio))


def plan(ring, cfg, train, cars, limit_m, waiting, stay=()):
    """기차의 앞에서부터 (전진, 회전) 속도를 정한다.

    train: 앞에서부터 늘어놓은 이름, cars: {이름: Car} (길을 막을 수 있는 기차 밖 로봇도 넣는다)
    limit_m: 선두가 RMF의 허락을 받은 남은 거리, waiting: 합류하는 로봇이 있다, stay: 그 자리에 서 있을 로봇
    """
    arcs = [ring.project(cars[name].pose[:2])[0] for name in train]
    gaps = [ring.ahead(rear, front) for front, rear in zip(arcs, arcs[1:])]
    commands = {}
    for i, name in enumerate(train):
        car = cars[name]
        gap, front_speed = front_gap(ring, name, arcs[i], cars)
        wanted = cfg['max_mps']
        if i == 0:
            wanted = min(leader_speed(cfg, gaps, waiting), math.sqrt(2 * 0.2 * max(limit_m, 0.0)))
        if math.isfinite(gap):
            wanted = min(wanted, front_speed + cfg['gap_gain'] * (gap - cfg['target_gap_m']))
        if name in stay or too_close(name, cars, cfg['min_safe_distance_m']):
            wanted = 0.0
        wanted = max(0.0, wanted)
        speed = max(car.speed - SLOW_DOWN * PERIOD_S, min(car.speed + SPEED_UP * PERIOD_S, wanted))
        if wanted < STILL and speed < STILL:
            speed = 0.0
        commands[name] = steer(ring, car, arcs[i], speed)
        car.speed = commands[name][0]  # 바로 뒤 로봇이 이 값을 쓴다
    return commands
