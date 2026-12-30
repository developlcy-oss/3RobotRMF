"""배터리 이탈, 충전 대기, 복귀, 편대 합류 판단. ROS에 의존하지 않는다.

편대는 기차처럼 한 줄로 레일(ring.py)을 돈다. 선두만 RMF 순찰 작업을 받고, 뒤 로봇은 앞 로봇을 따라간다.
간격을 맞추는 속도 계산은 train_control.py가 한다. 여기서는 누가 기차에 있는지, 언제 빠지고 들어오는지를 정한다.
tick()이 할 일 목록을 돌려주고, 실제 전송은 formation_task.py가 맡는다.
"""

from dataclasses import dataclass, field
import math

# 있는 곳(place)
HOME = 'home'  # 자기 충전 위치(homeN)
RAIL = 'rail'  # 레일 위
# RMF에 맡긴 이동(leg). HOME은 충전 위치로 가는 중이라는 뜻으로도 쓴다.
ROOM = 'room'  # 충전 위치에서 자기 방(roomN)으로 나오는 중
TOUR = 'tour'  # 선두의 순찰

# 속도 계산에 넘기는 값. min_safe_distance_m와 target_gap_m는 formation.yaml에 있다.
TRAIN_KEYS = ('cruise_mps', 'max_mps', 'ease_ratio', 'gap_gain')
TASK_KEYS = TRAIN_KEYS + (
    'low_hold_s', 'full_hold_s', 'home_tolerance_m', 'clear_path_m', 'clear_robot_m', 'clear_hold_s',
    'join_clear_m', 'join_room_m', 'report_stale_s')
MAX_MPS = 0.26         # Waffle Pi와 nav2.yaml의 최고 속도
OFF_ROUTE_M = 0.45     # 레일에서 이보다 멀면 위치를 알 수 없다고 본다
ARRIVE_M = 0.6         # 도착 보고 위치의 허용 오차 (Nav2 목표 허용 오차 0.25 m보다 넉넉하게)
EXIT_M = (-0.1, 0.3)   # 자기 방 앞을 기준으로 이 구간에 있으면 충전 위치로 빠질 수 있다 (RMF 허용 거리 0.35 m)
FORMED_M = 0.25        # 출발할 때 간격이 목표보다 이만큼 넘게 벌어지지 않으면 줄이 완성된 것으로 본다
BOARD_S = 1.0          # 레일에 오른 뒤 선두 순찰을 맡기기까지 (관제가 먼저 레일 주행으로 바꾸도록)
LAPS = 25              # 순찰 작업 하나로 도는 바퀴 수. 끝나면 다시 요청한다
RETRY_S = 1.0          # 상태 명령이 반영되지 않으면 다시 보내는 간격
LOCALIZE_S = 3.0       # 전원을 껐다 켠 로봇에 위치를 다시 알려 주는 간격
YAW_TOLERANCE = 0.35   # rad
RECOVERED_HOLD_S = 2.0


def check_settings(settings):
    for key in TASK_KEYS:
        value = settings.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or value <= 0:
            raise ValueError(f'{key}는 0보다 큰 숫자여야 합니다: {value!r}')
    if not settings['cruise_mps'] < settings['max_mps'] <= MAX_MPS:
        raise ValueError(f'속도는 cruise_mps < max_mps <= {MAX_MPS} 이어야 합니다.')
    if settings['ease_ratio'] > 1:
        raise ValueError(f'ease_ratio는 1 이하여야 합니다: {settings["ease_ratio"]}')
    if not (settings['leave_battery_pct'] < settings['manual_return_min_pct']
            <= settings['full_battery_pct'] <= 100):
        raise ValueError('배터리 기준은 leave < manual_return_min <= full <= 100 이어야 합니다.')


class HoldTimer:
    """조건이 끊기지 않고 이어진 시간을 잰다."""

    def __init__(self):
        self.since = None

    def held(self, condition, now, seconds):
        if not condition:
            self.since = None
            return False
        if self.since is None:
            self.since = now
        return now - self.since >= seconds


@dataclass(eq=False)  # 로봇마다 하나뿐이므로 값이 아니라 객체로 비교하고, dict 키로도 쓴다
class Unit:
    name: str
    room: int                  # 자기 방 번호. waffleN은 roomN 옆의 homeN에서 충전한다.
    state: str = None          # 로봇이 보고한 FORMATION / LEAVING / CHARGING / RETURNING
    order: int = None
    rank: int = None           # 마지막으로 받은 순번. 이탈하는 동안에도 기차 안의 자리를 안다
    pct: float = None
    pose: tuple = None         # (x, y, yaw)
    seen: float = -math.inf
    place: str = None          # 마지막으로 있던 곳: HOME 또는 RAIL
    leg: str = None            # RMF에 맡긴 이동: HOME, ROOM, TOUR. 없으면 None
    railed: float = None       # 레일에 오른 시각
    ending: bool = False       # 순찰 작업을 취소하는 중
    fault: str = ''
    cleared: bool = False      # 이탈 로봇이 경로를 비켰다
    ask_leave: bool = False    # 사람이 요청한 이탈
    ask_return: bool = False   # 완충 전에 사람이 요청한 복귀
    low: bool = False
    at_home: bool = False
    returning_since: float = None
    parked: tuple = None       # 충전 위치에 선 자세
    lost_since: float = None   # 충전 중 신호가 끊긴 시각 (배터리 교체)
    command: tuple = ('', -math.inf)
    localized: float = -math.inf
    low_timer: HoldTimer = field(default_factory=HoldTimer)
    full_timer: HoldTimer = field(default_factory=HoldTimer)
    clear_timer: HoldTimer = field(default_factory=HoldTimer)

    @property
    def xy(self):
        return self.pose[:2] if self.pose else None

    @property
    def in_train(self):
        """레일 위에서 한 줄로 달리는 중. 이탈할 로봇도 자기 방에 닿을 때까지는 제자리를 지킨다."""
        return (self.place == RAIL and self.leg in (None, TOUR) and self.rank is not None
                and self.state in ('FORMATION', 'LEAVING'))

    @property
    def pct_text(self):
        return '측정값 없음' if self.pct is None else f'{self.pct:.1f}%'


class FormationTask:
    """할 일은 튜플로 돌려준다.

    ('go', 이름, 장소들)        RMF에 이동 요청. 장소는 'room3', 'home1' 형식
    ('cancel', 이름)            진행 중인 이동 취소
    ('state', 이름, 명령)       로봇의 /formation/set_state 로 보낼 명령
    ('localize', 이름, 자세)    전원을 다시 켠 로봇의 AMCL에 위치 입력
    ('event', 이름, 내용)       기록과 화면 출력
    """

    def __init__(self, names, ring, settings):
        check_settings(settings)
        self.ring = ring
        self.cfg = settings
        self.units = {name: Unit(name, int(name[-1]) - 1) for name in names}
        self.running = False
        self.now = -math.inf      # 마지막 tick 시각
        self.hold = ''
        self.formed = False       # 출발한 뒤 한 줄이 만들어졌다
        self.disturbed = None     # 이탈·합류로 간격이 흐트러진 시각
        self.recovered = HoldTimer()

    # ---- 밖에서 들어오는 정보 ----

    def report(self, name, data, now):
        unit = self.units[name]
        unit.order, unit.pct = data['order'], data['battery_pct']
        unit.rank = data['order'] or unit.rank
        if data['order'] is not None:
            # 순번 합의 전에는 전원을 다시 켠 로봇이 초기 상태(FORMATION)를 보고하므로 상태를 믿지 않는다.
            unit.state = data['state']
        unit.pose = None if data['x'] is None else (data['x'], data['y'], data['yaw'])
        unit.seen = now

    def leg_result(self, name, status):
        """RMF가 알려 준 이동 결과: completed, canceled, failed 등."""
        unit = self.units[name]
        if unit.leg is None:
            return []
        leg, unit.leg, ending, unit.ending = unit.leg, None, unit.ending, False
        if status == 'completed':
            if leg != TOUR and self._fresh(unit, self.now) and unit.xy and math.dist(
                    unit.xy, self._point(unit, leg)) > ARRIVE_M:
                return self._fail(unit, f'{self._label(unit, leg)} 도착 보고와 실제 위치가 다름')
            # 보고가 끊긴 사이에 도착했으면, 보고가 돌아온 뒤 _locate가 좌표로 정한다.
            self._put(unit, (HOME if leg == HOME else RAIL) if self._fresh(unit, self.now) else None)
            return []
        if ending and status in ('canceled', 'killed'):
            return []  # 우리가 순찰을 끝냈다
        return self._fail(unit, f'{self._label(unit, leg)} 이동 {status}')

    def request(self, command, name=None):
        """사람이 보낸 명령을 처리하고 (성공 여부, 설명)을 돌려준다."""
        if command == 'start':
            problem = self._start_problem()
            if problem:
                return False, problem
            for unit in self.units.values():
                # 멈춘 동안 사람이 로봇을 옮겼을 수 있으므로 현재 좌표로 위치를 다시 정한다.
                moved = not self.running and unit.leg is None and not self._parked(unit)
                if unit.fault or moved:
                    unit.fault, unit.place = '', None
            if not self.running:
                self.formed = False
            self.running = True
            return True, '편대 주행을 시작합니다.'
        if command == 'stop':
            self.running = False
            return True, '편대를 세웁니다. 충전 위치를 오가던 로봇은 도착한 뒤 섭니다.'
        unit = self.units.get(name)
        if unit is None:
            return False, f'참가하지 않는 로봇입니다: {name}'
        if command == 'leave':
            if unit.state != 'FORMATION':
                return False, f'{name}은 편대 주행 중이 아닙니다 (상태 {unit.state}).'
            unit.ask_leave = True
            return True, f'{name}에 복귀 명령을 보냅니다.'
        if command == 'return':
            minimum = self.cfg['manual_return_min_pct']
            if unit.state != 'CHARGING':
                return False, f'{name}은 충전 대기 중이 아닙니다 (상태 {unit.state}).'
            if not unit.at_home or unit.lost_since is not None:
                return False, f'{name}이 충전 위치(home{unit.room + 1})에 있는지 확인되지 않습니다.'
            if unit.pct is None or unit.pct < minimum:
                return False, f'{name} 잔량({unit.pct_text})이 수동 복귀 기준 {minimum}% 미만입니다.'
            unit.ask_return = True
            return True, f'{name}을 편대로 복귀시킵니다.'
        return False, f'지원하지 않는 명령입니다: {command}'

    def _start_problem(self):
        waiting = [u.name for u in self.units.values() if u.state is None]
        if waiting:
            return f'상태를 아직 받지 못한 로봇: {", ".join(waiting)}'
        # 순번대로 이은 거리의 합이 한 바퀴를 넘으면 실제로 선 순서가 순번과 다르다.
        arcs = [self.ring.project(u.xy)[0] for u in self.formation() if u.xy]
        total = sum(self.ring.ahead(rear, front) for front, rear in zip(arcs, arcs[1:]))
        if total >= self.ring.length:
            return '순번과 실제 배치 순서가 다릅니다. 출발 방과 direction 설정을 확인하세요.'
        return ''

    def hint(self):
        """관제(train_fleet.py)에 넘길 값: 기차 순서와 속도 설정, 충전 위치에 세워 둔 로봇, 배터리 잔량."""
        train = self.train()
        return {
            'speed': {},
            'parked': [u.name for u in self.units.values() if self._parked(u)],
            'soc': {u.name: round(u.pct / 100, 3) for u in self.units.values() if u.pct is not None},
            'train': {
                'order': [u.name for u in train],
                'stay': [u.name for u in train if self._at_exit(u)],
                'moving': self.running and not self.hold,
                'waiting': any(u.state == 'RETURNING' and (u.leg == ROOM or u.place == RAIL)
                               for u in self.units.values()),
                'settings': {key: self.cfg[key]
                             for key in TRAIN_KEYS + ('target_gap_m', 'min_safe_distance_m')},
            },
        }

    def train(self):
        """레일 위에서 앞에서부터 늘어놓은 로봇."""
        return sorted((u for u in self.units.values() if u.in_train), key=lambda u: u.rank)

    def formation(self):
        """편대 순번대로 늘어놓은 로봇. 이탈 중인 로봇은 넣지 않는다."""
        members = [u for u in self.units.values() if u.state == 'FORMATION' and u.order]
        return sorted(members, key=lambda u: u.order)

    def gaps(self):
        """{이름: 경로를 따라 잰 앞 로봇까지의 거리(m)}. 선두는 넣지 않는다."""
        train = [u for u in self.train() if u.xy]
        return {rear.name: self.ring.ahead(self._arc(rear), self._arc(front))
                for front, rear in zip(train, train[1:])}

    # ---- 주기 처리 ----

    def tick(self, now):
        self.now = now
        out = []
        for unit in self.units.values():
            self._locate(unit, now, out)
            self._update_state(unit, now, out)
        self._check_rail(out)
        self._check_hold(now, out)
        self._end_tours(out)
        if self.running and not self.hold:
            self._check_formed(out)
            self._dispatch(now, out)
        self._check_recovered(now, out)
        return out

    def _fresh(self, unit, now):
        return now - unit.seen <= self.cfg['report_stale_s']

    def _parked(self, unit):
        return unit.state == 'CHARGING' and unit.place == HOME and unit.leg is None

    def _point(self, unit, leg):
        return (self.ring.homes if leg == HOME else self.ring.rooms)[unit.room]

    def _label(self, unit, leg):
        return '순찰' if leg == TOUR else f'{leg}{unit.room + 1}'

    def _put(self, unit, place):
        unit.place = place
        unit.railed = self.now if place == RAIL else None

    def _arc(self, unit):
        return self.ring.project(unit.xy)[0]

    def _fail(self, unit, reason):
        unit.fault, unit.leg, unit.ending = reason, None, False
        return [('event', unit.name, f'오류: {reason}. 확인한 뒤 start를 다시 보내세요.')]

    def _locate(self, unit, now, out):
        """시작하거나 오류를 푼 뒤, 현재 좌표로 어디에 있는지 정한다."""
        if unit.place is not None or unit.leg is not None or unit.fault:
            return
        if not unit.xy or not self._fresh(unit, now):
            return
        home, room = self.ring.homes[unit.room], self.ring.rooms[unit.room]
        off = self.ring.project(unit.xy)[1]
        if math.dist(unit.xy, home) <= self.cfg['home_tolerance_m']:
            self._put(unit, HOME)
        elif off <= OFF_ROUTE_M:
            self._put(unit, RAIL)
        elif math.dist(unit.xy, home) < math.dist(home, room):
            self._put(unit, HOME)  # 충전 위치와 방 사이
        else:
            out.extend(self._fail(unit, f'레일에서 {off:.2f} m 떨어져 있음'))

    def _send_state(self, unit, command, now, out):
        # 로봇 보고에 반영될 때까지 1초마다 다시 보낸다.
        last_command, sent_at = unit.command
        if last_command != command:
            out.append(('event', unit.name, f'{command} (배터리 {unit.pct_text})'))
        elif now - sent_at < RETRY_S:
            return
        unit.command = (command, now)
        out.append(('state', unit.name, command))

    def _update_state(self, unit, now, out):
        cfg = self.cfg
        home = self.ring.homes[unit.room]
        unit.at_home = bool(unit.xy) and math.dist(unit.xy, home) <= cfg['home_tolerance_m']

        fresh = self._fresh(unit, now)
        known = fresh and unit.pct is not None
        low_now = known and unit.pct <= cfg['leave_battery_pct']
        full_now = known and unit.at_home and unit.pct >= cfg['full_battery_pct']
        unit.low = unit.low_timer.held(low_now, now, cfg['low_hold_s'])
        full = unit.full_timer.held(full_now, now, cfg['full_hold_s'])

        if self._parked(unit):
            self._watch_power(unit, fresh, now, out)
        if not fresh or unit.fault:
            return

        if unit.state == 'FORMATION':
            unit.returning_since, unit.cleared = None, False
            if self.running and (unit.low or unit.ask_leave):
                self._send_state(unit, 'LEAVING', now, out)
        elif unit.state == 'LEAVING':
            unit.ask_leave = False
            if unit.at_home and unit.place == HOME and unit.leg is None:
                self._disturb(now)
                self._send_state(unit, 'CHARGING', now, out)
            elif unit.leg == HOME and not unit.cleared:
                if unit.clear_timer.held(self._out_of_way(unit), now, cfg['clear_hold_s']):
                    unit.cleared = True
                    self._disturb(now)
                    self._send_state(unit, 'CLEARED', now, out)
        elif unit.state == 'CHARGING':
            # 완충 기준을 채우거나 사람이 복귀를 요청할 때까지 충전 위치를 지킨다.
            if unit.at_home and unit.lost_since is None and (full or unit.ask_return):
                self._send_state(unit, 'RETURNING', now, out)
        elif unit.state == 'RETURNING':
            unit.ask_return = False
            if unit.returning_since is None:
                unit.returning_since = now
            if unit.place == RAIL and unit.leg is None:
                self._disturb(now)
                self._send_state(unit, 'FORMATION', now, out)

    def _watch_power(self, unit, fresh, now, out):
        """배터리를 바꾸느라 전원이 꺼졌다 켜지면 세워 둔 자세를 AMCL에 다시 알려 준다."""
        if not fresh:
            if unit.lost_since is None:
                unit.lost_since = now
                text = '충전 중 신호 끊김: 배터리 교체로 보고 나머지는 계속 주행'
                if unit.parked is None:
                    text += '. 세워 둔 방향을 모르니 다시 켠 뒤 RViz에서 위치를 지정하세요'
                out.append(('event', unit.name, text))
            return
        if unit.lost_since is None:
            if unit.at_home:
                unit.parked = unit.pose
            return
        if unit.parked is None:
            confirmed = unit.at_home  # 사람이 위치를 지정할 때까지 기다린다
        else:
            turned = (abs(math.remainder(unit.pose[2] - unit.parked[2], 2 * math.pi))
                      if unit.pose else math.inf)
            confirmed = (unit.localized > unit.lost_since and unit.at_home
                         and turned <= YAW_TOLERANCE)
        if confirmed:
            unit.lost_since = None
            out.append(('event', unit.name, '전원 복귀, 충전 위치 확인'))
        elif unit.parked and now - unit.localized >= LOCALIZE_S:
            unit.localized = now
            out.append(('localize', unit.name, unit.parked))

    def _out_of_way(self, unit):
        if not unit.xy or self.ring.project(unit.xy)[1] < self.cfg['clear_path_m']:
            return False
        return all(math.dist(unit.xy, other.xy) >= self.cfg['clear_robot_m']
                   for other in self.units.values()
                   if other is not unit and other.in_train and other.xy)

    def _disturb(self, now):
        if self.disturbed is None:
            self.disturbed = now
        self.recovered.since = None

    def _check_hold(self, now, out):
        reasons = []
        for unit in self.units.values():
            if unit.fault:
                reasons.append(f'{unit.name}: {unit.fault}')
            elif self._parked(unit):
                continue  # 충전 위치에 세워 둔 로봇은 신호가 끊겨도 된다 (배터리 교체)
            elif not self._fresh(unit, now) or unit.order is None:
                reasons.append(f'{unit.name}: 상태 또는 순번을 받지 못함')
            elif not unit.xy:
                reasons.append(f'{unit.name}: 위치를 모름')
            elif unit.state == 'CHARGING' and unit.place != HOME:
                reasons.append(f'{unit.name}: 충전 상태인데 충전 위치에 없음')
        hold = ', '.join(reasons)
        if hold != self.hold:
            out.append(('event', '', f'새 출발 보류: {hold}' if hold else '보류 해제'))
        self.hold = hold

    def _check_rail(self, out):
        for unit in self.train():
            off = self.ring.project(unit.xy)[1] if unit.xy else 0.0
            if off > OFF_ROUTE_M and not unit.fault:
                if unit.leg == TOUR:
                    out.append(('cancel', unit.name))
                out.extend(self._fail(unit, f'레일에서 {off:.2f} m 벗어남'))

    # ---- 출발 판단 ----

    def _at_exit(self, unit):
        """이탈할 로봇이 자기 방 앞에 왔다. 여기서 충전 위치로 빠진다."""
        if unit.state != 'LEAVING' or unit.place != RAIL or not unit.xy:
            return False
        return EXIT_M[0] <= self.ring.offset(self.ring.room_s[unit.room], self._arc(unit)) <= EXIT_M[1]

    def _end_tours(self, out):
        """선두가 빠질 차례이거나 편대를 세울 때 순찰 작업을 취소한다."""
        for unit in self.units.values():
            if unit.leg == TOUR and not unit.ending and (not self.running or self._at_exit(unit)):
                unit.ending = True
                out.append(('cancel', unit.name))

    def _check_formed(self, out):
        """모두 레일에 올라 간격을 좁히면 선두가 출발한다."""
        if self.formed:
            return
        waiting = [u for u in self.units.values() if u.state == 'FORMATION' and not u.in_train]
        if self.train() and not waiting and all(
                gap <= self.cfg['target_gap_m'] + FORMED_M for gap in self.gaps().values()):
            self.formed = True
            out.append(('event', '', '한 줄 완성, 출발: ' + ' -> '.join(u.name for u in self.train())))

    def _may_board(self, unit):
        """충전 위치에서 레일로 나와도 되는지. 자기 방 앞이 비어 있어야 한다."""
        here = self.ring.room_s[unit.room]
        arcs = [self._arc(u) for u in self.units.values()
                if u is not unit and u.place == RAIL and u.xy]
        if any(abs(self.ring.offset(here, s)) < self.cfg['join_clear_m'] for s in arcs):
            return False
        if unit.state == 'FORMATION':
            return True  # 처음 출발할 때는 모두 함께 나온다
        # 복귀는 한 대씩, 후미가 지나간 뒤 선두가 다시 오기 전에 들어간다.
        if any(u is not unit and u.state == 'RETURNING' and (u.leg == ROOM or u.place == RAIL)
               for u in self.units.values()):
            return False
        train = self.train()
        if not self.formed or not train:
            return self.formed or not any(u.state == 'FORMATION' for u in self.units.values())
        behind = self.ring.ahead(self._arc(train[0]), here)   # 선두가 이 방에 올 때까지
        length = self.ring.ahead(self._arc(train[-1]), self._arc(train[0]))
        passed = self.ring.ahead(here, self._arc(train[-1]))  # 후미가 지나간 거리
        return behind >= self.cfg['join_room_m'] and passed + length + behind < self.ring.length + 0.01

    def _go(self, unit, leg, places, out):
        unit.leg = leg
        unit.clear_timer.since = None
        out.append(('go', unit.name, places))

    def _dispatch(self, now, out):
        for unit in self.units.values():
            if unit.leg is not None:
                continue
            if unit.state == 'LEAVING' and unit.place == HOME and not unit.at_home:
                self._go(unit, HOME, [self._label(unit, HOME)], out)
            elif self._at_exit(unit):
                self._go(unit, HOME, [self._label(unit, HOME)], out)
            elif unit.place == HOME and (unit.state == 'RETURNING' or unit.state == 'FORMATION'
                                         and not unit.low and not unit.ask_leave):
                if self._may_board(unit):
                    self._go(unit, ROOM, [self._label(unit, ROOM)], out)
        train = self.train()
        if not train or not self.formed and train[0].state == 'FORMATION':
            return
        leader = train[0]
        if leader.leg is None and leader.xy and not self._at_exit(leader) and now - leader.railed >= BOARD_S:
            rooms = self.ring.next_rooms(self._arc(leader), skip_m=0.4)
            self._go(leader, TOUR, [f'room{room + 1}' for room in rooms] * LAPS, out)

    # ---- 간격 회복 ----

    def _check_recovered(self, now, out):
        if self.disturbed is None:
            return
        busy = any(u.state == 'RETURNING' or u.leg == HOME for u in self.units.values())
        limit = self.cfg['target_gap_m'] + self.cfg['gap_tolerance_m']
        even = all(gap <= limit for gap in self.gaps().values())
        if self.recovered.held(not busy and even, now, RECOVERED_HOLD_S):
            order = ' -> '.join(u.name for u in self.formation()) or '없음'
            seconds = now - RECOVERED_HOLD_S - self.disturbed
            out.append(('event', '', f'간격 회복 {seconds:.0f}초: {order}'))
            self.disturbed = None
