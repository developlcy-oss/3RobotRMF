"""편대 소속과 순번 결정 순수 로직. ROS에 의존하지 않는다."""

import math

VALID_STATES = ('FORMATION', 'LEAVING', 'CHARGING', 'RETURNING')
VALID_COMMANDS = ('LEAVING', 'CLEARED', 'CHARGING', 'RETURNING', 'FORMATION')
RECORD_FIELDS = ('rev', 'state', 'cleared', 'seq')
ALLOWED_TRANSITIONS = {
    'LEAVING': ('FORMATION',),
    'CHARGING': ('LEAVING',),
    'RETURNING': ('CHARGING',),
    'FORMATION': ('RETURNING',),
}


def _is_finite_number(value):
    return (not isinstance(value, bool)
            and isinstance(value, (int, float))
            and math.isfinite(value))


def _is_int(value):
    return type(value) is int


def battery_percent(voltage, empty_v, full_v):
    """전압(V)을 empty_v~full_v 구간의 0~100 %로 선형 변환한다."""
    if not (_is_finite_number(voltage) and _is_finite_number(empty_v) and _is_finite_number(full_v)):
        return None
    if voltage <= 7.0 or full_v <= empty_v:
        return None
    pct = (voltage - empty_v) * 100.0 / (full_v - empty_v)
    return float(max(0.0, min(100.0, pct)))


class Membership:
    """각 로봇이 소속 기록을 교환해 합의하는 편대 멤버십."""

    battery_percent = staticmethod(battery_percent)

    def __init__(self, name, names):
        names = list(names)
        if not names or len(set(names)) != len(names) or not all(isinstance(n, str) and n for n in names):
            raise ValueError('names는 비어 있지 않은 고유한 문자열 이름 목록이어야 합니다.')
        if name not in names:
            raise ValueError(f'자기 이름 {name!r}이 names {names}에 없습니다.')
        self.name = name
        self.names = names
        self.initial_pos = {n: i for i, n in enumerate(names)}
        self.records = {
            n: {'rev': 0, 'state': 'FORMATION', 'cleared': False, 'seq': i}
            for i, n in enumerate(names)
        }
        self.heard = set()

    @property
    def ready(self):
        return all(n in self.heard for n in self.names if n != self.name)

    def _valid_records(self, records):
        # 일부만 담긴 메시지를 받아들이면 기록 교환 없이 ready가 될 수 있다.
        if not isinstance(records, dict) or set(records) != set(self.names):
            return False
        for robot, rec in records.items():
            if robot not in self.names or not isinstance(rec, dict):
                return False
            if set(rec.keys()) != set(RECORD_FIELDS):
                return False
            if not _is_int(rec['rev']) or rec['rev'] < 0:
                return False
            if rec['state'] not in VALID_STATES or not isinstance(rec['state'], str):
                return False
            if type(rec['cleared']) is not bool:
                return False
            if not _is_int(rec['seq']) or rec['seq'] < 0:
                return False
        return True

    def merge(self, sender, records):
        """유효한 소속 메시지를 반영한다. 형식이 틀리면 아무것도 바꾸지 않고 False."""
        if not isinstance(sender, str) or sender not in self.names:
            return False
        if not self._valid_records(records):
            return False
        self.heard.add(sender)
        for robot, rec in records.items():
            if rec['rev'] > self.records[robot]['rev']:
                self.records[robot] = {
                    'rev': rec['rev'],
                    'state': rec['state'],
                    'cleared': rec['cleared'],
                    'seq': rec['seq'],
                }
        return True

    def request(self, cmd):
        """상태 명령을 적용하고 (성공 여부, 이유)를 돌려준다."""
        if not self.ready:
            return False, '아직 모든 동료에게서 소속 기록을 받지 못했습니다 (ready 전).'
        if not isinstance(cmd, str):
            return False, f'명령은 문자열이어야 합니다: {cmd!r}'
        if cmd not in VALID_COMMANDS:
            return False, f'지원하지 않는 명령입니다: {cmd!r}'

        rec = self.records[self.name]
        state = rec['state']

        if cmd == 'CLEARED':
            if state != 'LEAVING':
                return False, f'{state} 상태에서는 CLEARED를 적용할 수 없습니다.'
            if rec['cleared']:
                return False, '이미 CLEARED된 상태입니다 (중복 명령).'
            rec['cleared'] = True
            rec['rev'] += 1
            return True, f'LEAVING 중 CLEARED 적용 (rev={rec["rev"]})'

        allowed_from = ALLOWED_TRANSITIONS[cmd]
        if state not in allowed_from:
            if state == cmd:
                return False, f'이미 {state} 상태입니다 (중복 명령).'
            return False, f'{state} -> {cmd} 전이는 허용되지 않습니다.'

        rec['state'] = cmd
        rec['cleared'] = False
        if cmd == 'FORMATION':
            rec['seq'] = max(r['seq'] for r in self.records.values()) + 1
        rec['rev'] += 1
        return True, f'{state} -> {cmd} 전환 완료 (rev={rec["rev"]}, seq={rec["seq"]})'

    def order_target(self):
        """(1부터의 순번, 바로 앞 로봇 이름 또는 '') 또는 미정/편대 밖 값을 돌려준다."""
        if not self.ready:
            return None, None
        formation = [
            n for n in self.names
            if self.records[n]['state'] == 'FORMATION'
            or (self.records[n]['state'] == 'LEAVING' and not self.records[n]['cleared'])
        ]
        formation.sort(key=lambda n: (self.records[n]['seq'], self.initial_pos[n]))
        if self.records[self.name]['state'] == 'FORMATION':
            idx = formation.index(self.name)
            return idx + 1, (formation[idx - 1] if idx > 0 else '')
        return 0, ''
