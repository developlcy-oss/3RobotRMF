"""편대 순번 판정 순수 로직. ROS에 의존하지 않는다."""

import math

REQUIRED_FIELDS = (
    'robot', 'state', 'order', 'target', 'battery_pct',
    'battery_simulated', 'x', 'y', 'yaw',
)
VALID_STATES = ('FORMATION', 'LEAVING', 'CHARGING', 'RETURNING')


def _is_finite_number(val):
    return not isinstance(val, bool) and isinstance(val, (int, float)) and math.isfinite(val)


def _battery_label(battery):
    return f'{battery:.1f}%' if battery is not None else '측정값 없음'


def valid_report(report):
    """보고 딕셔너리의 필수 필드와 null 허용 규칙을 검사한다."""
    if not isinstance(report, dict):
        return False
    if any(key not in report for key in REQUIRED_FIELDS):
        return False
    if not isinstance(report['robot'], str) or report['state'] not in VALID_STATES:
        return False
    order = report['order']
    target = report['target']
    if order is None or target is None:
        if order is not None or target is not None:
            return False
    else:
        if isinstance(order, bool) or not isinstance(order, int) or order < 0:
            return False
        if not isinstance(target, str):
            return False
    if not isinstance(report['battery_simulated'], bool):
        return False
    battery = report['battery_pct']
    if battery is not None and (not _is_finite_number(battery) or not 0.0 <= battery <= 100.0):
        return False
    pose = (report['x'], report['y'], report['yaw'])
    if any(v is None for v in pose):
        if not all(v is None for v in pose):
            return False
    elif not all(_is_finite_number(v) for v in pose):
        return False
    return True


class OrderChecker:
    """로봇 보고를 받아 기준 순번을 갱신하고 판정한다.

    now는 호출자가 넘기는 time.monotonic() 초 단위 값이다.
    """

    def __init__(self, initial, grace_s=3.0, stale_s=2.0):
        self.names = tuple(initial)
        if not self.names or len(set(self.names)) != len(self.names):
            raise ValueError('초기 편대 이름은 중복 없이 최소 1개여야 합니다.')
        self.grace_s = float(grace_s)
        self.stale_s = float(stale_s)
        self.baseline = list(self.names)
        self.previous_baseline = list(self.baseline)
        self.stable_baseline = list(self.names)
        self.transition_baselines = [list(self.names)]
        self.baseline_changed_at = None
        self.reports = {}
        self.prev_state = {}
        self.events = []
        self.pending_joins = []
        self.comms_lost = set()
        self.last_result = None

    def _event(self, kind, name, detail, now, wall=None, battery_pct=None,
               order=None, verdict=''):
        ev = {
            'seq': len(self.events),
            't': now,
            'wall': wall,
            'name': name,
            'kind': kind,
            'detail': detail,
            'battery_pct': battery_pct,
            'order': order,
            'verdict': verdict,
        }
        self.events.append(ev)
        return ev

    def _invalidate_pending_joins(self, invalid_names):
        for seq in self.pending_joins[:]:
            ev = self.events[seq]
            if ev['name'] in invalid_names and ev['verdict'] == '확인 중':
                ev['verdict'] = '미확정'
                self.pending_joins.remove(seq)

    _valid = staticmethod(valid_report)

    def _expected(self):
        return {
            name: {
                'order': self.baseline.index(name) + 1 if name in self.baseline else 0,
                'target': (self.baseline[self.baseline.index(name) - 1]
                           if name in self.baseline and self.baseline.index(name) > 0 else ''),
            }
            for name in self.names
        }

    def _is_leaving_state(self, name):
        return self.prev_state.get(name) == 'LEAVING'

    def _active_baselines(self):
        if not any(self._is_leaving_state(name) for name in self.names):
            self.stable_baseline = list(self.baseline)
            self.transition_baselines = [list(self.baseline)]
        return self.transition_baselines

    def _matches_baseline(self, baseline, fresh):
        expected = {
            name: {
                'order': baseline.index(name) + 1 if name in baseline else 0,
                'target': (baseline[baseline.index(name) - 1]
                           if name in baseline and baseline.index(name) > 0 else ''),
            }
            for name in self.names
        }
        for name in self.names:
            rep = fresh[name]
            exp = expected[name]
            if rep['order'] != exp['order'] or rep['target'] != exp['target']:
                return False
        return True

    def update(self, name, report, now, wall=None):
        """유효한 보고를 반영한다. 잘못된 보고면 False를 돌려주고 상태를 바꾸지 않는다."""
        if name not in self.names or not self._valid(report) or report['robot'] != name:
            return False

        # 순번 미정인 로봇의 state는 동료와 합의되지 않은 초기값일 수 있다.
        # 재시작 직후의 가짜 합류/이탈 기록을 막기 위해 보고만 저장한다.
        if report['order'] is None:
            self.reports[name] = {'report': dict(report), 'seen': now, 'wall': wall}
            return True

        state = report['state']
        prev = self.prev_state.get(name)
        battery = report['battery_pct']
        bat_text = _battery_label(battery)
        initial_order = self.baseline.index(name) + 1 if name in self.baseline else 0

        if name in self.baseline and state in ('LEAVING', 'CHARGING', 'RETURNING'):
            if state == 'LEAVING':
                if prev != 'LEAVING':
                    self._event('이탈 시작', name,
                                f'{initial_order}번에서 이탈 시작 (배터리 {bat_text})',
                                now, wall, battery, initial_order)
            elif prev in (None, 'FORMATION'):
                self._event('이탈 시작', name,
                            f'LEAVING 보고 누락, {initial_order}번에서 기준 제거 (배터리 {bat_text})',
                            now, wall, battery, initial_order)
            self.previous_baseline = list(self.baseline)
            self.baseline.remove(name)
            self.baseline_changed_at = now
            if list(self.baseline) not in self.transition_baselines:
                self.transition_baselines.append(list(self.baseline))

        if state == 'CHARGING' and prev != 'CHARGING':
            self._event('교체 위치 도착', name,
                        f'배터리 교체 위치 도착 (배터리 {bat_text})',
                        now, wall, battery, 0)
        if state == 'RETURNING' and prev != 'RETURNING':
            self._event('복귀 시작', name,
                        f'배터리 교체 후 복귀 시작 (배터리 {bat_text})',
                        now, wall, battery, 0)

        if state == 'FORMATION' and name not in self.baseline:
            self.previous_baseline = list(self.baseline)
            self.baseline.append(name)
            self.baseline_changed_at = now
            if not any(self._is_leaving_state(n) for n in self.names):
                self.stable_baseline = list(self.baseline)
                self.transition_baselines = [list(self.baseline)]
            new_order = len(self.baseline)
            ev = self._event('합류', name,
                             f'편대 합류, {new_order}번 배치 (배터리 {bat_text})',
                             now, wall, battery, new_order, '확인 중')
            self.pending_joins.append(ev['seq'])

        self.reports[name] = {'report': dict(report), 'seen': now, 'wall': wall}
        self.prev_state[name] = state

        if state in ('LEAVING', 'CHARGING', 'RETURNING'):
            self._invalidate_pending_joins({name})

        if not any(self._is_leaving_state(n) for n in self.names):
            self.stable_baseline = list(self.baseline)
            self.transition_baselines = [list(self.baseline)]

        return True

    def _freshness(self, now):
        missing = []
        stale = []
        fresh = {}
        for name in self.names:
            entry = self.reports.get(name)
            if entry is None:
                missing.append(name)
                continue
            age = now - entry['seen']
            if age > self.stale_s:
                stale.append((name, age))
            else:
                fresh[name] = entry['report']
        return missing, stale, fresh

    def _update_comms_events(self, now, wall, missing, stale, fresh):
        offline = set(missing) | {name for name, _ in stale}
        for name in sorted(offline - self.comms_lost):
            self.comms_lost.add(name)
            if name in missing:
                detail = '보고 수신 없음 (통신 두절)'
            else:
                age = next(age for other, age in stale if other == name)
                detail = f'마지막 수신 {age:.1f}초 초과 (통신 두절)'
            self._event('통신 두절', name, detail, now, wall)
        for name in sorted(self.comms_lost & set(fresh)):
            self.comms_lost.discard(name)
            self._event('통신 회복', name, '보고 수신 재개', now, wall,
                        fresh[name]['battery_pct'], fresh[name]['order'])

    def _expected_for_baseline(self, baseline):
        return {
            name: {
                'order': baseline.index(name) + 1 if name in baseline else 0,
                'target': (baseline[baseline.index(name) - 1]
                           if name in baseline and baseline.index(name) > 0 else ''),
            }
            for name in self.names
        }

    def evaluate(self, now, wall=None):
        """현재 보고와 기준 순번을 비교해 판정 결과를 돌려준다."""
        missing, stale, fresh = self._freshness(now)
        self._update_comms_events(now, wall, missing, stale, fresh)
        exp = self._expected()

        details = {
            name: {
                'expected_order': exp[name]['order'],
                'expected_target': exp[name]['target'],
                'actual_order': None,
                'actual_target': None,
                'state': None,
                'age': None,
                'fresh': name in fresh,
            }
            for name in self.names
        }
        for name, rep in fresh.items():
            details[name].update({
                'actual_order': rep['order'],
                'actual_target': rep['target'],
                'state': rep['state'],
                'age': now - self.reports[name]['seen'],
            })

        if missing or stale:
            reasons = [f'{name}: 보고 없음' for name in missing]
            reasons += [f'{name}: 마지막 수신 {age:.1f}초 초과' for name, age in stale]
            result = {
                'verdict': 'UNKNOWN',
                'reason': '판정 불가 - ' + ', '.join(reasons),
                'baseline': list(self.baseline),
                'expected': exp,
                'details': details,
            }
            self.last_result = result
            return result

        undecided = [name for name in self.names if fresh[name]['order'] is None]
        if undecided:
            reason = ', '.join(
                f'{name}: 순번 미정(다른 로봇의 보고를 기다리는 중)' for name in undecided
            )
            result = {
                'verdict': 'UNKNOWN',
                'reason': reason,
                'baseline': list(self.baseline),
                'expected': exp,
                'details': details,
            }
            self.last_result = result
            return result

        leaving = [name for name in self.names if fresh[name]['state'] == 'LEAVING']
        baselines = self._active_baselines()

        current_mismatches = []
        for name in self.names:
            rep = fresh[name]
            e = exp[name]
            if rep['order'] != e['order']:
                current_mismatches.append(f'{name}: 기대 {e["order"]}번 / 실제 {rep["order"]}번')
            if rep['target'] != e['target']:
                want = e['target'] or '없음'
                got = rep['target'] or '없음'
                current_mismatches.append(f'{name}: 기대 추종 대상 {want} / 실제 {got}')

        def matches_any_baseline(name, rep):
            if rep['state'] == 'LEAVING' and rep['order'] == 0 and rep['target'] == '':
                return True
            for baseline in baselines:
                e = self._expected_for_baseline(baseline)
                if rep['order'] == e[name]['order'] and rep['target'] == e[name]['target']:
                    return True
            return False

        if leaving:
            relaxed_mismatches = []
            seen_orders = {}
            for name in self.names:
                rep = fresh[name]
                if rep['state'] != 'LEAVING' and rep['order'] >= 1:
                    if rep['order'] in seen_orders:
                        relaxed_mismatches.append(
                            f'{name}: {seen_orders[rep["order"]]}와 같은 순번 {rep["order"]}번 보고')
                    else:
                        seen_orders[rep['order']] = name
            for name in self.names:
                rep = fresh[name]
                if not matches_any_baseline(name, rep):
                    e = exp[name]
                    if rep['order'] != e['order']:
                        relaxed_mismatches.append(f'{name}: 기대 {e["order"]}번 / 실제 {rep["order"]}번')
                    if rep['target'] != e['target']:
                        want = e['target'] or '없음'
                        got = rep['target'] or '없음'
                        relaxed_mismatches.append(f'{name}: 기대 추종 대상 {want} / 실제 {got}')
                    if rep['order'] == e['order'] and rep['target'] == e['target']:
                        relaxed_mismatches.append(f'{name}: 허용 기준과 불일치')
            allowed = len(relaxed_mismatches) == 0
            mismatches = [] if allowed else relaxed_mismatches
        else:
            mismatches = current_mismatches
            allowed = False

        grace_active = (self.baseline_changed_at is not None
                        and now - self.baseline_changed_at <= self.grace_s)

        if not current_mismatches:
            verdict = 'PASS'
            reason = '모든 로봇의 보고 순번과 추종 대상이 기준과 일치합니다.'
        elif leaving and allowed:
            verdict = 'TRANSITION'
            reason = '이탈 진행 중: ' + ', '.join(current_mismatches)
        elif grace_active:
            verdict = 'TRANSITION'
            reason = '기준 순번 변경 유예 중: ' + ', '.join(current_mismatches)
        else:
            verdict = 'FAIL'
            reason = '순번 오류 - ' + ', '.join(mismatches)

        if verdict in ('PASS', 'FAIL') and self.pending_joins:
            for seq in self.pending_joins[:]:
                self.events[seq]['verdict'] = verdict
                self.pending_joins.remove(seq)

        result = {
            'verdict': verdict,
            'reason': reason,
            'baseline': list(self.baseline),
            'expected': exp,
            'details': details,
        }
        self.last_result = result
        return result

    def rebase(self, now, wall=None):
        """현재 보고된 order를 새 기준으로 삼는다. 중복이나 빈 번호면 거부한다."""
        missing, stale, fresh = self._freshness(now)
        n = len(self.names)
        if missing or stale:
            reason = ('기준 재설정 거부: 신선한 보고가 없는 로봇이 있습니다 ('
                      + ', '.join(missing + [name for name, _ in stale]) + ')')
            self._event('기준 재설정 거부', '', reason, now, wall, verdict='거부')
            return {'ok': False, 'reason': reason, 'baseline': list(self.baseline)}

        undecided = [name for name in self.names if fresh[name]['order'] is None]
        if undecided:
            reason = ('기준 재설정 거부: 순번이 미정인 로봇이 있습니다 ('
                      + ', '.join(undecided) + ')')
            self._event('기준 재설정 거부', '', reason, now, wall, verdict='거부')
            return {'ok': False, 'reason': reason, 'baseline': list(self.baseline)}

        orders = [fresh[name]['order'] for name in self.names]
        if sorted(orders) != list(range(1, n + 1)):
            reason = (f'기준 재설정 거부: 순번은 1~{n}번까지 중복 없이 연속이어야 합니다 '
                      f'(실제: ' + ', '.join(f'{name}={fresh[name]["order"]}' for name in self.names) + ')')
            self._event('기준 재설정 거부', '', reason, now, wall, verdict='거부')
            return {'ok': False, 'reason': reason, 'baseline': list(self.baseline)}

        self.previous_baseline = list(self.baseline)
        self.baseline = [name for _, name in sorted((fresh[name]['order'], name) for name in self.names)]
        self.baseline_changed_at = None
        self.stable_baseline = list(self.baseline)
        self.transition_baselines = [list(self.baseline)]
        self._invalidate_pending_joins(set(self.names))
        reason = '기준 재설정 적용: ' + ' -> '.join(self.baseline)
        self._event('기준 재설정', '', reason, now, wall, verdict='적용')
        return {'ok': True, 'reason': reason, 'baseline': list(self.baseline)}
