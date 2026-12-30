"""편대 관제 핵심: 연결 확인 후 Open-RMF task API로만 이동을 요청한다."""

import math
import threading
from collections import deque

PLACES = ([f'home{i}' for i in range(1, 5)]
          + [f'goal{i}' for i in range(1, 5)])
DONE = frozenset(('completed', 'canceled', 'cancelled', 'killed', 'failed', 'skipped'))
CHECKS = (
    ('pi', '상태 수신'),
    ('battery', '배터리'),
    ('position', '위치'),
    ('home', '출발 위치'),
    ('nav2', 'Nav2'),
    ('rmf', 'Open-RMF'),
)
REQUIRED = frozenset(('pi', 'battery', 'position', 'nav2', 'rmf'))


def ACTIVE(status):
    return bool(status) and str(status).lower() not in DONE


def hub(name):
    digits = ''.join(ch for ch in str(name) if ch.isdigit())
    return f'{digits}호기' if digits else str(name)


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class ControlCore:
    def __init__(self, names, homes, bounds, transport, simulated, leave_pct=30.0):
        self.lock = threading.RLock()
        self.names = list(names)
        self.transport = transport
        self.simulated = bool(simulated)
        self.leave_pct = float(leave_pct)
        self.bounds = tuple(float(v) for v in bounds)
        self.now = 0.0
        self.fleet_seen = None
        self.tasks = {}
        self.requests = {}
        self.history = []
        self.stop = {'locked': False, 'state': '', 'message': '', 'since': None,
                     'canceled': {}, 'warned': False}
        self.home_of = {name: self._home_place(name) for name in self.names}

        if isinstance(homes, dict) and 'homes' in homes and 'goals' in homes:
            source = dict(homes['homes'])
            source.update(homes['goals'])
        else:
            source = dict(homes)
        self.places = {}
        for key, xy in source.items():
            place = key if key in PLACES else (self.home_of.get(key) or '')
            if place in PLACES and xy is not None:
                self.places[place] = (float(xy[0]), float(xy[1]))
        self.r = {name: self._entry() for name in self.names}

    @staticmethod
    def _home_place(name):
        digits = ''.join(ch for ch in str(name) if ch.isdigit())
        return f'home{digits}' if digits else ''

    @staticmethod
    def _entry():
        return dict(report=None, seen=None, nav2_ok=None, nav2_seen=None,
                    fleet=None, fleet_seen=None, task_id='', task_status='',
                    goal='', pending=None, unconfirmed=False, idle_since=None,
                    track=deque())

    def _log(self, now, text, ok):
        self.history.append({'time_s': round(float(now), 2), 'text': text, 'ok': bool(ok)})
        if len(self.history) > 30:
            del self.history[:-30]

    def _rmf_connected(self, now):
        return self.fleet_seen is not None and now - self.fleet_seen <= 3.0

    def _swapping(self, name):
        e = self.r[name]
        rep = e['report'] or {}
        if rep.get('state') != 'CHARGING':
            return False
        xy = self._report_xy(rep)
        home = self.places.get(self.home_of[name])
        return xy is not None and home is not None and _dist(xy, home) <= 0.35

    @staticmethod
    def _report_xy(rep):
        if not isinstance(rep, dict):
            return None
        x, y = rep.get('x'), rep.get('y')
        if x is None or y is None:
            return None
        try:
            return float(x), float(y)
        except (TypeError, ValueError):
            return None

    def _active_tasks(self):
        active = {}
        for name in self.names:
            e = self.r[name]
            fleet_id = str((e['fleet'] or {}).get('task_id') or '')
            candidates = [fleet_id] if fleet_id else []
            candidates += [tid for tid, t in self.tasks.items() if t['robot'] == name]
            for tid in candidates:
                status = self.tasks.get(tid, {}).get('status',
                                                     'underway' if tid == fleet_id else '')
                if ACTIVE(status):
                    active[name] = tid
                    break
        return active

    def _steady(self, name, now):
        samples = [s for s in self.r[name]['track'] if s[0] >= now - 2.4]
        if len(samples) < 2 or now - samples[0][0] < 1.9:
            return False
        last = samples[-1]
        return all(_dist((s[1], s[2]), (last[1], last[2])) <= 0.02 for s in samples)

    def _moved(self, name, now):
        # fleet.py의 /fleet_states mode는 주행 중에도 IDLE이라 위치 변화로 판단한다.
        samples = [s for s in self.r[name]['track'] if s[0] >= now - 1.5]
        return any(_dist((s[1], s[2]), (samples[-1][1], samples[-1][2])) > 0.05 for s in samples)

    def _checks(self, name, now, leave_pct=None):
        e = self.r[name]
        rep = e['report'] or {}
        x, y = rep.get('x'), rep.get('y')
        xy = self._report_xy(rep)
        limit = self.leave_pct if leave_pct is None else float(leave_pct)
        swapping = self._swapping(name)
        out = []

        if swapping:
            pi_ok, pi_detail = None, '배터리 교체 중'
        elif e['seen'] is not None and now - e['seen'] <= 2.0:
            pi_ok, pi_detail = True, '수신됨'
        else:
            pi_ok, pi_detail = False, '상태 수신 끊김'
        out.append({'key': 'pi', 'label': '상태 수신', 'ok': pi_ok, 'detail': pi_detail})

        bat = rep.get('battery_pct')
        if bat is None:
            b_ok, b_detail = False, '배터리 값 없음'
        elif float(bat) <= limit:
            b_ok, b_detail = False, f'배터리 {float(bat):.1f} % (기준 {limit:.0f} % 이하)'
        else:
            b_ok, b_detail = True, f'배터리 {float(bat):.1f} %'
        out.append({'key': 'battery', 'label': '배터리', 'ok': b_ok, 'detail': b_detail})

        if xy is None:
            p_ok, p_detail = False, '위치 값 없음'
        elif (self.bounds[0] <= xy[0] <= self.bounds[2]
              and self.bounds[1] <= xy[1] <= self.bounds[3]):
            p_ok, p_detail = True, '맵 안'
        else:
            p_ok, p_detail = False, '맵 밖'
        out.append({'key': 'position', 'label': '위치', 'ok': p_ok, 'detail': p_detail})

        home = self.places.get(self.home_of[name])
        if xy is None or home is None:
            h_ok, h_detail = None, '출발 위치 확인 불가'
        else:
            d = _dist(xy, home)
            if d <= 0.35:
                h_ok, h_detail = True, '출발 위치'
            else:
                h_ok, h_detail = None, f'출발 위치에서 {d:.2f} m'
        out.append({'key': 'home', 'label': '출발 위치', 'ok': h_ok, 'detail': h_detail})

        if self.simulated:
            n_ok, n_detail = None, '모의라 확인 제외'
        elif (e['nav2_seen'] is not None and now - e['nav2_seen'] <= 3.0
              and e['nav2_ok'] is not None):
            n_ok = bool(e['nav2_ok'])
            n_detail = '확인됨' if n_ok else 'Nav2 확인 실패'
        else:
            n_ok, n_detail = False, 'Nav2 확인 없음'
        out.append({'key': 'nav2', 'label': 'Nav2', 'ok': n_ok, 'detail': n_detail})

        fleet = e['fleet'] or {}
        fx, fy = fleet.get('x'), fleet.get('y')
        if (self._rmf_connected(now) and e['fleet_seen'] is not None
                and now - e['fleet_seen'] <= 3.0):
            if (xy is not None and fx is not None and fy is not None
                    and _dist(xy, (float(fx), float(fy))) > 0.5):
                r_ok = False
                r_detail = f'RMF 위치 차이 {_dist(xy, (float(fx), float(fy))):.2f} m'
            else:
                r_ok, r_detail = True, '등록됨'
        else:
            r_ok, r_detail = False, 'Open-RMF에 등록 안 됨'
        out.append({'key': 'rmf', 'label': 'Open-RMF', 'ok': r_ok, 'detail': r_detail})
        return out

    def _required_ok(self, checks):
        return all(c['ok'] is True for c in checks if c['key'] in REQUIRED
                   and not (self.simulated and c['key'] == 'nav2'))

    def _is_ready(self, name, now):
        if self._swapping(name):
            return False
        return self._required_ok(self._checks(name, now))

    def observe_report(self, name, report, now):
        with self.lock:
            self.now = now
            if name not in self.r:
                return
            e = self.r[name]
            e['report'] = dict(report)
            e['seen'] = now
            xy = self._report_xy(report)
            if xy is not None:
                e['track'].append((now, xy[0], xy[1]))
                while e['track'] and e['track'][0][0] < now - 3.0:
                    e['track'].popleft()

    def observe_nav2(self, name, ok, now):
        with self.lock:
            self.now = now
            if name in self.r:
                self.r[name]['nav2_ok'] = bool(ok)
                self.r[name]['nav2_seen'] = now

    def observe_fleet(self, robots, now):
        with self.lock:
            self.now = now
            self.fleet_seen = now
            for name, e in self.r.items():
                info = robots.get(name)
                if info is None:
                    continue
                e['fleet'] = dict(info)
                e['fleet_seen'] = now

    def observe_task(self, robot, task_id, status, now):
        with self.lock:
            self.now = now
            if robot not in self.r or not task_id:
                return
            e = self.r[robot]
            rec = self.tasks.setdefault(task_id, {'robot': robot, 'status': '', 'goal': ''})
            rec['robot'] = robot
            rec['status'] = str(status)
            if not e['task_id'] or e['task_id'] == task_id:
                e['task_id'] = task_id
                e['task_status'] = str(status)

    def on_response(self, request_id, success, task_id, status, detail, now):
        with self.lock:
            self.now = now
            req = self.requests.get(request_id)
            if req is None or req['done']:
                return
            req['done'] = True
            e = self.r.get(req['robot'])
            if e is not None and e['pending'] == request_id:
                e['pending'] = None
            label = '이동' if req['kind'] == 'move' else '취소'
            text = f'{label} 응답: {"성공" if success else "실패"}'
            if not success and detail:
                text += f' ({str(detail)[:80]})'
            self._log(now, text, bool(success))
            if success and req['kind'] == 'move' and e is not None:
                tid = str(task_id or '')
                st = self.tasks.get(tid, {}).get('status') or str(status or 'queued')
                if tid:
                    self.tasks[tid] = {'robot': req['robot'], 'status': st, 'goal': req['place']}
                    e['task_id'] = tid
                    e['task_status'] = st
                    e['goal'] = req['place']
                if not ACTIVE(st):
                    e['goal'] = ''
            if self.stop['locked']:
                self._cancel_active(now)

    def _cancel_active(self, now):
        for name, tid in self._active_tasks().items():
            last = self.stop['canceled'].get(tid)
            if last is not None and now - last < 2.0:
                continue
            self.stop['canceled'][tid] = now
            try:
                rid = self.transport.cancel(tid)
            except Exception as exc:
                self._log(now, f'{hub(name)} 작업 취소 요청 실패: {exc}', False)
                continue
            self.requests[rid] = dict(kind='cancel', robot=name, place='',
                                      task_id=tid, sent=now, done=False)
            self._log(now, f'{hub(name)} 작업 취소 요청', True)

    def _send(self, kind, robot, place, now, payload=None):
        try:
            rid = self.transport.move(robot, place) if kind == 'move' else self.transport.cancel(payload)
        except Exception as exc:
            self._log(now, f'{kind} 요청 실패: {exc}', False)
            return None
        self.requests[rid] = dict(kind=kind, robot=robot, place=place,
                                  task_id=payload or '', sent=now, done=False)
        return rid

    def checks(self, name, now, leave_pct=None):
        with self.lock:
            self.now = now
            return self._checks(name, now, leave_pct)

    def ready(self, name):
        with self.lock:
            return self._is_ready(name, self.now)

    def blockers(self, now):
        with self.lock:
            self.now = now
            out = []
            for name in self.names:
                if self._swapping(name):
                    continue
                for c in self._checks(name, now):
                    if (c['key'] == 'home' or c['ok'] is True
                            or (self.simulated and c['key'] == 'nav2')):
                        continue
                    out.append(f'{hub(name)}: {c["label"]} - {c["detail"]}')
            return out

    def all_ready(self, now):
        with self.lock:
            self.now = now
            return not self.blockers(now)

    def move(self, robot, place, now):
        with self.lock:
            self.now = now
            return self._move(robot, place, now)

    def _move(self, robot, place, now):
        def refuse(reason):
            self._log(now, f'{hub(robot)} -> {place} 거절: {reason}', False)
            return False, reason

        if self.stop['locked']:
            return refuse('정지 잠금 중입니다. 먼저 정지를 해제하세요.')
        if robot not in self.r:
            return False, '알 수 없는 로봇입니다.'
        if place not in PLACES:
            return False, '알 수 없는 장소입니다.'
        if not self.all_ready(now):
            return refuse('연결 또는 상태 확인이 끝나지 않았습니다: ' + ', '.join(self.blockers(now)))
        if self._swapping(robot):
            return refuse(f'{hub(robot)}는 배터리 교체 중이어서 이동 명령을 보낼 수 없습니다.')

        e = self.r[robot]
        active = self._active_tasks()
        for n in self.names:
            if self.r[n]['pending'] is not None and n not in active:
                active[n] = self.r[n]['pending']
        if e['unconfirmed']:
            return refuse(f'{hub(robot)}의 이전 이동이 확인 안 됨 상태입니다. '
                          'RMF에서 작업이 없음이 5초 이어질 때까지 기다리세요.')
        if active.get(robot):
            return refuse(f'{hub(robot)}에 진행 중인 작업이나 응답 대기 요청이 있습니다.')

        if place.startswith('home') and place != self.home_of[robot]:
            return refuse(f'{place}는 {hub(place)}의 출발 위치입니다. homeN은 waffleN만 사용합니다.')

        returning_home = place == self.home_of[robot]
        anyone_moving = bool(active) or any(self._moved(n, now) for n in self.names)
        allow_outside = returning_home and not anyone_moving
        target = self.places.get(place)
        for other in self.names:
            if other == robot:
                continue
            oe = self.r[other]
            opos = self._report_xy(oe['report'])
            ohome = self.places.get(self.home_of[other])
            if (not allow_outside and opos is not None and ohome is not None
                    and _dist(opos, ohome) > 0.35 and not active.get(other)):
                return refuse(f'{hub(other)}가 출발 위치가 아닌 곳에 서 있습니다. '
                              '먼저 출발 위치로 보내세요.')
            if target is not None and opos is not None and _dist(opos, target) <= 0.5:
                return refuse(f'{hub(other)}가 목적지 {place} 근처에 있습니다.')
            og = ((oe['goal'] or self.tasks.get(active.get(other), {}).get('goal', ''))
                  if active.get(other) else '')
            if og == place:
                return refuse(f'{hub(other)}가 {place}로 이동 중입니다.')
            if active.get(other) and str(og).startswith('goal'):
                return refuse(f'{hub(other)}가 goal로 가는 중입니다.')
            if place.startswith('goal') and (active.get(other) or self._moved(other, now)):
                return refuse(f'{hub(other)}가 움직이는 중이라 goal로 보낼 수 없습니다.')

        rid = self._send('move', robot, place, now)
        if rid is None:
            return False, '이동 요청을 보내지 못했습니다.'
        e['pending'] = rid
        e['goal'] = place
        self._log(now, f'{hub(robot)} -> {place} 이동 요청', True)
        return True, f'{hub(robot)}를 {place}로 보내는 요청을 했습니다.'

    def cancel(self, task_id, now):
        with self.lock:
            self.now = now
            if not self._rmf_connected(now):
                self._log(now, f'작업 {task_id} 취소 거절: Open-RMF 연결 없음', False)
                return False, 'Open-RMF 연결이 없습니다.'
            known = task_id in self.tasks or any(
                (e['fleet'] or {}).get('task_id') == task_id or e['task_id'] == task_id
                for e in self.r.values())
            if not known:
                self._log(now, f'작업 {task_id} 취소 거절: 알 수 없는 작업', False)
                return False, f'알 수 없는 작업입니다: {task_id}'
            owner = self.tasks.get(task_id, {}).get('robot') or next(
                n for n in self.names if task_id in (
                    self.r[n]['task_id'], (self.r[n]['fleet'] or {}).get('task_id')))
            rid = self._send('cancel', owner, '', now, task_id)
            if rid is None:
                return False, '취소 요청을 보내지 못했습니다.'
            self._log(now, f'{hub(owner)} 작업 취소 요청', True)
            return True, f'{hub(owner)} 작업 취소를 요청했습니다.'

    def stop_all(self, now):
        with self.lock:
            self.now = now
            self.stop['locked'] = True
            if self.stop['state'] not in ('requested', 'unconfirmed'):
                self.stop['state'] = 'requested'
                self.stop['message'] = '정지 요청을 보냈습니다.'
                self.stop['since'] = now
                self.stop['warned'] = False
                self._log(now, '전체 정지 요청', True)
            self._cancel_active(now)
            self._update_stop(now)
            return True, self.stop['message']

    def _update_stop(self, now):
        active = self._active_tasks()
        receiving = [n for n in self.names if self.r[n]['seen'] is not None
                     and now - self.r[n]['seen'] <= 2.0]
        disconnected = [n for n in self.names if n not in receiving
                        and not self._swapping(n)]
        steady = all(self._steady(n, now) for n in receiving)
        waiting = any(self.r[n]['pending'] is not None for n in self.names)
        if (self._rmf_connected(now) and not active and not waiting
                and receiving and not disconnected and steady):
            self.stop['state'] = 'confirmed'
            self.stop['message'] = '정지가 확인되었습니다.'
        elif now - self.stop['since'] >= 10.0:
            self.stop['state'] = 'unconfirmed'
            self.stop['message'] = '정지가 확인되지 않았습니다. 현장에서 비상정지하세요.'
            if not self.stop['warned']:
                self.stop['warned'] = True
                self._log(now, self.stop['message'], False)
        else:
            self.stop['state'] = 'requested'
            self.stop['message'] = '정지 요청을 보냈습니다.'

    def release_stop(self, now):
        with self.lock:
            self.now = now
            if self.stop['state'] != 'confirmed':
                return False, '정지가 확인되기 전에는 잠금을 해제할 수 없습니다.'
            self.stop['locked'] = False
            self.stop['state'] = ''
            self.stop['message'] = ''
            self.stop['canceled'].clear()
            self._log(now, '정지 잠금 해제', True)
            return True, '정지 잠금을 해제했습니다.'

    def tick(self, now):
        with self.lock:
            self.now = now
            for rid, req in self.requests.items():
                if req['done'] or req.get('timed_out'):
                    continue
                if now - req['sent'] <= 10.0:
                    continue
                e = self.r.get(req['robot'])
                if req['kind'] == 'move' and e is not None and e['pending'] == rid:
                    req['timed_out'] = True
                    e['unconfirmed'] = True
                    e['unconfirmed_at'] = now
                    e['idle_since'] = now
                    self._log(now, f'{hub(req["robot"])}: 이동 확인 안 됨', False)
                else:
                    req['done'] = True
                    self._log(now, '취소 확인 안 됨', False)
            active = self._active_tasks()
            for name, e in self.r.items():
                if active.get(name):
                    e['idle_since'] = None
                elif e['idle_since'] is None:
                    e['idle_since'] = now
                if (e['unconfirmed'] and e['idle_since'] is not None
                        and now - e['idle_since'] >= 5.0):
                    e['unconfirmed'] = False
                    if e['pending'] is not None:
                        self.requests[e['pending']]['done'] = True
                        e['pending'] = None
                    self._log(now, f'{hub(name)}: RMF 작업 없음 5초, 재이동 가능', True)
            if self.stop['locked']:
                self._cancel_active(now)
                self._update_stop(now)
            return self._status(now)

    def status(self, now):
        with self.lock:
            self.now = now
            return self._status(now)

    def _status(self, now):
        if self._rmf_connected(now):
            rmf = {'ok': True, 'detail': '연결됨'}
        else:
            rmf = {'ok': False,
                   'detail': '수신 없음' if self.fleet_seen is None else '수신 끊김'}
        active = self._active_tasks()
        robots = {}
        for name in self.names:
            e = self.r[name]
            checks = self._checks(name, now)
            swapping = self._swapping(name)
            tid = active.get(name) or e['task_id']
            robots[name] = {
                'checks': checks,
                'ready': not swapping and self._required_ok(checks),
                'swapping': swapping,
                'task_id': tid,
                'task_status': self.tasks.get(tid, {}).get('status') or e['task_status'],
                'goal': e['goal'] if (active.get(name) or e['pending']) else '',
                'moving': bool(active.get(name)) or self._moved(name, now),
            }
        return {
            'simulated': self.simulated,
            'rmf': rmf,
            'robots': robots,
            'all_ready': not self.blockers(now),
            'blockers': self.blockers(now),
            'stop': {'state': self.stop['state'], 'message': self.stop['message']},
            'history': [dict(item) for item in self.history],
        }
