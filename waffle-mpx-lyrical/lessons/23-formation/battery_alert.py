"""배터리 경고 판정 순수 로직. ROS에 의존하지 않는다."""

LEVEL_ORDER = {'critical': 0, 'low': 1, 'unknown': 2}


def battery_alerts(robots, config):
    """스냅샷 robots와 설정으로 경고 목록을 만든다."""
    empty = float(config['battery_empty_v'])
    full = float(config['battery_full_v'])
    cutoff_pct = (float(config['motor_cutoff_v']) - empty) / (full - empty) * 100
    leave = float(config['leave_battery_pct'])

    alerts = []
    for name, robot in robots.items():
        if not robot.get('fresh'):
            continue
        hub = robot['hub']
        pct = robot.get('battery_pct')
        state = robot.get('state')
        if state in (None, 'CHARGING'):
            continue
        if pct is None:
            alerts.append({
                'level': 'unknown',
                'name': hub,
                'text': f'{hub} 배터리 측정값 없음',
            })
            continue
        if pct <= cutoff_pct:
            alerts.append({
                'level': 'critical',
                'name': hub,
                'text': f'{hub} {pct:.1f}%: 모터 전원이 꺼질 수 있습니다',
            })
        elif pct <= leave and state == 'FORMATION':
            alerts.append({
                'level': 'low',
                'name': hub,
                'text': f'{hub} {pct:.1f}%: 이탈 기준 {leave:g}% 이하인데 아직 편대에 있습니다',
            })
    alerts.sort(key=lambda a: LEVEL_ORDER[a['level']])
    return alerts
