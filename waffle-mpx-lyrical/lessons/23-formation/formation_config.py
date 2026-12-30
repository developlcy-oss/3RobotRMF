"""편대 설정 로드/검증. ROS에 의존하지 않는다."""

import os
from pathlib import Path

import yaml

DOMAIN_MIN = 0
DOMAIN_MAX = 101
REQUIRED_TOP = ('robots', 'rmf_domain', 'peer_domain', 'target_gap_m', 'gap_tolerance_m',
                'min_safe_distance_m', 'leave_battery_pct', 'full_battery_pct',
                'manual_return_min_pct', 'battery_empty_v', 'battery_full_v', 'motor_cutoff_v')


def _err(message):
    raise ValueError(message)


def _is_int(value):
    return type(value) is int


def load(path):
    """YAML 설정을 읽어 검증된 dict를 돌려준다."""
    path = Path(path)
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError) as exc:
        _err(f'설정 파일을 읽을 수 없습니다 ({path}): {exc}')
    if not isinstance(data, dict):
        _err('설정 파일 형식이 올바르지 않습니다: 최상위는 매핑이어야 합니다.')

    robots = data.get('robots')
    if not isinstance(robots, dict) or not robots:
        _err('robots 설정이 비어 있거나 형식이 올바르지 않습니다.')

    seen_domains = {}
    for name, spec in robots.items():
        if not isinstance(name, str) or not name:
            _err(f'로봇 이름이 올바르지 않습니다: {name!r}')
        if not isinstance(spec, dict):
            _err(f'{name} 설정은 매핑이어야 합니다.')
        host = spec.get('host')
        if not isinstance(host, str) or not host.strip():
            _err(f'{name}의 host가 비어 있습니다.')
        domain = spec.get('domain')
        if not _is_int(domain) or not DOMAIN_MIN <= domain <= DOMAIN_MAX:
            _err(f'{name}의 domain이 0~101 범위의 정수가 아닙니다: {domain!r}')
        if domain in seen_domains:
            _err(f'로봇 도메인이 중복됩니다: {domain} ({seen_domains[domain]}, {name})')
        seen_domains[domain] = name

    rmf_domain = data.get('rmf_domain')
    if not _is_int(rmf_domain) or not DOMAIN_MIN <= rmf_domain <= DOMAIN_MAX:
        _err(f'rmf_domain이 0~101 범위의 정수가 아닙니다: {rmf_domain!r}')
    if rmf_domain in seen_domains:
        _err(f'rmf_domain({rmf_domain})이 로봇 도메인과 겹칩니다: {seen_domains[rmf_domain]}')

    peer_domain = data.get('peer_domain')
    if not _is_int(peer_domain) or not DOMAIN_MIN <= peer_domain <= DOMAIN_MAX:
        _err(f'peer_domain이 0~101 범위의 정수가 아닙니다: {peer_domain!r}')
    if peer_domain in seen_domains:
        _err(f'peer_domain({peer_domain})이 로봇 도메인과 겹칩니다: {seen_domains[peer_domain]}')
    if peer_domain == rmf_domain:
        _err(f'peer_domain({peer_domain})이 rmf_domain과 겹칩니다.')

    for key in REQUIRED_TOP:
        if key not in data:
            _err(f'필수 설정이 없습니다: {key}')

    # 숫자 설정 최소 검증
    for key in ('target_gap_m', 'gap_tolerance_m', 'min_safe_distance_m',
                'leave_battery_pct', 'full_battery_pct', 'manual_return_min_pct',
                'battery_empty_v', 'battery_full_v', 'motor_cutoff_v'):
        value = data[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            _err(f'{key} 값이 숫자가 아닙니다: {value!r}')

    return data


def select(config, names_or_none):
    """참가 로봇 이름 목록을 결정한다."""
    robots = config.get('robots', {})
    if names_or_none is None:
        raw = os.environ.get('ROBOTS')
        if raw is None or not raw.strip():
            names = list(robots.keys())
        else:
            names = raw.split()
    else:
        names = list(names_or_none)

    if not names:
        _err('참가 로봇 목록이 비어 있습니다.')
    seen = set()
    for name in names:
        if name not in robots:
            _err(f'설정에 없는 로봇 이름입니다: {name}')
        if name in seen:
            _err(f'로봇 이름이 중복되었습니다: {name}')
        seen.add(name)
    return names


def peers_for(config, names, self_name):
    """참가 로봇 중 자신을 뺀 (이름, host) 목록을 순서대로 돌려준다."""
    if self_name not in config.get('robots', {}):
        _err(f'설정에 없는 로봇 이름입니다: {self_name}')
    if self_name not in names:
        _err(f'자기 이름({self_name})이 참가 목록에 없습니다.')
    result = []
    for name in names:
        if name == self_name:
            continue
        result.append((name, config['robots'][name]['host']))
    return result


def _main(argv):
    if len(argv) < 3:
        _err('사용법: python3 formation_config.py <peers|domain> <이름> [--config 경로] [--names ...]')
    cmd = argv[1]
    name = argv[2]
    args = argv[3:]
    config_path = Path(__file__).resolve().parent / 'config' / 'formation.yaml'
    names_arg = None
    i = 0
    while i < len(args):
        if args[i] == '--config' and i + 1 < len(args):
            config_path = Path(args[i + 1])
            i += 2
        elif args[i] == '--names':
            i += 1
            names_arg = []
            while i < len(args) and not args[i].startswith('--'):
                names_arg.append(args[i])
                i += 1
        else:
            _err(f'알 수 없는 인자입니다: {args[i]}')
    cfg = load(config_path)
    names = select(cfg, names_arg)

    if cmd == 'peers':
        for peer_name, host in peers_for(cfg, names, name):
            print(f'{peer_name} {host}')
    elif cmd == 'domain':
        if name not in cfg['robots']:
            _err(f'설정에 없는 로봇 이름입니다: {name}')
        print(cfg['robots'][name]['domain'])
    else:
        _err(f'알 수 없는 명령입니다: {cmd}')


if __name__ == '__main__':
    import sys
    try:
        _main(sys.argv)
    except ValueError as exc:
        print(f'[Formation] 오류: {exc}', file=sys.stderr)
        raise SystemExit(1)
