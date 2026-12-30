"""로봇 없이 편대 Task 전체를 실행한다. Ctrl+C로 모두 끈다.

RMF 코어 + fleet.py(모의 주행) + 모의 Pi + state_node.py(실물과 같은 코드) + formation_task.py
도메인은 실물(59~62, 31, 90)과 겹치지 않게 71~74(로봇), 75(Pi 공유), 76(RMF)을 쓴다.

  python3 task_sim.py --monitor                    # 3대, waffle2가 이탈. http://127.0.0.1:3023 화면
  python3 task_sim.py --pct 33 90 90               # 선두(waffle1)가 이탈 (이탈 기준보다 조금 높게 준다)
  python3 task_sim.py --robots 4                   # 4대
  python3 task_sim.py --gazebo                     # 벽, 라이다, AMCL, 실물용 Nav2 설정까지 (화면은 --gui)
"""

import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import yaml

HERE = Path(__file__).resolve().parent
LESSON19 = HERE.parent / '19-open-rmf'
NAV2_YAML = HERE.parents[1] / 'turtlebot3_manipulation_bringup/config/nav2.yaml'
MAP = LESSON19 / 'maps/arena_1216_final.yaml'
GRAPH = LESSON19 / 'lab_arena.yaml'
NAV2_START_S = 120


def gazebo_world(folder, count):
    """19강 월드 생성기를 쓰되, 실물 배치 규칙대로 모두 +x를 보게 놓는다."""
    sys.path.insert(0, str(LESSON19))
    from gazebo_world import build_world
    path = build_world(folder, count, GRAPH, MAP)
    tree = ET.parse(path)
    for model in tree.getroot().iter('model'):
        if model.get('name').startswith('waffle'):
            pose = model.find('pose')
            pose.text = ' '.join(pose.text.split()[:3] + ['0', '0', '0'])
            model.find('plugin/odom_publish_frequency').text = '50'  # 실물 제어기와 같은 주기
    tree.write(path, encoding='unicode')
    return path


def nav2_params(source, folder, name):
    """real_rmf.bash와 같은 설정: 실물용 nav2.yaml에서 스캔 토픽을 걸러진 것으로 바꾼다.

    AMCL이 마지막 위치를 저장하는 파일도 로봇끼리 겹치지 않게 나눈다.
    """
    params = yaml.safe_load(source.read_text(encoding='utf-8'))
    params['amcl']['ros__parameters'].update(
        scan_topic='scan_filtered', saved_pose_filepath=str(folder / f'{name}_amcl_pose.yaml'))
    params['collision_monitor']['ros__parameters']['scan']['topic'] = 'scan_filtered'
    local_costmap = params['local_costmap']['local_costmap']['ros__parameters']
    local_costmap['voxel_layer']['scan']['topic'] = 'scan_filtered'
    global_costmap = params['global_costmap']['global_costmap']['ros__parameters']
    global_costmap['obstacle_layer']['scan']['topic'] = 'scan_filtered'
    path = folder / f'{name}_nav2.yaml'
    path.write_text(yaml.safe_dump(params, sort_keys=False), encoding='utf-8')
    return path


def options():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--robots', type=int, choices=(2, 3, 4), default=3)
    parser.add_argument('--pct', type=float, nargs='+', help='로봇별 시작 잔량(%%)')
    parser.add_argument('--drain', type=float, default=0.1, help='1초에 줄어드는 잔량(%%)')
    parser.add_argument('--swap-after', type=float, default=20.0, help='충전 위치에서 배터리 교체까지(초)')
    parser.add_argument('--first-domain', type=int, default=71, help='여기서부터 도메인 6개를 쓴다. 두 벌을 같이 돌릴 때만 바꾼다')
    parser.add_argument('--gazebo', action='store_true', help='Gazebo와 로봇별 Nav2로 주행')
    parser.add_argument('--gui', action='store_true', help='Gazebo 화면 표시')
    parser.add_argument('--nav2', type=Path, default=NAV2_YAML, help='시험할 Nav2 설정 (--gazebo)')
    parser.add_argument('--settings', type=Path, default=HERE / 'config/task.yaml', help='시험할 Task 설정')
    parser.add_argument('--monitor', action='store_true', help='편대 모니터(3023)도 실행')
    args = parser.parse_args()
    if 'ROS_DISTRO' not in os.environ:
        parser.error('먼저 source /opt/ros/lyrical/setup.bash 를 실행하세요.')
    if not args.pct:
        # waffle2만 이탈 기준보다 3% 높게 시작해서 한 바퀴 안에 이탈하게 한다.
        config = yaml.safe_load((HERE / 'config/formation.yaml').read_text(encoding='utf-8'))
        args.pct = [90.0, config['leave_battery_pct'] + 3.0, 90.0, 90.0][:args.robots]
    if len(args.pct) != args.robots:
        parser.error('--pct는 로봇 수만큼 적으세요.')
    return args


def main():
    args = options()
    names = [f'waffle{i + 1}' for i in range(args.robots)]
    domains = [args.first_domain + i for i in range(args.robots)]
    peer_domain, rmf_domain = args.first_domain + 4, args.first_domain + 5

    config = yaml.safe_load((HERE / 'config/formation.yaml').read_text(encoding='utf-8'))
    robots = {n: {'domain': d, 'host': 'localhost'} for n, d in zip(names, domains)}
    if yaml.safe_load(args.settings.read_text(encoding='utf-8'))['direction'] == 'cw':
        robots = dict(reversed(robots.items()))  # 반대로 돌면 번호가 큰 로봇이 앞에 선다
    config.update(peer_domain=peer_domain, rmf_domain=rmf_domain, robots=robots)
    logs = HERE / 'logs' / f'{"gazebo" if args.gazebo else "sim"}{args.first_domain}'
    logs.mkdir(parents=True, exist_ok=True)
    env = {k: v for k, v in os.environ.items() if k not in ('ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS', 'ROBOTS')}
    env.update(ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_DOMAIN_ID=str(rmf_domain), PYTHONUNBUFFERED='1',
               GZ_PARTITION=f'formation_{os.getpid()}', GZ_IP='127.0.0.1')
    fleet_args = [sys.executable, HERE / 'train_fleet.py', '--names', *names, '--graph', GRAPH]
    if args.gazebo:
        fleet_args += ['--mode', 'nav2', '--domains', *domains]
    else:
        fleet_args += ['--mode', 'mock']
    processes = []

    def launch(command, log=None, cwd=HERE, domain=rmf_domain):
        output = open(logs / log, 'w', encoding='utf-8') if log else None
        process = subprocess.Popen(
            [str(c) for c in command], cwd=cwd, env={**env, 'ROS_DOMAIN_ID': str(domain)},
            stdout=output, stderr=subprocess.STDOUT if output else None, start_new_session=True)
        processes.append(process)
        return process

    def stop(process, seconds=12):
        for number, wait in ((signal.SIGINT, seconds), (signal.SIGTERM, 3), (signal.SIGKILL, 3)):
            if process.poll() is not None:
                return
            os.killpg(process.pid, number)
            try:
                process.wait(timeout=wait)
            except subprocess.TimeoutExpired:
                pass

    def start_gazebo(folder):
        for old in [*logs.glob('truth_*.csv'), *logs.glob('nav2_*.log')]:
            old.unlink()  # 로봇 수를 줄여 다시 돌려도 이전 실행이 요약에 섞이지 않게 한다
        world = gazebo_world(folder, args.robots)
        no_screen = [] if args.gui else ['-s']
        launch(['gz', 'sim', '-r', *no_screen, world], 'gazebo.log')
        for name, domain in zip(names, domains):
            launch([sys.executable, 'gazebo_pi.py', '--name', name, '--names', *names,
                    '--truth', logs / f'truth_{name}.csv'], f'pi_{name}.log', domain=domain)
            launch([sys.executable, LESSON19 / 'scan_filter.py'], f'filter_{name}.log', domain=domain)
            launch(['ros2', 'launch', 'nav2_bringup', 'bringup_launch.py', f'map:={MAP}',
                    f'params_file:={nav2_params(args.nav2, folder, name)}', 'use_sim_time:=false',
                    'use_keepout_zones:=false', 'use_speed_zones:=false'], f'nav2_{name}.log', domain=domain)
        launch([sys.executable, 'initial_pose.py', '--graph', GRAPH, '--names', *names,
                '--domains', *domains], 'initial_pose.log', LESSON19)
        print('Nav2를 켜는 중입니다.', flush=True)
        end = time.monotonic() + NAV2_START_S
        # 주행 없이 위치와 Nav2만 확인한다. 준비가 되면 종료 코드 0으로 끝난다.
        while launch(fleet_args, 'check.log', LESSON19).wait() != 0:
            if time.monotonic() > end:
                raise SystemExit(f'Nav2가 준비되지 않았습니다. {logs}의 check.log와 nav2_*.log를 확인하세요.')

    def start_fleet():
        # RMF가 시작할 때 드물게 멈춘다(real_rmf.bash의 watch_ready와 같은 문제). 그때는 다시 켠다.
        command = [*fleet_args, '--enable-motion'] if args.gazebo else fleet_args
        ready_s = 45 if args.gazebo else 20  # nav2 모드는 로봇 위치를 두 번 확인하느라 더 걸린다
        for _ in range(3):
            fleet = launch(command, 'fleet.log', LESSON19)
            end = time.monotonic() + ready_s
            while time.monotonic() < end and fleet.poll() is None:
                time.sleep(0.5)
                if '\nREADY' in (logs / 'fleet.log').read_text(encoding='utf-8', errors='replace'):
                    return
            stop(fleet, 1)
        raise SystemExit(f'fleet.py가 READY가 되지 않았습니다. {logs / "fleet.log"}를 확인하세요.')

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / 'formation.yaml'
        path.write_text(yaml.safe_dump(config, sort_keys=False, allow_unicode=True), encoding='utf-8')
        try:
            if args.gazebo:
                start_gazebo(Path(folder))
            launch(['ros2', 'launch', LESSON19 / 'core.launch.py'], 'core.log', LESSON19)
            time.sleep(2)
            start_fleet()
            battery_only = ['--battery-only'] if args.gazebo else []  # Gazebo에서는 AMCL이 위치를 낸다
            launch([sys.executable, 'fake_pi.py', '--names', *names, '--domains', *domains, '--pct', *args.pct,
                    '--drain', args.drain, '--swap-after', args.swap_after, *battery_only], 'pi.log')
            for name, domain in zip(names, domains):
                launch([sys.executable, 'state_node.py', '--name', name, '--config', path, '--simulate-battery'],
                       f'state_{name}.log', domain=domain)
            if args.monitor:
                launch([sys.executable, 'monitor.py', '--demo', '--config', path, '--log-dir', logs], 'monitor.log')
                print('편대 모니터 http://127.0.0.1:3023', flush=True)
            task = launch([sys.executable, 'formation_task.py', 'run', '--config', path,
                           '--settings', args.settings.resolve(), '--log-dir', logs])
            deadline = time.monotonic() + 40
            while time.monotonic() < deadline and task.poll() is None:
                time.sleep(2)
                start = subprocess.run([sys.executable, 'formation_task.py', 'start'], cwd=HERE, env=env,
                                       capture_output=True)
                if start.returncode == 0:
                    break
            task.wait()
        except KeyboardInterrupt:
            pass
        finally:
            # 끄는 동안 Ctrl+C를 또 눌러도 정리를 끝까지 한다.
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
            print('모두 끄는 중입니다. 잠시 기다려 주세요.', flush=True)
            for process in reversed(processes):
                stop(process)


if __name__ == '__main__':
    main()
