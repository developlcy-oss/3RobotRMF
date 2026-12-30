"""23강 시연 순서를 시뮬에서 돌리는 뼈대: 배터리 모의 입력 + 기체별 위치·간격·배터리 기록.

편대·이탈·복귀 판단은 상화 Task 로직 몫이고, 여기는 그 로직이 반응할 입력을 넣고 결과를 기록만 한다.
  python3 formation_sim/scenario.py record                 # runs/<시각>.csv 에 기록 (Ctrl-C 종료)
  python3 formation_sim/scenario.py battery waffle2 25     # 2호기 잔량 강제 → 이탈 유도 (모의 입력)
"""
import csv
import math
import os
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32

HERE = Path(__file__).parent
# Formation order = ROBOTS order (as in lessons/23-formation); settings are in lessons/23-formation/config/formation.yaml.
ORDER = os.environ.get('ROBOTS', 'waffle1 waffle2 waffle3').split()
DOMAIN = {f'waffle{n}': 70 + n for n in range(1, 5)}  # rmf_real_env.bash SIM=1 표와 같음


def node_in(name):
    """로봇마다 도메인이 달라서(2번 구조) 도메인별 Context 하나씩."""
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=DOMAIN[name])
    node = rclpy.create_node(f'scenario_{name}', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    return node, executor


def battery(name, level):
    node, _ = node_in(name)
    pub = node.create_publisher(Float32, '/battery_set', 10)
    time.sleep(1.0)  # discovery
    pub.publish(Float32(data=float(level)))
    print(f'{name} battery ← {level} % (모의 입력)')


def record():
    state = {}
    robots = []
    for name in ORDER:
        node, executor = node_in(name)
        s = state[name] = {'x': math.nan, 'y': math.nan, 'pct': math.nan}
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 lambda m, s=s: s.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y), 10)
        node.create_subscription(BatteryState, '/battery_state', lambda m, s=s: s.update(pct=m.percentage*100), 10)
        robots.append(executor)
    order = ORDER
    out = HERE.parent / 'lessons/19-open-rmf/runs' / time.strftime('formation_%m%d_%H%M%S.csv')
    out.parent.mkdir(exist_ok=True)
    with out.open('w', newline='', buffering=1) as f:
        rows = csv.writer(f)
        rows.writerow(['t'] + [f'{n}_{k}' for n in order for k in ('x', 'y', 'pct')]
                      + [f'gap_{a}_{b}' for a, b in zip(order, order[1:])])
        start = time.time()
        try:
            while True:
                for executor in robots:
                    executor.spin_once(timeout_sec=0.02)
                # shortcut: 간격은 고정 순서 인접쌍 직선거리, 이탈 중 추종 대상 변경(PDF ②)은 Task 로직 연결 후 반영
                gaps = [math.dist((state[a]['x'], state[a]['y']), (state[b]['x'], state[b]['y']))
                        for a, b in zip(order, order[1:])]
                rows.writerow([f'{time.time()-start:.2f}'] + [f'{state[n][k]:.3f}' for n in order for k in ('x', 'y', 'pct')]
                              + [f'{g:.3f}' for g in gaps])
                time.sleep(0.2)
        except KeyboardInterrupt:
            print(f'기록 저장: {out}')


if __name__ == '__main__':
    if sys.argv[1:2] == ['battery']:
        battery(sys.argv[2], sys.argv[3])
    elif sys.argv[1:2] == ['record']:
        record()
    else:
        sys.exit(__doc__)
