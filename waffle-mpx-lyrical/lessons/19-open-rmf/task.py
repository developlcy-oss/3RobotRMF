"""Send patrol/cancel requests through the Open-RMF task API (RMF domain only)."""

import argparse
import json
import math
from pathlib import Path
import time
import uuid

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rmf_fleet_msgs.msg import FleetState
from rmf_task_msgs.msg import ApiRequest, ApiResponse
import yaml

ROBOTS = [f'waffle{i}' for i in range(1, 5)]
PLACES = [f'{point}{i}' for i in range(1, 5) for point in ('home', 'goal', 'room')]


def patrol(places, robot=None):
    now = time.time_ns() // 1_000_000
    request = {
        'type': 'dispatch_task_request',
        'request': {
            'unix_millis_request_time': now,
            'unix_millis_earliest_start_time': now,
            'requester': 'waffle_lesson19',
            'category': 'patrol',
            'description': {'places': places, 'rounds': 1},
        },
    }
    if robot:
        request.update(type='robot_task_request', fleet='waffle', robot=robot)
    return request


def rotation(args, positions):
    """Each robot to the room `steps` away around the ring home1 -> home2 -> home3 -> home4 (cw)."""
    vertices = yaml.safe_load(args.graph.read_text())['levels']['L1']['vertices']
    homes = {v[2]['name']: (float(v[0]), float(v[1])) for v in vertices}
    ring = [homes[f'home{i}'] for i in range(1, 5)]
    step = args.steps if args.direction == 'cw' else -args.steps
    now, targets = {}, {}
    for name, xy in sorted(positions.items()):
        i = min(range(4), key=lambda k: math.dist(xy, ring[k]))
        if math.dist(xy, ring[i]) > 0.5:
            raise SystemExit(f'No requests sent. {name} is not at a start spot (nearest home{i+1}). Send it home first.')
        now[name], targets[name] = i, (i + step) % 4
    if len(set(now.values())) != len(now):
        raise SystemExit('No requests sent. Two robots stand at the same start spot.')
    for name in sorted(targets):
        print(f'{name}: home{now[name]+1} -> home{targets[name]+1}')
    return [patrol([f'home{targets[name]+1}'], name) for name in sorted(targets)]


def send(node, args):
    qos = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(ApiRequest, '/task_api_requests', qos)
    responses = {}
    active = set()

    def received(msg):
        responses[msg.request_id] = json.loads(msg.json_msg)

    positions = {}

    def fleet(msg):
        if msg.name == 'waffle':
            active.clear()
            active.update(r.name for r in msg.robots)
            positions.clear()
            positions.update((r.name, (r.location.x, r.location.y)) for r in msg.robots)

    node.create_subscription(ApiResponse, '/task_api_responses', received, qos)
    node.create_subscription(FleetState, '/fleet_states', fleet, 10)
    end = time.monotonic() + 6
    while not pub.get_subscription_count() or (args.action != 'cancel' and not active):
        if time.monotonic() > end:
            raise SystemExit('Check ROS_DOMAIN_ID and wait for READY in fleet.py')
        rclpy.spin_once(node, timeout_sec=0.1)

    if args.action == 'cross':
        requests = [patrol([f'home{i}', f'goal{i}'], f'waffle{i}')
                    for i in range(1, args.robots + 1)]
    elif args.action == 'home':
        requests = [patrol([f'home{i}'], f'waffle{i}') for i in range(1, args.robots + 1)]
    elif args.action == 'workload':
        # Hold demand constant while changing the number of available robots.
        requests = [patrol([f'goal{i}']) for i in range(1, 5)]
    elif args.action == 'patrol':
        requests = [patrol(args.places, args.robot)]
    elif args.action == 'rotate':
        requests = rotation(args, positions)
    else:
        requests = [{'type': 'cancel_task_request', 'task_id': args.task_id}]

    missing = {req['robot'] for req in requests if 'robot' in req} - active
    if missing:
        raise SystemExit(f'No requests sent. Inactive: {sorted(missing)}')

    for req in requests:
        key = 'lesson19_' + uuid.uuid4().hex
        pub.publish(ApiRequest(request_id=key, json_msg=json.dumps(req)))
        end = time.monotonic() + 10
        while key not in responses:
            if time.monotonic() > end:
                raise SystemExit(f'{key}: no response. Check task status before retrying.')
            rclpy.spin_once(node, timeout_sec=0.1)
        response = responses[key]
        if not response.get('success'):
            raise SystemExit(json.dumps(response, ensure_ascii=False))
        state = response.get('state', {})
        task = state.get('booking', {}).get('id', req.get('task_id', key))
        print(req['type'], req.get('robot', ''), task, state.get('status', 'accepted'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='action', required=True)
    commands.add_parser('cross').add_argument('robots', type=int, choices=range(1, 5))
    commands.add_parser('home').add_argument('robots', type=int, choices=range(1, 5))
    commands.add_parser('workload', help='dispatch the same four tasks for any fleet size')
    patrol_parser = commands.add_parser('patrol')
    patrol_parser.add_argument('places', nargs='+', choices=PLACES)
    patrol_parser.add_argument('--robot', choices=ROBOTS)
    rotate = commands.add_parser('rotate', help='arena: every robot moves N rooms around the ring')
    rotate.add_argument('direction', choices=('cw', 'ccw'), help='cw: home1 -> home2 -> home3 -> home4')
    rotate.add_argument('--steps', type=int, choices=range(1, 5), default=1)
    rotate.add_argument('--graph', type=Path, default=Path('lab_arena.yaml'))
    commands.add_parser('cancel').add_argument('task_id')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('waffle_request_' + uuid.uuid4().hex[:8])
    try:
        send(node, args)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
