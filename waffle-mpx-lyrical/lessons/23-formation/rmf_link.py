"""Open-RMF task API 링크: 독립 ROS Context/Node/Executor로 요청과 상태를 주고받는다."""

from __future__ import annotations

import json
import threading
import time
import uuid

from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rmf_fleet_msgs.msg import FleetState
from rmf_task_msgs.msg import ApiRequest, ApiResponse
from std_msgs.msg import String

QOS_API = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
QOS_FLEET = 10
QOS_TASK_STATE = 100


class RmfLink:
    def __init__(self, core, domain, names):
        self.core = core
        self.names = list(names)
        self.sent = {}
        self.context = Context()
        self.context.init(args=[], domain_id=domain)
        self.node = Node(f'formation_rmf_link_{uuid.uuid4().hex[:8]}', context=self.context)
        self.pub = self.node.create_publisher(ApiRequest, '/task_api_requests', QOS_API)
        self.node.create_subscription(ApiResponse, '/task_api_responses', self._response, QOS_API)
        self.node.create_subscription(FleetState, '/fleet_states', self._fleet, QOS_FLEET)
        self.node.create_subscription(String, '/task_state_update', self._task_state, QOS_TASK_STATE)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        if core is not None and getattr(core, 'transport', None) is None:
            core.transport = self

    def _publish(self, kind, payload, robot='', place=''):
        rid = 'formation_' + uuid.uuid4().hex
        self.sent[rid] = {'kind': kind, 'robot': robot, 'place': place}
        self.pub.publish(ApiRequest(request_id=rid, json_msg=json.dumps(payload)))
        return rid

    def move(self, robot, place):
        now = time.time_ns() // 1_000_000
        payload = {
            'type': 'robot_task_request',
            'request': {
                'unix_millis_request_time': now,
                'unix_millis_earliest_start_time': now,
                'requester': 'formation_monitor',
                'category': 'patrol',
                'description': {'places': [place], 'rounds': 1},
            },
            'fleet': 'waffle',
            'robot': robot,
        }
        return self._publish('move', payload, robot, place)

    def cancel(self, task_id):
        return self._publish('cancel', {'type': 'cancel_task_request', 'task_id': task_id})

    def _response(self, msg):
        if msg.request_id not in self.sent:
            return
        try:
            data = json.loads(msg.json_msg)
        except (TypeError, ValueError):
            return
        state = data.get('state') or {}
        task_id = str((state.get('booking') or {}).get('id') or
                      self.sent[msg.request_id].get('task_id') or '')
        status = str(state.get('status') or '')
        self.core.on_response(msg.request_id, bool(data.get('success')),
                              task_id, status, str(msg.json_msg), time.monotonic())

    def _fleet(self, msg):
        if msg.name != 'waffle':
            return
        robots = {
            r.name: {
                'task_id': r.task_id or '',
                'x': float(r.location.x),
                'y': float(r.location.y),
            }
            for r in msg.robots if r.name in self.names
        }
        self.core.observe_fleet(robots, time.monotonic())

    def _task_state(self, msg):
        try:
            data = json.loads(msg.data)['data']
        except (KeyError, TypeError, ValueError):
            return
        owner = data.get('assigned_to') or {}
        if owner.get('group') != 'waffle':
            return
        name = owner.get('name')
        task_id = data.get('booking', {}).get('id')
        status = data.get('status')
        if name and task_id and status:
            self.core.observe_task(name, str(task_id), str(status), time.monotonic())

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=2.0)
        self.node.destroy_node()
        self.context.try_shutdown()
