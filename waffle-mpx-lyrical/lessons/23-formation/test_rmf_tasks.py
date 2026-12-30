"""formation_task.py가 RMF 답을 처리하는 부분 시험. ROS 통신 없이 가짜 노드를 쓴다."""

import json
from types import SimpleNamespace
import unittest

try:
    import formation_task
except ImportError as exc:
    raise unittest.SkipTest(f'ROS 환경이 필요합니다: {exc}')


class RmfTasksTest(unittest.TestCase):
    def setUp(self):
        self.sent = []
        node = SimpleNamespace(
            create_publisher=lambda *_: SimpleNamespace(publish=self.sent.append),
            create_subscription=lambda *_: None)
        self.rmf = formation_task.RmfTasks(node)

    def accept(self, request, task_id):
        """RMF가 요청을 접수했다는 답을 흉내 낸다."""
        reply = {'success': True, 'state': {'booking': {'id': task_id}}}
        self.rmf._response(SimpleNamespace(request_id=request.request_id, json_msg=json.dumps(reply)))

    def requests(self):
        return [json.loads(msg.json_msg) for msg in self.sent]

    def test_late_acceptance_is_canceled(self):
        self.rmf.go('waffle1', 'room1')
        self.assertEqual(self.rmf.results(), [])
        self.rmf.jobs['waffle1']['sent'] -= formation_task.RESPONSE_S + 1
        self.assertEqual(self.rmf.results(), [('waffle1', formation_task.NO_ANSWER)])
        self.accept(self.sent[0], 'late')
        self.assertEqual(self.requests()[-1], {'type': 'cancel_task_request', 'task_id': 'late'})
        self.assertEqual(self.rmf.jobs, {})

    def test_abandoned_running_task_is_canceled(self):
        self.rmf.go('waffle1', 'room1')
        self.accept(self.sent[0], 'running')
        self.rmf.abandon('waffle1')
        self.assertEqual(self.requests()[-1], {'type': 'cancel_task_request', 'task_id': 'running'})

    def test_cancel_before_acceptance_is_sent_later(self):
        self.rmf.go('waffle1', 'room1')
        self.rmf.cancel('waffle1')
        self.assertEqual(len(self.sent), 1)
        self.accept(self.sent[0], 'early')
        self.assertEqual(self.requests()[-1], {'type': 'cancel_task_request', 'task_id': 'early'})

    def update(self, task_id, name, status):
        """RMF의 /task_state_update를 흉내 낸다."""
        data = {'booking': {'id': task_id}, 'status': status, 'assigned_to': {'group': 'waffle', 'name': name}}
        self.rmf._update(SimpleNamespace(data=json.dumps({'data': data})))

    def test_own_task_is_never_an_outside_task(self):
        self.rmf.go('waffle1', 'room1')
        own = self.sent[0].request_id
        self.update(own, 'waffle1', 'underway')  # 접수 답보다 상태가 먼저 올 수 있다
        self.accept(self.sent[0], own)
        self.update(own, 'waffle1', 'completed')
        self.assertEqual(self.rmf.results(), [('waffle1', 'completed')])
        self.rmf.seen(own, 'waffle1')  # 끝난 뒤에 늦게 온 /fleet_states
        self.assertEqual(self.rmf.others, {})

    def test_outside_task_is_listed_until_it_finishes(self):
        self.update('web', 'waffle3', 'queued')
        self.assertEqual(self.rmf.others, {'web': 'waffle3'})
        self.update('web', 'waffle3', 'canceled')
        self.assertEqual(self.rmf.others, {})
        self.rmf.seen('web', 'waffle3')
        self.assertEqual(self.rmf.others, {})

    def test_outside_task_lost_by_a_fleet_restart_is_forgotten(self):
        self.rmf.seen('web', 'waffle3')
        self.rmf.idle('waffle1')
        self.assertEqual(self.rmf.others, {'web': 'waffle3'})
        self.rmf.idle('waffle3')
        self.assertEqual(self.rmf.others, {})


class OutsideTaskTest(unittest.TestCase):
    """다른 곳에서 보낸 이동이 들어왔을 때 노드의 반응"""

    def setUp(self):
        RmfTasksTest.setUp(self)
        self.said, self.replies = [], []
        node = self.node = object.__new__(formation_task.TaskNode)  # ROS 통신 없이 필요한 것만 채운다
        node.names, node.rmf, node.fleet_robots = ['waffle1', 'waffle2'], self.rmf, {'waffle1', 'waffle2'}
        node.logic = SimpleNamespace(running=True, request=self.request)
        node.say = lambda name, text: self.said.append((name, text))
        node.reply = SimpleNamespace(publish=lambda msg: self.replies.append(json.loads(msg.data)))
        node.fleet_alive = lambda: True

    def request(self, command, name=None):
        self.node.logic.running = command == 'start'
        return True, command

    def start(self):
        self.node._command(SimpleNamespace(data=json.dumps({'id': 'x', 'command': 'start'})))
        return self.replies[-1]['ok']

    def test_outside_move_is_canceled_and_formation_stops(self):
        self.rmf.seen('web', 'waffle2')
        self.node._stop_outside_tasks()
        self.assertFalse(self.node.logic.running)
        self.assertEqual(json.loads(self.sent[-1].json_msg), {'type': 'cancel_task_request', 'task_id': 'web'})

    def test_start_waits_until_the_outside_task_ends(self):
        self.node.logic.running = False
        self.rmf.seen('web', 'waffle2')
        self.assertFalse(self.start())
        self.rmf.seen('web', 'waffle2', 'canceled')
        self.assertTrue(self.start())

    def test_robot_outside_the_formation_is_ignored(self):
        self.rmf.seen('web', 'waffle4')
        self.node._stop_outside_tasks()
        self.assertTrue(self.node.logic.running)
        self.assertEqual(self.sent, [])


if __name__ == '__main__':
    unittest.main()
