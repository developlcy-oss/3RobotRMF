"""Read the real RMF topics and keep one directory of observations per run."""

import csv
from datetime import datetime
import json
from pathlib import Path
import shutil
import time

from rclpy.qos import DurabilityPolicy, QoSProfile
from rmf_fleet_msgs.msg import MutexGroupStates
from rmf_traffic_msgs.msg import Participants
from std_msgs.msg import String


class Recorder:
    def __init__(self, node, graph, mode, files):
        self.folder = (Path(__file__).parent / 'runs'
                       / f'{datetime.now():%Y%m%d-%H%M%S-%f}-{mode}')
        self.folder.mkdir(parents=True)
        shutil.copyfile(graph, self.folder / 'graph.yaml')
        print(f'LOG {self.folder}', flush=True)

        def table(filename, columns):
            stream = files.enter_context((self.folder / filename).open(
                'w', encoding='utf-8', buffering=1, newline=''))
            writer = csv.writer(stream)
            writer.writerow(columns.split())
            return writer

        self.states = table('states.csv', 't_s unix_s robot task phase goal '
                            'x y yaw age_s mock_x mock_y claimant_C')
        self.tasks = table('tasks.csv', 't_s robot task status')
        self.start = time.monotonic()
        self.claimant = '?'
        self.heartbeat = None
        self.status = {}
        self.previous = {}
        self.frame = []
        self.owners = {}  # every mutex group -> robot name ('-' = free); the arena has N, E, S, W
        self.names = {}
        node.create_subscription(Participants, '/rmf_traffic/participants', self.participants,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(MutexGroupStates, '/mutex_group_states', self.mutex, 10)
        node.create_subscription(String, '/task_state_update', self.task, 100)

    def participants(self, msg):
        self.names = {p.id: p.description.name for p in msg.participants}

    def mutex(self, msg):
        self.heartbeat = time.monotonic()
        for a in msg.assignments:
            free = a.claimant == 2**64 - 1
            owner = '-' if free else self.names.get(a.claimant, f'participant {a.claimant}')
            if self.owners.get(a.group) != owner:
                self.owners[a.group] = owner
                print(f'MUTEX {a.group} ' + ('비어 있음' if free else f'{owner} 통과 중'), flush=True)
        # claimant_C column and the classroom page follow the example graph's corridor C.
        value = next((a.claimant for a in msg.assignments if a.group == 'C'), None)
        self.claimant = '-' if value in (None, 2**64 - 1) else str(value)

    def task(self, msg):
        data = json.loads(msg.data)['data']
        owner = data.get('assigned_to') or {}
        if owner.get('group') != 'waffle':
            return
        name, task, status = owner['name'], data['booking']['id'], data['status']
        if self.status.get(task) != (name, status):
            self.status[task] = (name, status)
            self.tasks.writerow([round(time.monotonic()-self.start, 3), name, task, status])
            print(f'TASK {name} {task} {status}', flush=True)

    def sample(self, robots):
        elapsed, timestamp = round(time.monotonic()-self.start, 3), round(time.time(), 3)
        frame = []
        for robot in robots:
            drive = robot.drive
            phase = ('GAP' if drive.stale else 'CANCEL' if robot.stopping else
                     'DRIVE' if drive.busy else 'WAIT' if robot.task else 'IDLE')
            actual = getattr(drive, 'actual', None)
            coords = [round(v, 4) for v in (*drive.pose, drive.age)]
            truth = [round(v, 4) for v in actual[:2]] if actual else ['', '']
            state = (robot.task, phase, robot.goal)
            frame.append(dict(name=robot.name, task=robot.task, phase=phase, goal=robot.goal,
                              x=coords[0], y=coords[1], yaw=coords[2], age=coords[3]))
            self.states.writerow([elapsed, timestamp, robot.name, *state, *coords,
                                  *truth, self.claimant])
            if self.previous.get(robot.name) != state:
                self.previous[robot.name] = state
                print(f'{elapsed:7.1f}s {robot.name} {phase:6} '
                      f'{robot.task or "-"} -> {robot.goal or "-"}', flush=True)
        self.frame = frame
