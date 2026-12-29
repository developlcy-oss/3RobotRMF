"""Bring the real OpenManipulator-X between its resting pose and the SRDF home pose. Run on the Pi.

  python3 tools/arm_pose.py home   check the arm is inside its command limits, activate arm_controller and
                                   gripper_controller, record that start-up pose and move slowly to home
  python3 tools/arm_pose.py rest   go through home back to the recorded pose so the arm does not drop at torque off

The rest pose is recorded only when this script activates the arm controllers, i.e. right after bringup while
the arm still sits where it was left. A later call with the controllers already active never overwrites it.

robot.launch.py (mode:=hardware, arm:=inactive) leaves the arm controllers inactive. The hardware interface
holds the pose read at start-up, so nothing moves until this script has checked the limits. Activating a
position controller outside its command limits would make the limiter jump the joint to the nearest limit.
"""
import fcntl
import json
import os
import sys
import time
from pathlib import Path

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ["joint1", "joint2", "joint3", "joint4", "gripper_left_joint"]
ARM = JOINTS[:4]
HOME = [0.0, -1.0, 0.7, 0.3]  # turtlebot3_manipulation_moveit_config SRDF "home"
# ros2_control command limits in hardware mode (joint2/3/4 widened by robot.launch.py to cover the folded pose).
LOWER = [-2.827, -2.15, -0.942, -1.95, -0.010]
UPPER = [2.827, 1.571, 1.65, 2.042, 0.019]
CONTROLLERS = ["arm_controller", "gripper_controller"]
SECONDS = int(os.environ.get("ARM_SECONDS", 5))  # per stage; ARM_SECONDS=10 for a slower first run
TOLERANCE = 0.05  # rad: "already there"
REACHED = 0.1     # rad: servo error allowed when checking that a move really arrived
RECORD = Path.home() / ".cache/robot_arm_rest.json"
LOCK = Path.home() / ".cache/robot_arm.lock"


def say(text, error=False):
    print("[arm] " + text, file=sys.stderr if error else sys.stdout, flush=True)


def call(node, client, request, timeout=10.):
    if not client.wait_for_service(timeout_sec=timeout):
        return None
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result()


def current_pose(node, timeout=10.):
    pose = {}
    def keep(msg):
        if all(j in msg.name for j in JOINTS):
            pose["q"] = [msg.position[msg.name.index(j)] for j in JOINTS]
    sub = node.create_subscription(JointState, "/joint_states", keep, 1)
    end = time.monotonic() + timeout
    while "q" not in pose and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
    node.destroy_subscription(sub)
    return pose.get("q")


def arm_active(node):
    reply = call(node, node.create_client(ListControllers, "/controller_manager/list_controllers"),
                 ListControllers.Request())
    if reply is None:
        return None
    states = {c.name: c.state for c in reply.controller}
    return all(states.get(c) == "active" for c in CONTROLLERS)


def activate(node):
    request = SwitchController.Request(activate_controllers=CONTROLLERS, strictness=SwitchController.Request.STRICT,
                                       timeout=Duration(sec=10))
    reply = call(node, node.create_client(SwitchController, "/controller_manager/switch_controller"), request, 15.)
    return reply is not None and reply.ok


def move(node, start, target, joint1_first):
    """Two stages so joint1 never turns while the arm is folded: unfold then turn, or turn then fold."""
    middle = [target[0], *start[1:]] if joint1_first else [start[0], *target[1:]]
    waypoints = [middle, target] if abs(start[0] - target[0]) > TOLERANCE else [target]
    client = ActionClient(node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
    if not client.wait_for_server(timeout_sec=10):
        say("arm_controller 액션 서버 없음", True)
        return False
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = ARM
    goal.trajectory.points = [JointTrajectoryPoint(positions=list(p), time_from_start=Duration(sec=SECONDS * (i + 1)))
                              for i, p in enumerate(waypoints)]
    sent = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, sent, timeout_sec=10)
    handle = sent.result()
    if handle is None or not handle.accepted:
        say("궤적 목표가 거부됨", True)
        return False
    done = handle.get_result_async()
    rclpy.spin_until_future_complete(node, done, timeout_sec=SECONDS * len(waypoints) + 10)
    if done.result() is None:
        say("궤적 실행 시간 초과", True)
        return False
    if done.result().result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
        say("궤적 실행 실패: " + done.result().result.error_string, True)
        return False
    q = current_pose(node)
    if q is None or max(abs(x - y) for x, y in zip(q[:4], target)) > REACHED:
        say(f"목표 {rounded(target)} 에 도달하지 못함, 현재 {rounded(q[:4]) if q else '?'}", True)
        return False
    return True


def near(a, b):
    return max(abs(x - y) for x, y in zip(a, b)) < TOLERANCE


def rounded(q):
    return [round(x, 2) for x in q]


def home(node):
    q = current_pose(node)
    if q is None:
        say("/joint_states 에 팔 관절이 없음", True)
        return 1
    active = arm_active(node)
    if active is None:
        say("controller_manager 응답 없음", True)
        return 1
    if not active:
        outside = [j for j, x, lo, hi in zip(JOINTS, q, LOWER, UPPER) if not lo <= x <= hi]
        if outside:
            say(f"명령 한계 밖 관절 {outside}, 현재 {rounded(q)} → 팔 컨트롤러를 켜지 않음. "
                "주행·촬영은 그대로 됩니다. 팔을 손으로 한계 안에 놓고 robot-stop → robot 으로 다시 시작하세요.", True)
            return 1
        if not activate(node):
            say("arm_controller·gripper_controller 활성화 실패", True)
            return 1
        RECORD.parent.mkdir(parents=True, exist_ok=True)
        RECORD.write_text(json.dumps({"joints": ARM, "positions": q[:4]}))
        say(f"팔 컨트롤러 활성화, 휴식 자세 {rounded(q[:4])} 기록")
    if near(q[:4], HOME):
        say("이미 home 자세")
        return 0
    say(f"home {HOME} 으로 이동 (단계당 {SECONDS}s)")
    return 0 if move(node, q[:4], HOME, joint1_first=False) else 1


def rest(node):
    active = arm_active(node)
    if not active:
        say("팔 컨트롤러 비활성 → 이동 생략 (팔은 브링업 때 자세 그대로)")
        return 0
    if not RECORD.exists():
        say("팔 컨트롤러는 켜져 있는데 기록된 휴식 자세가 없음 → 토크를 끄면 팔이 떨어질 수 있음", True)
        return 1
    target = json.loads(RECORD.read_text())["positions"]
    q = current_pose(node)
    if q is None:
        say("/joint_states 에 팔 관절이 없음", True)
        return 1
    # Fold along the path the arm came up on: an arbitrary pose straight to rest could sweep the front camera.
    if not near(q[:4], HOME):
        say(f"home 으로 이동 (단계당 {SECONDS}s)")
        if not move(node, q[:4], HOME, joint1_first=False):
            return 1
    say(f"휴식 자세 {rounded(target)} 로 이동 (단계당 {SECONDS}s)")
    if not move(node, HOME, target, joint1_first=True):
        return 1
    RECORD.unlink()
    return 0


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else ""
    if mode not in ("home", "rest"):
        sys.exit(__doc__)
    LOCK.parent.mkdir(parents=True, exist_ok=True)
    lock = open(LOCK, "w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        say("다른 arm_pose.py 가 팔을 움직이는 중", True)
        return 1
    rclpy.init()
    node = rclpy.create_node("robot_arm_pose")
    try:
        return home(node) if mode == "home" else rest(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
