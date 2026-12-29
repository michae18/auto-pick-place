"""로봇과 주고받는 저수준 도구 모음: 팔/그리퍼 액션, 주행 명령, 큐브 위치 받기.
미션 로직(어떤 순서로 무엇을 할지)과 분리해 두었습니다. Android로 치면 Repository 계층."""
import math
import threading
import time

from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration as RosDuration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from geometry_msgs.msg import Twist, PointStamped
from sensor_msgs.msg import JointState

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']


def wait_future(fut, timeout):
    """다른 스레드(executor)가 future를 채울 때까지 기다림. 미션 스레드에서만 호출."""
    t0 = time.monotonic()
    while not fut.done():
        if time.monotonic() - t0 > timeout:
            return None
        time.sleep(0.01)
    return fut.result()


class Detection:
    """카메라 1대의 최근 큐브 위치 (받은 시각은 monotonic 기준)"""
    def __init__(self):
        self.lock = threading.Lock()
        self.p = None
        self.t = 0.0
        self.history = []

    def update(self, msg: PointStamped):
        with self.lock:
            self.p = (msg.point.x, msg.point.y, msg.point.z)
            self.t = time.monotonic()
            self.history = [h for h in self.history if self.t - h[0] < 2.0] + [(self.t, self.p)]

    def fresh(self, max_age=0.6):
        with self.lock:
            return self.p if (self.p and time.monotonic() - self.t < max_age) else None

    def average(self, window=0.8):
        with self.lock:
            now = time.monotonic()
            pts = [p for t, p in self.history if now - t < window]
        if len(pts) < 2:
            return None
        return tuple(sum(c) / len(pts) for c in zip(*pts))


class RobotIO:
    def __init__(self, node):
        self.node = node
        cb = ReentrantCallbackGroup()
        self.arm = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory', callback_group=cb)
        self.grip = ActionClient(node, GripperCommand, '/gripper_controller/gripper_cmd', callback_group=cb)
        self.cmd = node.create_publisher(Twist, '/cmd_vel', 10)
        self.body = Detection()
        self.wrist = Detection()
        node.create_subscription(PointStamped, '/body_camera/cube_point', self.body.update, 10, callback_group=cb)
        node.create_subscription(PointStamped, '/wrist_camera/cube_point', self.wrist.update, 10, callback_group=cb)
        self.finger = None
        node.create_subscription(JointState, '/joint_states', self._on_js, 50, callback_group=cb)

    def _on_js(self, msg):
        if 'gripper_left_joint' in msg.name:
            self.finger = msg.position[msg.name.index('gripper_left_joint')]

    # ---------- 팔 ----------
    def move_arm(self, q, seconds=2.0):
        if not self.arm.wait_for_server(timeout_sec=3.0):
            return False, 'arm_controller 액션 서버 없음'
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q]
        pt.time_from_start = RosDuration(seconds=seconds).to_msg()
        goal.trajectory.points = [pt]
        gh = wait_future(self.arm.send_goal_async(goal), 3.0)
        if gh is None or not gh.accepted:
            return False, '팔 목표 거절됨'
        res = wait_future(gh.get_result_async(), seconds + 5.0)
        if res is None:
            return False, '팔 동작 시간 초과'
        ok = res.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
        return ok, ('ok' if ok else f'팔 오류 코드 {res.result.error_code}: {res.result.error_string}')

    # ---------- 그리퍼 ----------
    def gripper(self, position, effort=10.0, timeout=4.0):
        if not self.grip.wait_for_server(timeout_sec=3.0):
            return False, 'gripper_controller 액션 서버 없음'
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(effort)
        gh = wait_future(self.grip.send_goal_async(goal), 3.0)
        if gh is None or not gh.accepted:
            return False, '그리퍼 목표 거절됨'
        wait_future(gh.get_result_async(), timeout)   # 물체를 쥐면 목표에 못 가서 '멈춤'으로 끝나는 게 정상
        time.sleep(0.5)                                 # 손가락이 자리 잡을 시간
        return True, 'ok'

    # ---------- 주행 ----------
    def drive(self, v, w):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.cmd.publish(t)

    def stop(self):
        for _ in range(3):
            self.drive(0.0, 0.0)
            time.sleep(0.05)


def clamp(x, lim):
    return max(-lim, min(lim, x))


def heading(p):
    return math.atan2(p[1], p[0])
