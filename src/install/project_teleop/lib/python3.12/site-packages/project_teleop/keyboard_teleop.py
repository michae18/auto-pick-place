"""키보드 하나로 주행과 로봇팔을 조작하는 노드

방향키 : 주행 (누르는 동안만 움직임)
A / D : 움직일 관절 선택 (이전 / 다음)
W / S : 선택한 관절 움직이기 (위 / 아래, 베이스는 왼쪽 / 오른쪽)
Space : 주행 즉시 정지
G     : 그리퍼 열기 / 닫기
1 / 2 : 멀리 보기 / 가까이 보기 자세 (손목 카메라)
3 / 4 / 5 : 집기 자세 위(13 cm) / 중간(7 cm) / 아래(3 cm)  ← 큐브가 앞 0.40 m에 있을 때
Q     : 종료
"""
import math
import os
import re
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from project_teleop.pick_poses import LOOK_FAR, LOOK_NEAR, MOUNT_X, arm_angles

# 이름, URDF 관절 이름, 토픽, 한계 각도(±rad), W를 눌렀을 때의 부호
JOINTS = [
    ('베이스', 'hand_base_cylinder_joint', '/project_bot/test/base_pos', math.pi, 1),
    ('어깨', 'hand_2nd_motor_joint', '/project_bot/test/shoulder_pos', math.pi / 2, -1),
    ('팔꿈치', 'hand_3rd_motor_joint', '/project_bot/test/elbow_pos', 3 * math.pi / 4, -1),
    ('손목', 'hand_motor_joint', '/project_bot/test/wrist_pos', math.pi / 2, -1),
]

GRIPPER_TOPIC = '/project_bot/test/gripper_pos'
GRIPPER_OPEN = 0.03   # finger_move_length와 같은 값
GRIPPER_CLOSE = 0.0   # 끝까지 닫기 명령 → 물체에 막히면 finger_effort(10 N)로 쥠

PICK_R = 0.40 - MOUNT_X   # 큐브가 base_footprint 앞 0.40 m에 있을 때의 수평 거리
PRESETS = {
    '1': ('멀리 보기', LOOK_FAR),
    '2': ('가까이 보기', LOOK_NEAR),
    '3': ('집기-위', arm_angles(PICK_R, 0.13)),
    '4': ('집기-중간', arm_angles(PICK_R, 0.07)),
    '5': ('집기-아래', arm_angles(PICK_R, 0.03)),
}

STEP = 0.05      # 키를 한 번 누를 때 바뀌는 각도 (rad)
MAX_LEAD = 0.15  # 목표가 실제 각도보다 앞서갈 수 있는 최대치 (rad)

LINEAR_SPEED = 0.4   # 전진/후진 속도 (m/s)
ANGULAR_SPEED = 1.0  # 회전 속도 (rad/s)

# 방향키가 터미널에 보내는 글자: (전진 방향, 회전 방향)
ARROWS = {
    '\x1b[A': (1, 0),   # 위: 전진
    '\x1b[B': (-1, 0),  # 아래: 후진
    '\x1b[D': (0, 1),   # 왼쪽: 좌회전
    '\x1b[C': (0, -1),  # 오른쪽: 우회전
}

# 터미널은 "키를 뗐다"를 알려주지 않는다. 그래서 입력이 끊기면 뗀 것으로 본다.
FIRST_HOLD = 0.6    # 처음 눌렀을 때 기다리는 시간 (키 반복이 시작되기 전까지, 초)
REPEAT_HOLD = 0.15  # 키 반복이 시작된 뒤 기다리는 시간 (초)


def clamp(value, low, high):
    return max(low, min(high, value))


def split_keys(text):
    """방향키(ESC [ A 같은 3글자)는 한 덩어리로, 나머지는 한 글자씩 나눈다."""
    return re.findall(r'\x1b\[[A-D]|.', text, re.DOTALL)


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop')
        self.selected = 0
        self.actual = {}   # Gazebo가 알려준 실제 각도
        self.target = {}   # 내가 보낸 목표 각도
        self.pubs = [self.create_publisher(Float64, j[2], 10) for j in JOINTS]
        self.drive_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.gripper_pub = self.create_publisher(Float64, GRIPPER_TOPIC, 10)
        self.gripper_open = True
        self.drive_key = None  # 지금 누르고 있는 방향키
        self.drive_until = 0.0  # 이 시각까지 새 입력이 없으면 정지
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 1)

    def on_joint_states(self, msg):
        self.actual.update(zip(msg.name, msg.position))

    def handle_key(self, key):
        if key in ARROWS:
            self.drive(key)
            return
        if key == ' ':
            self.stop()
            return

        key = key.lower()
        if key == 'g':
            self.toggle_gripper()
            return
        if key in PRESETS:
            self.go_preset(key)
            return
        if key in ('a', 'd'):
            move = 1 if key == 'd' else -1
            self.selected = (self.selected + move) % len(JOINTS)
            self.show()
        elif key in ('w', 's'):
            self.move_joint(1 if key == 'w' else -1)

    def toggle_gripper(self):
        self.gripper_open = not self.gripper_open
        value = GRIPPER_OPEN if self.gripper_open else GRIPPER_CLOSE
        self.gripper_pub.publish(Float64(data=value))
        self.status('그리퍼 ' + ('열림' if self.gripper_open else '닫힘'))

    def go_preset(self, key):
        """베이스는 정면(0), 어깨/팔꿈치/손목은 미리 계산한 각도로 한 번에 보냄."""
        name, (shoulder, elbow, wrist) = PRESETS[key]
        for index, value in zip(range(len(JOINTS)), (0.0, shoulder, elbow, wrist)):
            self.target[JOINTS[index][1]] = value
            self.pubs[index].publish(Float64(data=value))
        self.status(f'자세: {name}  (어깨 {shoulder:+.2f}, 팔꿈치 {elbow:+.2f}, 손목 {wrist:+.2f})')

    def drive(self, key):
        hold = REPEAT_HOLD if key == self.drive_key else FIRST_HOLD
        self.drive_key = key
        self.drive_until = time.monotonic() + hold

        forward, turn = ARROWS[key]
        msg = Twist()
        msg.linear.x = forward * LINEAR_SPEED
        msg.angular.z = turn * ANGULAR_SPEED
        self.drive_pub.publish(msg)

    def stop(self):
        self.drive_key = None
        self.drive_pub.publish(Twist())  # 모든 속도가 0인 메시지

    def stop_if_released(self):
        if self.drive_key and time.monotonic() > self.drive_until:
            self.stop()

    def move_joint(self, direction):
        _, joint, _, limit, sign = JOINTS[self.selected]
        if joint not in self.actual:
            self.status('아직 /joint_states를 받지 못했습니다. Gazebo가 켜져 있나요?')
            return

        now = self.actual[joint]
        target = self.target.get(joint, now) + direction * sign * STEP
        target = clamp(target, now - MAX_LEAD, now + MAX_LEAD)  # 너무 앞서가지 않기
        target = clamp(target, -limit, limit)                   # 한계 각도 지키기

        self.target[joint] = target
        self.pubs[self.selected].publish(Float64(data=target))
        self.show()

    def show(self):
        name, joint, *_ = JOINTS[self.selected]
        value = self.target.get(joint, self.actual.get(joint))
        angle = '?' if value is None else f'{value:+.2f} rad ({math.degrees(value):+.0f}도)'
        self.status(f'[{name}] {angle}')

    @staticmethod
    def status(text):
        print(f'\r\x1b[K{text}', end='', flush=True)


def main():
    if not sys.stdin.isatty():
        sys.exit('키보드 입력이 필요합니다. 터미널에서 ros2 run으로 실행하세요.')

    # Ctrl+C를 눌러도 정지 메시지를 보낸 뒤 끝나도록 직접 처리
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = KeyboardTeleop()
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    print(__doc__)
    node.show()

    try:
        tty.setcbreak(fd)  # Enter 없이 키를 바로 읽기
        running = True
        while running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            if select.select([fd], [], [], 0.02)[0]:
                text = os.read(fd, 64).decode(errors='ignore')
                for key in split_keys(text):
                    if key.lower() == 'q':
                        running = False
                        break
                    node.handle_key(key)
            node.stop_if_released()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)  # 터미널 원래대로
        print()
        if rclpy.ok():
            node.stop()      # 종료할 때 로봇이 계속 달리지 않게
            time.sleep(0.1)  # 정지 메시지가 나갈 시간
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
