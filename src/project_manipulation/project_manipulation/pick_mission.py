"""큐브 찾기 → 다가가기 → 집기 미션 노드

서비스 (std_srvs/Trigger, 바로 '시작함'을 돌려주고 뒤에서 실행):
  /approach : 몸통 카메라로 큐브를 향해 주행 → 손목 카메라로 정밀 정렬
  /pick     : 손목 카메라로 위치 재측정 → 내려가서 집고 들어 올림
  /mission  : approach + pick
  /cancel   : 즉시 정지
진행 상황: /mission_status (std_msgs/String), 터미널 로그
"""
import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.time import Time
from rclpy.duration import Duration
from std_srvs.srv import Trigger
from std_msgs.msg import String
import tf2_ros

from project_manipulation.omx_ik import ik_vertical
from project_manipulation.robot_io import RobotIO, clamp, heading

HOME = [0.0, 0.0, 0.0, 0.0]     # 주행 자세: 팔을 앞으로 수평. 몸통 카메라 시야를 가리지 않음


class Cancelled(Exception):
    pass


class PickMission(Node):
    def __init__(self):
        super().__init__('pick_mission')
        P = self.declare_parameter
        self.pick_x = P('pick_x', 0.40).value            # 큐브를 이 앞 거리에 두고 집음 (검증 범위 0.30~0.44)
        self.handoff_x = P('handoff_x', 0.55).value      # 몸통 카메라로 여기까지 접근 (0.47보다 가까우면 사각지대)
        self.look_z = P('look_z', 0.20).value            # 손목 카메라로 볼 때 손끝 높이
        self.grasp_above = P('grasp_above_center', 0.02).value   # 쥘 때 손끝 = 큐브 중심 + 이 값
        self.pre_above = P('pre_grasp_above', 0.08).value
        self.lift_z = P('lift_z', 0.15).value
        self.open_pos = P('gripper_open', 0.019).value
        self.close_pos = P('gripper_close', -0.005).value
        self.grip_effort = P('grip_effort', 10.0).value
        self.hold_min = P('hold_min_position', 0.002).value   # 쥔 뒤 손가락이 이보다 열려 있으면 '무언가 쥐고 있음'
        self.search = P('search_rotate', True).value

        self.io = RobotIO(self)
        self.status_pub = self.create_publisher(String, '/mission_status', 10)
        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        self.shoulder = None
        self.busy = threading.Lock()
        self.cancel_flag = False
        cb = ReentrantCallbackGroup()
        for name, fn in [('approach', self.approach), ('pick', self.pick), ('mission', self.mission)]:
            self.create_service(Trigger, f'/{name}', self._starter(name, fn), callback_group=cb)
        self.create_service(Trigger, '/cancel', self._on_cancel, callback_group=cb)
        self.say('대기 중: /approach, /pick, /mission 서비스를 호출하세요')

    # ---------- 공통 ----------
    def say(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def check(self):
        if self.cancel_flag:
            raise Cancelled()

    def sleep(self, s):
        t0 = time.monotonic()
        while time.monotonic() - t0 < s:
            self.check()
            time.sleep(0.05)

    def _starter(self, name, fn):
        def cb(req, res):
            if not self.busy.acquire(blocking=False):
                res.success, res.message = False, '다른 작업이 실행 중입니다 (/cancel로 중지 가능)'
                return res
            self.cancel_flag = False

            def run():
                try:
                    ok, msg = fn()
                except Cancelled:
                    ok, msg = False, '취소됨'
                except Exception as e:   # 예상 못 한 오류도 로봇은 멈추게
                    ok, msg = False, f'오류: {e}'
                finally:
                    self.io.stop()
                    self.busy.release()
                self.say(f'[{name}] {"성공" if ok else "실패"}: {msg}')
            threading.Thread(target=run, daemon=True).start()
            res.success, res.message = True, f'{name} 시작함 (/mission_status 확인)'
            return res
        return cb

    def _on_cancel(self, req, res):
        self.cancel_flag = True
        self.io.stop()
        res.success, res.message = True, '정지 요청'
        return res

    def get_shoulder(self):
        """joint2 회전축 위치 = link3 원점. URDF를 바꿔도 TF가 알려주므로 숫자를 코드에 박지 않음."""
        if self.shoulder is None:
            for _ in range(30):
                try:
                    t = self.tf.lookup_transform('base_footprint', 'link3', Time(), timeout=Duration(seconds=0.2))
                    v = t.transform.translation
                    self.shoulder = (v.x, v.y, v.z)
                    break
                except tf2_ros.TransformException:
                    time.sleep(0.1)
            else:
                self.shoulder = (0.1656, 0.0, 0.32735)   # URDF 기준값 (TF 실패 시)
                self.get_logger().warn('TF로 어깨 위치를 못 얻어 기본값 사용')
        return self.shoulder

    def arm_to_xyz(self, x, y, z, seconds=2.0, what=''):
        q = ik_vertical(x, y, z, self.get_shoulder())
        if q is None:
            return False, f'{what} 자세에 팔이 닿지 않음 (x={x:.2f}, y={y:+.2f}, z={z:.2f})'
        return self.io.move_arm(q, seconds)

    # ---------- 1. 다가가기 ----------
    def approach(self):
        self.say('접근 1/3: 팔을 주행 자세로')
        ok, msg = self.io.move_arm(HOME, 2.0)
        if not ok:
            return False, msg

        # (a) 몸통 카메라로 찾기. 안 보이면 제자리 회전하며 찾음
        t0 = time.monotonic()
        while self.io.body.fresh() is None:
            self.check()
            if not self.search or time.monotonic() - t0 > 25.0:
                self.io.stop()
                return False, '몸통 카메라에 큐브가 안 보임'
            self.io.drive(0.0, 0.35)
            time.sleep(0.1)
        self.io.stop()

        # (b) 몸통 카메라 P 제어: 방향 맞추기 + handoff_x까지 전진
        self.say('접근 2/3: 몸통 카메라로 큐브 쪽 주행')
        lost = time.monotonic()
        last = None
        while True:
            self.check()
            p = self.io.body.fresh()
            if p is None:
                if time.monotonic() - lost > 2.0:
                    self.io.stop()
                    if last is not None and last[0] < self.handoff_x + 0.08:
                        break            # 가까워져서 사각지대로 들어간 것: 다음 단계로
                    return False, '주행 중 큐브를 놓침'
                self.io.drive(0.0, 0.0)
                time.sleep(0.1)
                continue
            lost, last = time.monotonic(), p
            err_d = p[0] - self.handoff_x
            err_a = heading(p)
            if err_d < 0.01 and abs(err_a) < 0.05:
                break
            w = clamp(1.2 * err_a, 0.5)
            v = 0.0 if abs(err_a) > 0.3 else clamp(0.6 * err_d, 0.15)   # 많이 틀어졌으면 먼저 회전만
            self.io.drive(v, w)
            time.sleep(0.1)
        self.io.stop()

        # (c) 손목 카메라로 정밀 정렬 (eye-in-hand)
        self.say('접근 3/3: 손목 카메라로 정밀 정렬')
        ok, msg = self.arm_to_xyz(self.pick_x, 0.0, self.look_z, 2.5, '내려다보기')
        if not ok:
            return False, msg
        self.sleep(0.8)
        t0 = time.monotonic()
        good = 0
        while True:
            self.check()
            if time.monotonic() - t0 > 30.0:
                return False, '정밀 정렬 시간 초과'
            p = self.io.wrist.fresh()
            if p is None:
                # 아직 손목 시야 밖(앞쪽)이면 천천히 전진
                self.io.drive(0.03, 0.0)
                time.sleep(0.1)
                continue
            ex, ey = p[0] - self.pick_x, p[1]
            if abs(ex) < 0.01 and abs(ey) < 0.008:
                good += 1
                self.io.drive(0.0, 0.0)
                if good >= 5:
                    break
            else:
                good = 0
                self.io.drive(clamp(0.8 * ex, 0.04), clamp(1.5 * math.atan2(ey, p[0]), 0.3))
            time.sleep(0.1)
        self.io.stop()
        return True, f'정렬 완료: 큐브 x={p[0]:.3f}, y={p[1]:+.3f}'

    # ---------- 2. 집기 ----------
    def pick(self):
        self.say('집기 1/5: 손목 카메라로 위치 재측정')
        if self.io.wrist.fresh() is None:
            ok, msg = self.arm_to_xyz(self.pick_x, 0.0, self.look_z, 2.5, '내려다보기')
            if not ok:
                return False, msg
            self.sleep(1.0)
        self.sleep(0.8)
        p = self.io.wrist.average(0.8) or self.io.wrist.fresh()
        if p is None:
            return False, '손목 카메라에 큐브가 안 보임 (먼저 /approach)'
        x, y, zc = p
        self.say(f'큐브 위치 x={x:.3f} y={y:+.3f} z={zc:.3f}')

        self.say('집기 2/5: 그리퍼 열기 + 큐브 위로')
        self.io.gripper(self.open_pos, self.grip_effort)
        ok, msg = self.arm_to_xyz(x, y, zc + self.pre_above + self.grasp_above, 2.0, '집기 전')
        if not ok:
            return False, msg

        self.say('집기 3/5: 내려가기')
        ok, msg = self.arm_to_xyz(x, y, zc + self.grasp_above, 2.0, '집기')
        if not ok:
            return False, msg

        self.say('집기 4/5: 쥐기')
        self.io.gripper(self.close_pos, self.grip_effort)

        self.say('집기 5/5: 들어 올리기')
        ok, msg = self.arm_to_xyz(x, y, self.lift_z, 2.0, '들어 올리기')
        if not ok:
            return False, msg
        self.sleep(0.5)
        f = self.io.finger
        if f is None:
            return True, '들어 올림 (손가락 위치를 못 읽어 쥠 여부 미확인)'
        if f > self.hold_min:
            return True, f'큐브를 쥐고 들어 올림 (손가락 {f:.4f})'
        return False, f'손가락이 끝까지 닫힘({f:.4f}) → 놓쳤거나 못 잡음'

    def mission(self):
        ok, msg = self.approach()
        if not ok:
            return False, f'접근 실패: {msg}'
        return self.pick()


def main():
    rclpy.init()
    node = PickMission()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.io.stop()
        node.destroy_node()
        rclpy.try_shutdown()
