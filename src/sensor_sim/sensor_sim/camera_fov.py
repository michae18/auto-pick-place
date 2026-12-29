import math

import rclpy
from rclpy.node import Node

from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point


class CameraFOV(Node):

    def __init__(self):
        # 'camera_fov'라는 이름으로 ROS 2 노드 초기화
        super().__init__('camera_fov')

        self.frame_id = self.declare_parameter('frame_id', 'body_camera_depth_optical_frame').value

        # RViz에서 시야각(FOV) 영역을 시각화하기 위해 Marker 메시지를 발행하는 퍼블리셔 생성
        # 토픽 이름: '/camera/fov', 큐 사이즈: 10
        self.publisher = self.create_publisher(
            Marker,
            '/camera/fov',
            10
        )

        # D435i Depth Camera 시야각(FOV) 설정
        # math.tan() 계산을 위해 도(degree) 단위를 라디안(radian)으로 변환
        self.hfov = math.radians(87.0)  # 수평 시야각 (87도)
        self.vfov = math.radians(58.0)  # 수직 시야각 (58도)

        # 시야 영역(절두체, Frustum)을 표시할 최소 거리와 최대 거리 설정 (단위: 미터)
        self.near = 0.3  # 카메라 렌즈 앞 0.3m 지점부터 표시
        self.far = 3.0   # 카메라 렌즈 앞 3.0m 지점까지 표시

        # 0.5초(2Hz)마다 publish_fov 함수를 주기적으로 호출하는 타이머 설정
        self.timer = self.create_timer(
            0.5,
            self.publish_fov
        )

    def get_corners(self, depth):
        # 거리(depth) 지점에서의 가로(수평) 폭의 절반 길이 계산
        # 삼각함수 공식: 밑변(depth) * tan(수평 시야각 / 2) = 높이(반폭)
        half_width = depth * math.tan(self.hfov / 2)

        # 거리(depth) 지점에서의 세로(수직) 높이의 절반 길이 계산
        # 삼각함수 공식: 밑변(depth) * tan(수직 시야각 / 2) = 높이(반높이)
        half_height = depth * math.tan(self.vfov / 2)

        # 카메라 광학 좌표계(Optical Frame) 기준으로 거리 depth 평면의 네 꼭짓점 반환
        # (+X: 오른쪽, +Y: 아래쪽, +Z: 정면 깊이 방향)
        return [
            Point(x=-half_width, y=-half_height, z=depth),  # 왼쪽 위 (Top-Left)
            Point(x= half_width, y=-half_height, z=depth),  # 오른쪽 위 (Top-Right)
            Point(x= half_width, y= half_height, z=depth),  # 오른쪽 아래 (Bottom-Right)
            Point(x=-half_width, y= half_height, z=depth)   # 왼쪽 아래 (Bottom-Left)
        ]

    def publish_fov(self):
        # RViz 시각화를 위한 Marker 메시지 객체 생성
        marker = Marker()

        # Marker가 연결된 TF 좌표계의 움직임을 지속적으로 따라가도록 하는 설정
        marker.frame_locked = True
        
        # 마커가 그려질 기준 좌표계 설정 (D435i의 뎁스 카메라 광학 프레임)
        marker.header.frame_id = self.frame_id
        # 현재 ROS 시간으로 타임스탬프 기록
        marker.header.stamp = self.get_clock().now().to_msg()

        # 마커를 구분하기 위한 네임스페이스(ns)와 고유 ID 설정
        marker.ns = 'd435i_fov'
        marker.id = 0

        # 마커 형태를 '선분 리스트(LINE_LIST)'로 지정 (점 2개씩 짝지어 선을 그림)
        marker.type = Marker.LINE_LIST
        # 마커를 화면에 추가/갱신하도록 액션 지정
        marker.action = Marker.ADD

        # 마커 자체의 회전 변환은 적용하지 않음 (기본 단위 쿼터니언 w=1.0)
        marker.pose.orientation.w = 1.0

        # LINE_LIST 타입에서 scale.x는 선의 두께(미터)를 의미함 (5mm)
        marker.scale.x = 0.005

        # 마커 색상 및 투명도 설정 (불투명한 초록색)
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0  # 1.0 = 완전 불투명, 0.0 = 완전 투명

        # 가까운 평면(near)과 먼 평면(far)의 네 모서리 3D 좌표 계산
        near_points = self.get_corners(self.near)
        far_points = self.get_corners(self.far)

        # 4개의 모서리를 순회하며 사각뿔대(Frustum)의 12개 모서리 선분을 구성
        for i in range(4):
            # 현재 꼭짓점(i)과 연결할 다음 꼭짓점 인덱스 계산 (3 다음에는 0으로 순환)
            next_i = (i + 1) % 4

            # 1. 가까운 면(near)의 사각형 테두리 선분 추가 (시작점, 끝점 쌍)
            marker.points.extend([
                near_points[i],
                near_points[next_i]
            ])

            # 2. 먼 면(far)의 사각형 테두리 선분 추가 (시작점, 끝점 쌍)
            marker.points.extend([
                far_points[i],
                far_points[next_i]
            ])

            # 3. 가까운 면과 먼 면의 같은 방향 꼭짓점을 잇는 대각선(모서리) 추가
            marker.points.extend([
                near_points[i],
                far_points[i]
            ])

        # 완성된 Marker 메시지를 '/camera/fov' 토픽으로 발행
        self.publisher.publish(marker)

        # # 가상 물체 생성
        # object_marker = Marker()

        # object_marker.header = marker.header

        # object_marker.ns = 'virtual_object'
        # object_marker.id = 1

        # object_marker.type = Marker.CUBE
        # object_marker.action = Marker.ADD

        # # 물체 위치
        # object_marker.pose.position.x = 0.5
        # object_marker.pose.position.y = 0.0
        # object_marker.pose.position.z = 2.0

        # object_marker.pose.orientation.w = 1.0

        # # 물체 크기
        # object_marker.scale.x = 0.2
        # object_marker.scale.y = 0.2
        # object_marker.scale.z = 0.2

        # # 물체 색상: 노란색
        # object_marker.color.r = 1.0
        # object_marker.color.g = 1.0
        # object_marker.color.b = 0.0
        # object_marker.color.a = 1.0

        # self.publisher.publish(object_marker)


def main(args=None):
    # ROS 2 통신 초기화
    rclpy.init(args=args)

    # CameraFOV 노드 인스턴스 생성
    node = CameraFOV()

    try:
        # 콜백 함수(타이머 등)가 계속 실행되도록 노드를 대기 상태로 유지
        rclpy.spin(node)

    except KeyboardInterrupt:
        # Ctrl+C 입력 시 예외를 잡아 정상 종료 절차로 이동
        pass

    finally:
        # 사용이 끝난 노드 리소스 해제
        node.destroy_node()
        # ROS 2 컨텍스트가 아직 활성화되어 있다면 안전하게 종료
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()