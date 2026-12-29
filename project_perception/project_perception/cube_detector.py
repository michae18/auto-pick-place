"""빨간 큐브 인식 노드 (카메라 1대당 1개 실행)

구독: /<camera>/rgbd/image, /<camera>/rgbd/depth_image, /<camera>/rgbd/camera_info
발행: /<camera>/cube_point  (geometry_msgs/PointStamped, target_frame 기준 큐브 중심)
      /<camera>/cube_debug  (sensor_msgs/Image, 찾은 위치를 그린 확인용 영상)
"""
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.duration import Duration
from rclpy.time import Time
import message_filters
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
import tf2_ros
import tf2_geometry_msgs  # noqa: F401  PointStamped를 tf_buffer.transform()에 쓸 수 있게 등록

from project_perception.detect_core import red_mask, find_blob, blob_depth, backproject, to_center


class CubeDetector(Node):
    def __init__(self):
        super().__init__('cube_detector')
        self.camera = self.declare_parameter('camera', 'body_camera').value
        self.target_frame = self.declare_parameter('target_frame', 'base_footprint').value
        self.cube_size = self.declare_parameter('cube_size', 0.03).value
        self.min_area = self.declare_parameter('min_area', 30).value
        # 중요: 영상 header의 frame_id는 이제 <camera>_depth_frame(x 앞)이지만,
        # 역투영 결과는 optical 규약(z 앞)이라 optical frame 이름을 직접 지정합니다.
        self.optical_frame = f'{self.camera}_depth_optical_frame'

        self.bridge = CvBridge()
        self.K = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        base = f'/{self.camera}/rgbd'
        self.create_subscription(CameraInfo, f'{base}/camera_info', self.on_info, qos_profile_sensor_data)
        rgb = message_filters.Subscriber(self, Image, f'{base}/image', qos_profile=qos_profile_sensor_data)
        dep = message_filters.Subscriber(self, Image, f'{base}/depth_image', qos_profile=qos_profile_sensor_data)
        # 컬러와 깊이가 '같은 순간'의 짝인지 시간표로 맞춰 줌 (5 Hz라 0.05 s면 충분)
        self.sync = message_filters.ApproximateTimeSynchronizer([rgb, dep], queue_size=5, slop=0.05)
        self.sync.registerCallback(self.on_images)

        self.pub_point = self.create_publisher(PointStamped, f'/{self.camera}/cube_point', 10)
        self.pub_debug = self.create_publisher(Image, f'/{self.camera}/cube_debug', 1)
        self.get_logger().info(f'{base} 구독, {self.optical_frame} → {self.target_frame}')

    def on_info(self, msg):
        self.K = list(msg.k)

    def on_images(self, rgb_msg, depth_msg):
        if self.K is None:
            return
        bgr = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough').astype(np.float32)   # Gazebo: 32FC1, m 단위
        debug = bgr.copy()

        blob = find_blob(red_mask(bgr), self.min_area)
        if blob is not None:
            u, v, mask, (x, y, w, h) = blob
            Z = blob_depth(depth, mask)
            cv2.rectangle(debug, (x, y), (x + w, y + h), (0, 255, 0), 2)
            if Z is not None:
                p = to_center(backproject(u, v, Z, self.K), self.cube_size / 2)
                out = self.to_target(p, rgb_msg.header.stamp)
                if out is not None:
                    self.pub_point.publish(out)
                    txt = f'x {out.point.x:.2f} y {out.point.y:+.2f} z {out.point.z:.2f}'
                    cv2.putText(debug, txt, (x, max(15, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        dbg = self.bridge.cv2_to_imgmsg(debug, 'bgr8')
        dbg.header = rgb_msg.header
        self.pub_debug.publish(dbg)

    def to_target(self, p, stamp):
        ps = PointStamped()
        ps.header.frame_id = self.optical_frame
        ps.header.stamp = Time().to_msg()       # 0 = '가장 최근 TF' (sim 시간 미세 차이로 실패하지 않게)
        ps.point.x, ps.point.y, ps.point.z = map(float, p)
        try:
            out = self.tf_buffer.transform(ps, self.target_frame, timeout=Duration(seconds=0.1))
            out.header.stamp = stamp            # 결과에는 영상 찍힌 시각을 기록
            return out
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException) as e:
            self.get_logger().warn(f'TF 실패: {e}', throttle_duration_sec=2.0)
            return None


def main():
    rclpy.init()
    node = CubeDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
