import rclpy

from rclpy.node import Node
from sensor_msgs.msg import CameraInfo

from sensor_sim.camera_model import CameraModel


class CameraInfoPublisher(Node):

    def __init__(self):

        super().__init__('camera_info_publisher')

        self.camera = CameraModel()

        self.publisher = self.create_publisher(
            CameraInfo,
            '/camera/depth/camera_info',
            10
        )

        self.timer = self.create_timer(
            0.1,
            self.publish_camera_info
        )

    def publish_camera_info(self):

        msg = CameraInfo()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.header.frame_id = (
            'camera_depth_optical_frame'
        )

        msg.width = self.camera.width
        msg.height = self.camera.height

        fx = self.camera.fx
        fy = self.camera.fy
        cx = self.camera.cx
        cy = self.camera.cy

        # 렌즈 왜곡
        msg.distortion_model = 'plumb_bob'

        msg.d = [
            0.0, 0.0, 0.0, 0.0, 0.0
        ]

        # Intrinsic Matrix
        msg.k = [
            fx, 0.0, cx,
            0.0, fy, cy,
            0.0, 0.0, 1.0
        ]

        # Rectification Matrix
        msg.r = [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
        ]

        # Projection Matrix
        msg.p = [
            fx, 0.0, cx, 0.0,
            0.0, fy, cy, 0.0,
            0.0, 0.0, 1.0, 0.0
        ]

        self.publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = CameraInfoPublisher()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()