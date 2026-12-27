import rclpy
import numpy as np

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class CloudChecker(Node):

    def __init__(self):
        super().__init__('cloud_checker')

        self.sub = self.create_subscription(
            PointCloud2,
            '/camera/rgbd/points',
            self.callback,
            qos_profile_sensor_data
        )

    def callback(self, msg):

        points = point_cloud2.read_points_numpy(
            msg,
            field_names=['x', 'y', 'z'],
            skip_nans=True
        )

        points = points[np.isfinite(points).all(axis=1)]

        if len(points) == 0:
            return

        print('\n===== PointCloud 정보 =====')

        print('Frame ID:', msg.header.frame_id)
        print('Point Count:', len(points))

        print('X 범위:', points[:, 0].min(),
              points[:, 0].max())

        print('Y 범위:', points[:, 1].min(),
              points[:, 1].max())

        print('Z 범위:', points[:, 2].min(),
              points[:, 2].max())

        print('중앙값 XYZ:', np.median(points, axis=0))

        self.destroy_subscription(self.sub)


def main():
    rclpy.init()

    node = CloudChecker()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
