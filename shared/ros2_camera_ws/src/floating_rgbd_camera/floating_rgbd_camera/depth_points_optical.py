#!/usr/bin/env python3
"""
Republish the Gazebo depth point cloud in the camera optical frame.

Gazebo computes the point cloud in the sensor frame (X forward, Y left, Z up).
The floating RGBD camera publishes ``depth/points`` in the optical frame
(X right, Y down, Z forward), like the depth image and the camera frame name
``floating_rgbd_camera_optical_frame`` imply.  Invalid points become NaN.
"""

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2


def to_optical_frame(msg: PointCloud2) -> PointCloud2:
    """Return a copy of ``msg`` with x, y, z in the optical frame."""
    offsets = {f.name: f.offset for f in msg.fields}
    if (offsets.get('x'), offsets.get('y'), offsets.get('z')) != (0, 4, 8):
        raise ValueError(f'unexpected point cloud layout: {offsets}')
    points = np.frombuffer(msg.data, dtype=np.uint8).copy()
    points = points.reshape(-1, msg.point_step)
    xyz = points[:, :12].copy().view(np.float32)
    out = np.empty_like(xyz)
    out[:, 0] = -xyz[:, 1]
    out[:, 1] = -xyz[:, 2]
    out[:, 2] = xyz[:, 0]
    out[~np.isfinite(xyz).all(axis=1)] = np.nan
    points[:, :12] = out.view(np.uint8)

    result = PointCloud2()
    result.header = msg.header
    result.height = msg.height
    result.width = msg.width
    result.fields = msg.fields
    result.is_bigendian = msg.is_bigendian
    result.point_step = msg.point_step
    result.row_step = msg.row_step
    result.is_dense = False
    result.data = points.tobytes()
    return result


class DepthPointsOptical(Node):
    """Convert ``depth/points_raw`` to ``depth/points``."""

    def __init__(self):
        super().__init__('depth_points_optical')
        self._pub = self.create_publisher(
            PointCloud2, '/floating_rgbd_camera/depth/points', 10)
        self.create_subscription(
            PointCloud2, '/floating_rgbd_camera/depth/points_raw',
            self._on_cloud, 10)

    def _on_cloud(self, msg: PointCloud2):
        try:
            self._pub.publish(to_optical_frame(msg))
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)


def main(args=None):
    """Run the point cloud frame converter."""
    rclpy.init(args=args)
    node = DepthPointsOptical()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():      # a callback that merely raced with Ctrl-C is not an error
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
