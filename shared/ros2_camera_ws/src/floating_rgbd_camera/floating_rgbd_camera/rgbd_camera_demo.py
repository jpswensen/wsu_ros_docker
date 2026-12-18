#!/usr/bin/env python3
"""
Demo node for floating RGBD camera.

Subscribes to RGB, depth images and point cloud, and provides visualization helpers.

Topics published:
  - /floating_rgbd_camera/color/image_raw (RGB image)
  - /floating_rgbd_camera/color/camera_info (RGB camera info)
  - /floating_rgbd_camera/depth/image_raw (depth image)
  - /floating_rgbd_camera/depth/camera_info (depth camera info)
  - /floating_rgbd_camera/depth/points (point cloud)
"""
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseStamped, Twist
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2


class RGBDCameraDemo(Node):
    def __init__(self):
        super().__init__('rgbd_camera_demo')

        self.bridge = CvBridge()

        # Subscribers for RGBD data
        self.color_sub = self.create_subscription(
            Image,
            '/floating_rgbd_camera/color/image_raw',
            self.color_callback,
            10
        )

        self.depth_sub = self.create_subscription(
            Image,
            '/floating_rgbd_camera/depth/image_raw',
            self.depth_callback,
            10
        )

        self.points_sub = self.create_subscription(
            PointCloud2,
            '/floating_rgbd_camera/depth/points',
            self.points_callback,
            10
        )

        self.color_info_sub = self.create_subscription(
            CameraInfo,
            '/floating_rgbd_camera/color/camera_info',
            self.color_info_callback,
            10
        )

        self.depth_info_sub = self.create_subscription(
            CameraInfo,
            '/floating_rgbd_camera/depth/camera_info',
            self.depth_info_callback,
            10
        )

        # Camera pose subscriber
        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/floating_rgbd_camera/pose',
            self.pose_callback,
            10
        )

        # Publisher for camera velocity commands
        self.cmd_vel_pub = self.create_publisher(
            Twist,
            '/floating_rgbd_camera/cmd_vel',
            10
        )

        # Publisher for camera pose commands
        self.set_pose_pub = self.create_publisher(
            Pose,
            '/floating_rgbd_camera/set_pose',
            10
        )

        # State
        self.color_info = None
        self.depth_info = None
        self.last_color = None
        self.last_depth = None
        self.point_count = 0

        self.get_logger().info('RGBD Camera Demo node started')
        self.get_logger().info('Subscribed topics:')
        self.get_logger().info('  - /floating_rgbd_camera/color/image_raw (RGB image)')
        self.get_logger().info('  - /floating_rgbd_camera/depth/image_raw (Depth image)')
        self.get_logger().info('  - /floating_rgbd_camera/depth/points (Point cloud)')
        self.get_logger().info('Publishing topics:')
        self.get_logger().info('  - /floating_rgbd_camera/cmd_vel (Twist velocity commands)')
        self.get_logger().info('  - /floating_rgbd_camera/set_pose (Pose commands)')

    def color_callback(self, msg: Image):
        """Process incoming color image."""
        try:
            self.last_color = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(f'Failed to convert color image: {e}')

    def depth_callback(self, msg: Image):
        """Process incoming depth image."""
        try:
            # Depth image is typically 32FC1 (meters) or 16UC1 (mm)
            if msg.encoding == '32FC1':
                self.last_depth = self.bridge.imgmsg_to_cv2(msg, '32FC1')
            elif msg.encoding == '16UC1':
                depth_16u = self.bridge.imgmsg_to_cv2(msg, '16UC1')
                self.last_depth = depth_16u.astype(np.float32) / 1000.0  # Convert mm to m
            else:
                self.last_depth = self.bridge.imgmsg_to_cv2(msg, 'passthrough')
        except Exception as e:
            self.get_logger().error(f'Failed to convert depth image: {e}')

    def points_callback(self, msg: PointCloud2):
        """Process incoming point cloud."""
        self.point_count = msg.width * msg.height

    def color_info_callback(self, msg: CameraInfo):
        """Store color camera info."""
        if self.color_info is None:
            self.color_info = msg
            self.get_logger().info(
                f'Color camera info: {msg.width}x{msg.height}, K[0]={msg.k[0]:.1f}')

    def depth_info_callback(self, msg: CameraInfo):
        """Store depth camera info."""
        if self.depth_info is None:
            self.depth_info = msg
            self.get_logger().info(
                f'Depth camera info: {msg.width}x{msg.height}, K[0]={msg.k[0]:.1f}')

    def pose_callback(self, msg: PoseStamped):
        """Log camera pose updates."""
        pass  # Can be used for pose tracking

    def send_velocity(self, linear_x=0.0, linear_y=0.0, linear_z=0.0,
                      angular_x=0.0, angular_y=0.0, angular_z=0.0):
        """Send velocity command to camera (in optical frame: Z forward, X right, Y down)."""
        msg = Twist()
        msg.linear.x = linear_x
        msg.linear.y = linear_y
        msg.linear.z = linear_z
        msg.angular.x = angular_x
        msg.angular.y = angular_y
        msg.angular.z = angular_z
        self.cmd_vel_pub.publish(msg)

    def send_pose(self, x, y, z, qx=0.0, qy=0.0, qz=0.0, qw=1.0):
        """Send pose command to camera (in optical frame)."""
        msg = Pose()
        msg.position.x = float(x)
        msg.position.y = float(y)
        msg.position.z = float(z)
        msg.orientation.x = float(qx)
        msg.orientation.y = float(qy)
        msg.orientation.z = float(qz)
        msg.orientation.w = float(qw)
        self.set_pose_pub.publish(msg)

    def get_depth_at_pixel(self, u: int, v: int) -> float:
        """Get depth value at pixel (u, v). Returns NaN if no depth available."""
        if self.last_depth is None:
            return float('nan')
        if 0 <= v < self.last_depth.shape[0] and 0 <= u < self.last_depth.shape[1]:
            return float(self.last_depth[v, u])
        return float('nan')

    def get_3d_point(self, u: int, v: int) -> tuple:
        """
        Get 3D point in camera optical frame from pixel coordinates.

        Returns (x, y, z) in meters, or (nan, nan, nan) if unavailable.
        """
        if self.depth_info is None or self.last_depth is None:
            return (float('nan'), float('nan'), float('nan'))

        z = self.get_depth_at_pixel(u, v)
        if np.isnan(z) or z <= 0:
            return (float('nan'), float('nan'), float('nan'))

        # Intrinsics
        fx = self.depth_info.k[0]
        fy = self.depth_info.k[4]
        cx = self.depth_info.k[2]
        cy = self.depth_info.k[5]

        # Back-project to 3D (optical frame: Z forward, X right, Y down)
        x = (u - cx) * z / fx
        y = (v - cy) * z / fy

        return (x, y, z)


def main(args=None):
    """Run the RGBD camera demo."""
    rclpy.init(args=args)
    node = RGBDCameraDemo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
