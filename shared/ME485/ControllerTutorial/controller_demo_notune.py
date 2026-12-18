#!/usr/bin/env python3
"""TurtleBot3 controller node framework for ME485."""

import copy
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from transform3d import Transform 


class ControllerNode(Node):
    def __init__(self):
        super().__init__('controller_node')

        self.waypoints = [[0.0, 0.0], [1.5, 0.0], [1.5, 1.5], [0.0, 1.5], [0.0, 0.0]] # square waypoints in the world frame
        self.current_waypoint_index = 0

        # --- Shared state (protected by lock) ---
        self._lock = threading.Lock()
        self._pose = None          # Latest Odometry message
        self._scan_cartesian = None  # Latest scan as Nx2 numpy array (x, y), no-hit rays excluded

        # --- Subscribers ---
        self.create_subscription(Odometry, '/odom', self._odom_callback, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_callback, 10)

        # --- Publisher ---
        # On ROS 2 Jazzy the TurtleBot3 (simulated and real) takes
        # geometry_msgs/TwistStamped on /cmd_vel (a plain Twist is ignored).
        self._cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        # --- 100 Hz control timer ---
        self._timer = self.create_timer(1.0 / 100.0, self._control_loop)

        self.get_logger().info('Controller node started (100 Hz)')

    # ------------------------------------------------------------------ #
    #  Callbacks                                                          #
    # ------------------------------------------------------------------ #
    def _odom_callback(self, msg: Odometry):
        """Store the most recent odometry (pose + twist)."""
        with self._lock:
            self._pose = msg

    def _scan_callback(self, msg: LaserScan):
        """Convert polar laser scan to cartesian and store.

        Rays that returned range_max (or inf/nan) are treated as "didn't
        see anything" and are excluded from the stored point cloud.
        """
        angles = np.arange(msg.angle_min,
                           msg.angle_min + len(msg.ranges) * msg.angle_increment,
                           msg.angle_increment)[:len(msg.ranges)]
        ranges = np.array(msg.ranges, dtype=np.float64)

        # Mask out invalid / max-range readings
        valid = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max)
        r = ranges[valid]
        a = angles[valid]

        # Polar -> Cartesian (in the laser frame, which is base_scan)
        xs = r * np.cos(a)
        ys = r * np.sin(a)
        cartesian = np.column_stack((xs, ys))  # Nx2

        with self._lock:
            self._scan_cartesian = cartesian

    # ------------------------------------------------------------------ #
    #  Control loop (100 Hz)                                              #
    # ------------------------------------------------------------------ #
    def _control_loop(self):
        # --- Atomic snapshot of the latest sensor data ---
        with self._lock:
            pose = copy.deepcopy(self._pose)
            scan_xy = self._scan_cartesian.copy() if self._scan_cartesian is not None else None

        # If we haven't received data yet, do nothing
        if pose is None or scan_xy is None:
            return

        # --- Extract useful pose quantities ---
        px = pose.pose.pose.position.x
        py = pose.pose.pose.position.y
        q = pose.pose.pose.orientation

        # print(pose.pose.pose.orientation)
        # print(q)

        g_wr = Transform(p=[px,py,0], quat=[q.x, q.y, q.z, q.w])

        # Yaw from quaternion (turtlebot3 is planar)
        # yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
        #                  1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        # scan_xy is an Nx2 numpy array of (x, y) points in the laser frame
        # that actually hit an obstacle (max-range / inf rays are excluded).

        # ============================================================== #
        # Implement your controller here.                          #
        #                                                                 #
        #  Available variables:                                           #
        #    px, py  – robot position (odom frame)                        #
        #    g_wr    – robot pose as a Transform object                    #
        #    scan_xy – Nx2 array of obstacle points (laser frame)         #
        #                                                                 #
        #  Set linear_x and angular_z to command the robot.               #
        # ============================================================== #
        linear_x = 0.0
        angular_z = 0.0

        #p_current_w = np.array([px, py, 0.0, 1.0]) # current robot position in world frame (homogeneous)
        p_desired_w = np.array([self.waypoints[self.current_waypoint_index][0], self.waypoints[self.current_waypoint_index][1], 0.0, 1.0]) # desired waypoint in world frame (homogeneous)

        # p_w = [0.0,-0.0,0.0,1.0] # point in world frame (homogeneous)
        p_w = p_desired_w
        p_r = g_wr.inv.matrix @ p_w # point in robot frame

        # compute the distance of the point from the robot in body-fixed frame
        distance = np.linalg.norm(p_r[:2])

        # comput the angle of the point from the robot x axis in the body-fixed frame
        angle = math.atan2(p_r[1], p_r[0])

        # Implement a proportional controller to drive the robot towards the point
        # Manual tuning
        # Kp_dist = 1.0
        # Kp_angle = 3.5
        # dist_thresh = 0.1
        # max_linear = 0.5
        # max_angular = 2.5

        # From the optimizer
        Kp_dist     = 1.5164
        Kp_angle    = 4.0051
        dist_thresh = 0.1633
        max_linear  = 0.3916
        max_angular = 3.1162

        linear_x = Kp_dist * distance
        angular_z = Kp_angle * angle

        # If I am close enough to the point, stop moving
        if distance < dist_thresh and self.current_waypoint_index < len(self.waypoints) - 1:
            self.current_waypoint_index += 1
        elif distance < dist_thresh and self.current_waypoint_index == len(self.waypoints) - 1:
            linear_x = 0.0
            angular_z = 0.0

        # If the linear and rotational velocities are above a threhold, then scale them appropriately while still maintaining their relative values
        
        # if abs(linear_x) > max_linear or abs(angular_z) > max_angular:
        #     scale = max(max_linear / abs(linear_x), max_angular / abs(angular_z))
        #     linear_x *= scale
        #     angular_z *= scale

        if abs(linear_x) > max_linear:
            linear_x = max_linear * np.sign(linear_x)

        if abs(angular_z) > max_angular:
            angular_z = max_angular * np.sign(angular_z)


        # --- Publish velocity command ---
        self._publish_cmd(linear_x, angular_z)

    def _publish_cmd(self, linear_x: float, angular_z: float):
        """Publish a velocity command as a stamped twist."""
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.twist.linear.x = float(linear_x)
        cmd.twist.angular.z = float(angular_z)
        self._cmd_pub.publish(cmd)


def main(args=None):
    # Without rclpy's own SIGINT handler, Ctrl-C raises KeyboardInterrupt here and the ROS context stays valid,
    # so the stop command below can still be published.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Stop the robot before shutting down (cancel the control timer first so it cannot overwrite the stop)
        node._timer.cancel()
        node._publish_cmd(0.0, 0.0)
        time.sleep(0.2)  # give the middleware a moment to deliver it
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
