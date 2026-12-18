#!/usr/bin/env python3
"""
ROS 2 pose/velocity interface of the floating RGBD camera.

The camera is a kinematic model in Gazebo.  This node integrates the commanded
velocity on the ROS side and moves the model with the gz-sim ``set_pose``
service (bridged to ROS by ``ros_gz_bridge``).
"""

from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple

from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Twist, Vector3
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose

from .world_builder import (camera_pose_from_axis_angle, MODEL_NAME,
                            parse_float_list, WORLD_NAME)

Vec3 = Tuple[float, float, float]


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Convert roll/pitch/yaw (ZYX convention) to a quaternion message."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


def quaternion_to_euler(q: Quaternion) -> Tuple[float, float, float]:
    """Convert a quaternion message to roll/pitch/yaw (ZYX convention)."""
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z),
                      1 - 2 * (q.x * q.x + q.y * q.y))
    sinp = 2 * (q.w * q.y - q.z * q.x)
    pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 else math.asin(sinp)
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                     1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def _quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz]


def _quat_normalize(q):
    norm = math.sqrt(sum(c * c for c in q))
    return [c / norm for c in q]


def _quat_rotate(q, v) -> Vec3:
    """Rotate vector ``v`` by the unit quaternion ``q`` (body -> world)."""
    x, y, z, w = q
    return (
        (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - z * w) * v[1]
        + 2 * (x * z + y * w) * v[2],
        2 * (x * y + z * w) * v[0] + (1 - 2 * (x * x + z * z)) * v[1]
        + 2 * (y * z - x * w) * v[2],
        2 * (x * z - y * w) * v[0] + 2 * (y * z + x * w) * v[1]
        + (1 - 2 * (x * x + y * y)) * v[2],
    )


def _quat_inverse_rotate(q, v) -> Vec3:
    """Rotate vector ``v`` by the inverse of ``q`` (world -> body)."""
    return _quat_rotate([-q[0], -q[1], -q[2], q[3]], v)


class RGBDCameraController:
    """
    Control a Gazebo RGBD camera model's pose and velocity.

    Contract:
        - Inputs:
            - ``<prefix>/set_pose`` (geometry_msgs/Pose): pose of the camera
              OPTICAL frame in the world (Z forward, X right, Y down).  The
              velocity is reset to zero when a pose is received.
            - ``<prefix>/cmd_vel`` (geometry_msgs/Twist): body-fixed camera
              OPTICAL frame twist.  The linear part is converted to the world
              frame with the orientation at the time it is received; the
              angular part stays body-fixed.
        - Outputs:
            - Applies the state to Gazebo through the ``set_pose`` service of
              the world whenever it changed.
            - Publishes the OPTICAL frame pose in the world frame
              (``<prefix>/pose``, geometry_msgs/PoseStamped).
            - Publishes the body-fixed OPTICAL frame velocity
              (``<prefix>/velocity``, geometry_msgs/Twist).
    - Call start() to begin periodic updates, and stop() to cancel them.
    """

    # Outstanding set_pose service calls before new ones are held back.
    _MAX_IN_FLIGHT = 2

    def __init__(self, node: Node, entity_name: str = MODEL_NAME,
                 update_hz: float = 30.0, topic_prefix: str = '/floating_rgbd_camera',
                 world_name: str = WORLD_NAME):
        self._node = node
        self._entity_name = entity_name
        self._update_period = 1.0 / float(update_hz)

        # State: position and orientation (quaternion [x, y, z, w]) of the
        # optical frame in the world, world-frame linear velocity and
        # body-fixed (optical frame) angular velocity.
        self._pos = [0.0, 0.0, 0.0]
        self._quat = [0.0, 0.0, 0.0, 1.0]
        self._lin = [0.0, 0.0, 0.0]
        self._ang = [0.0, 0.0, 0.0]

        self._timer = None
        self._last_time: Optional[Time] = None
        self._version = 0       # incremented whenever the state changes
        self._sent_version = -1  # last state version handed to Gazebo
        self._in_flight = 0

        self._set_cli = self._node.create_client(
            SetEntityPose, f'/world/{world_name}/set_pose')
        while not self._set_cli.wait_for_service(timeout_sec=1.0):
            self._node.get_logger().info(
                f'Waiting for /world/{world_name}/set_pose...')

        self._vel_pub = self._node.create_publisher(
            Twist, f'{topic_prefix}/velocity', 10)
        self._pose_pub = self._node.create_publisher(
            PoseStamped, f'{topic_prefix}/pose', 10)
        self._vel_sub = self._node.create_subscription(
            Twist, f'{topic_prefix}/cmd_vel', self._on_cmd_vel, 10)
        self._set_pose_sub = self._node.create_subscription(
            Pose, f'{topic_prefix}/set_pose', self._on_set_pose_topic, 10)

    # Public API
    def set_pose(self, position: Sequence[float], quaternion: Sequence[float]):
        """
        Set the optical frame pose: position and quaternion [x, y, z, w].

        Linear and angular velocities are reset to zero.
        """
        self._pos = [float(position[0]), float(position[1]), float(position[2])]
        self._quat = _quat_normalize([float(c) for c in quaternion])
        self._lin = [0.0, 0.0, 0.0]
        self._ang = [0.0, 0.0, 0.0]
        self._version += 1

    def set_velocity(self, linear_xyz: Sequence[float],
                     angular_xyz: Sequence[float]):
        """Set the world-frame linear and optical-frame angular velocity."""
        self._lin = [float(c) for c in linear_xyz]
        self._ang = [float(c) for c in angular_xyz]
        self._version += 1

    def start(self):
        """Begin the periodic state update."""
        if self._timer is None:
            self._last_time = self._node.get_clock().now()
            self._timer = self._node.create_timer(self._update_period,
                                                  self._on_timer)

    def stop(self):
        """Cancel the periodic state update."""
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None

    # Internal
    def _on_cmd_vel(self, msg: Twist):
        # The twist is expressed in the camera OPTICAL frame.
        v_o = (msg.linear.x, msg.linear.y, msg.linear.z)
        v_w = _quat_rotate(self._quat, v_o)
        self.set_velocity(v_w, (msg.angular.x, msg.angular.y, msg.angular.z))

    def _on_set_pose_topic(self, pose: Pose):
        q = pose.orientation
        if q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w < 1e-12:
            self._node.get_logger().warn('set_pose ignored: zero quaternion')
            return
        r, p, y = quaternion_to_euler(q)
        self._node.get_logger().info(
            f'set_pose (optical): pos=[{pose.position.x:.3f}, '
            f'{pose.position.y:.3f}, {pose.position.z:.3f}] '
            f'quat=[{q.x:.3f}, {q.y:.3f}, {q.z:.3f}, {q.w:.3f}] '
            f'RPY=({r:.3f}, {p:.3f}, {y:.3f})')
        self.set_pose((pose.position.x, pose.position.y, pose.position.z),
                      (q.x, q.y, q.z, q.w))

    def _integrate(self, dt: float):
        for i in range(3):
            self._pos[i] += self._lin[i] * dt
        # dq/dt = 0.5 * q * [omega_body, 0]
        qx, qy, qz, qw = self._quat
        wx, wy, wz = self._ang
        self._quat = _quat_normalize([
            qx + 0.5 * (qw * wx + qy * wz - qz * wy) * dt,
            qy + 0.5 * (qw * wy + qz * wx - qx * wz) * dt,
            qz + 0.5 * (qw * wz + qx * wy - qy * wx) * dt,
            qw + 0.5 * (-qx * wx - qy * wy - qz * wz) * dt,
        ])

    def _on_timer(self):
        now = self._node.get_clock().now()
        dt = 0.0
        if self._last_time is not None:
            dt = (now - self._last_time).nanoseconds / 1e9
        self._last_time = now

        moving = any(self._lin) or any(self._ang)
        if moving and dt > 0.0:
            self._integrate(dt)
            self._version += 1

        self._apply_to_gazebo()

        # Body-fixed velocity in the optical frame.
        v_o = _quat_inverse_rotate(self._quat, self._lin)
        self._vel_pub.publish(Twist(
            linear=Vector3(x=v_o[0], y=v_o[1], z=v_o[2]),
            angular=Vector3(x=self._ang[0], y=self._ang[1], z=self._ang[2])))

        pose_msg = PoseStamped()
        pose_msg.header.stamp = now.to_msg()
        pose_msg.header.frame_id = 'world'
        pose_msg.pose = Pose(
            position=Point(x=self._pos[0], y=self._pos[1], z=self._pos[2]),
            orientation=Quaternion(x=self._quat[0], y=self._quat[1],
                                   z=self._quat[2], w=self._quat[3]))
        self._pose_pub.publish(pose_msg)

    def _apply_to_gazebo(self):
        """Send the current pose to Gazebo if it is not there yet."""
        if (self._version == self._sent_version
                or self._in_flight >= self._MAX_IN_FLIGHT
                or not self._set_cli.service_is_ready()):
            return
        req = SetEntityPose.Request()
        req.entity = Entity(name=self._entity_name, type=Entity.MODEL)
        req.pose = Pose(
            position=Point(x=self._pos[0], y=self._pos[1], z=self._pos[2]),
            orientation=Quaternion(x=self._quat[0], y=self._quat[1],
                                   z=self._quat[2], w=self._quat[3]))
        version = self._sent_version = self._version
        self._in_flight += 1

        def _done(fut):
            self._in_flight -= 1
            result = fut.result() if not fut.exception() else None
            if result is None or not result.success:
                # Gazebo not ready or call failed: send the state again.
                if self._sent_version == version:
                    self._sent_version = -1

        self._set_cli.call_async(req).add_done_callback(_done)


class RGBDCameraControllerNode(Node):
    """Node that owns an RGBDCameraController configured from ROS parameters."""

    def __init__(self):
        super().__init__('rgbd_camera_controller')
        dynamic = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter('camera_update_rate', 30.0, dynamic)
        self.declare_parameter('camera_initial_pose',
                               '[0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 1.0]', dynamic)
        self.declare_parameter('camera_initial_velocity',
                               '[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]', dynamic)

        update_rate = float(self.get_parameter('camera_update_rate').value)
        pose_values = parse_float_list(
            self.get_parameter('camera_initial_pose').value, 7,
            [0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 1.0])
        vel = parse_float_list(
            self.get_parameter('camera_initial_velocity').value, 6,
            [0.0] * 6)

        self._controller = RGBDCameraController(self, MODEL_NAME,
                                                update_hz=update_rate)
        position, quaternion = camera_pose_from_axis_angle(pose_values)
        self._controller.set_pose(position, quaternion)
        # Initial velocity: linear in the world frame, angular in the
        # X-forward/Y-left/Z-up camera link frame; the controller works in
        # the optical frame (X right, Y down, Z forward).
        self._controller.set_velocity(vel[0:3], (-vel[4], -vel[5], vel[3]))
        self._controller.start()
        self.get_logger().info(
            f'Floating RGBD camera controller running at {update_rate:.1f} Hz')


def main(args=None):
    """Run the RGBD camera controller node."""
    rclpy.init(args=args)
    node = RGBDCameraControllerNode()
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
