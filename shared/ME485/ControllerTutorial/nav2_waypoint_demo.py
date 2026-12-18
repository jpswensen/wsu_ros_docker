#!/usr/bin/env python3
"""Send navigation goals to TurtleBot3 via the Nav2 NavigateToPose action server.

Usage:
    ros2 run <your_package> nav2_waypoint_demo
    # or simply:
    python3 nav2_waypoint_demo.py

Prerequisites:
    - Navigation2 stack is running, for example
        ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=$HOME/map.yaml
      (a saved map in simulation; on the real robot leave out use_sim_time), or, while mapping in the Midterm's closed house,
        ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_slam_nav2.launch.py
    - A map is loaded or SLAM is active
"""

import math
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose


class Nav2WaypointDemo(Node):
    def __init__(self):
        super().__init__('nav2_waypoint_demo')

        # Waypoints: [x, y, yaw (radians)]
        self.waypoints = [
            [-1.0, 2.0, math.pi / 2],
        ]
        self.current_waypoint_index = 0

        # Action client for NavigateToPose
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.get_logger().info('Waiting for navigate_to_pose action server...')
        self._action_client.wait_for_server()
        self.get_logger().info('Action server available. Sending first waypoint.')

        self._send_next_goal()

    def _make_pose(self, x, y, yaw):
        """Create a PoseStamped from x, y position and yaw angle."""
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        # Quaternion from yaw (planar rotation about z)
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def _send_next_goal(self):
        """Send the next waypoint as a NavigateToPose goal."""
        if self.current_waypoint_index >= len(self.waypoints):
            self.get_logger().info('All waypoints reached!')
            return

        wp = self.waypoints[self.current_waypoint_index]
        self.get_logger().info(
            f'Navigating to waypoint {self.current_waypoint_index}: '
            f'x={wp[0]:.2f}, y={wp[1]:.2f}, yaw={math.degrees(wp[2]):.1f}°'
        )

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self._make_pose(wp[0], wp[1], wp[2])

        send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self._feedback_callback
        )
        send_goal_future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        """Called when the action server accepts or rejects the goal."""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Goal rejected by action server.')
            return

        self.get_logger().info('Goal accepted.')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_callback)

    def _result_callback(self, future):
        """Called when navigation to the current goal completes."""
        result = future.result()
        self.get_logger().info(
            f'Waypoint {self.current_waypoint_index} result: {result.status}'
        )

        if self.current_waypoint_index < len(self.waypoints) - 1:
            self.current_waypoint_index += 1
            self._send_next_goal()
        else:
            self.get_logger().info('All waypoints reached!')

    def _feedback_callback(self, feedback_msg):
        """Called periodically while navigating."""
        fb = feedback_msg.feedback
        pos = fb.current_pose.pose.position
        self.get_logger().info(
            f'  Feedback – robot at ({pos.x:.2f}, {pos.y:.2f}), '
            f'ETA: {fb.estimated_time_remaining.sec}s',
            throttle_duration_sec=2.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = Nav2WaypointDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
