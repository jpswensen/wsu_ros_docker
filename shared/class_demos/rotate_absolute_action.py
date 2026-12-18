#!/usr/bin/env python3
"""
ROS2 node that calls the rotate_absolute action from turtlesim to rotate turtle1 to a specific angle.

Usage:
- Start turtlesim in one terminal:
  `ros2 run turtlesim turtlesim_node`
- Run this script (after sourcing your ROS2 workspace) in another terminal:
  `python3 rotate_absolute_action.py`

The script will rotate turtle1 to an absolute angle of pi/2 radians (90 degrees).
"""

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from turtlesim.action import RotateAbsolute
import math


class RotateAbsoluteActionCaller(Node):
    def __init__(self):
        super().__init__('rotate_absolute_action_caller')
        
        # Create an action client for the rotate_absolute action
        self.action_client = ActionClient(self, RotateAbsolute, '/turtle1/rotate_absolute')
        
        # Wait for the action server to be available
        if not self.action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Action server not available')
            rclpy.shutdown()
            return
        
        self.get_logger().info('Rotate Absolute action server is available')
        
        # Send the goal to rotate the turtle
        self.send_goal()
    
    def send_goal(self):
        """Send a goal to the rotate_absolute action"""
        
        # Create a goal to rotate to pi/2 radians (90 degrees)
        goal = RotateAbsolute.Goal()
        goal.theta = 3*math.pi / 2  # 270 degrees
        
        self.get_logger().info(f'Sending goal to rotate turtle to {goal.theta:.3f} radians')
        
        # Send the goal asynchronously
        send_goal_future = self.action_client.send_goal_async(goal, feedback_callback=self.feedback_callback)
        
        # Add a callback to handle when the goal is accepted
        send_goal_future.add_done_callback(self.goal_response_callback)
    
    def goal_response_callback(self, future):
        """Handle the response when the goal is accepted or rejected"""
        goal_handle = future.result()
        
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected')
            return
        
        self.get_logger().info('Goal accepted by the action server')
        
        # Wait for the result
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)
    
    def feedback_callback(self, feedback_msg):
        """Handle feedback from the action server"""
        feedback = feedback_msg.feedback
        self.get_logger().info(f'Received feedback: current angle = {feedback.remaining:.3f} radians')
    
    def get_result_callback(self, future):
        """Handle the final result from the action"""
        result = future.result().result
        
        self.get_logger().info(f'Action completed successfully!')
        self.get_logger().info(f'Final angle: {result.delta:.3f} radians')
        
        # Shutdown the node after handling the result
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = RotateAbsoluteActionCaller()
    
    # Spin the node to process callbacks
    rclpy.spin(node)


if __name__ == '__main__':
    main()
