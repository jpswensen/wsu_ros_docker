#!/usr/bin/env python3
"""
Simple ROS2 node that subscribes to the turtlesim Pose topic and prints incoming messages.

Usage:
- Start turtlesim in one terminal:
  `ros2 run turtlesim turtlesim_node`
- Run this script (after sourcing your ROS2 workspace) in another terminal:
  `python3 subscribe_to_pose.py`
"""

# rclpy stands for ROS Client Library for Python
import rclpy
from rclpy.node import Node


# Import all the message type for topics, services, and actions
from turtlesim.msg import Pose
from turtlesim.msg import Color
from turtlesim.srv import SetPen
from turtlesim.action import RotateAbsolute


class PoseSubscriber(Node):
	def __init__(self):
		super().__init__('my_turtle_controller')
		
		self.pose_sub = self.create_subscription(
			Pose,
			'turtle1/pose',
			self.listener_callback,
			10)
		#self.pose_sub

	def listener_callback(self, msg: Pose):

		print(
			f"Received Pose: x={msg.x:.3f}, y={msg.y:.3f}, theta={msg.theta:.3f}, "
			f"linear_velocity={msg.linear_velocity:.3f}, angular_velocity={msg.angular_velocity:.3f}"
		)
		self.get_logger().info('Pose received')


def main(args=None):
	rclpy.init(args=args)
	node = PoseSubscriber()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.shutdown()


if __name__ == '__main__':
	main()

