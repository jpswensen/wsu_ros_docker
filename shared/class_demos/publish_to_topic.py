#!/usr/bin/env python3
"""
Simple ROS2 node that publishes open-loop velocity commands to `/turtle1/cmd_vel`
to drive turtlesim in an approximate figure-eight pattern.

Usage:
- Start turtlesim in one terminal:
  `ros2 run turtlesim turtlesim_node`
- Run this script (after sourcing your ROS2 workspace) in another terminal:
  `python3 publish_to_topic.py`

This node publishes `geometry_msgs/Twist` at 20Hz. The angular velocity is a
sinusoid that changes sign periodically while linear speed remains positive,
producing two loops (an approximate figure-eight).
"""

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Color


class Figure8Publisher(Node):
	def __init__(self):
		super().__init__('figure8_publisher')
		self.pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
		# subscriber to color sensor to detect changes
		self.last_color = None
		self.color_sub = self.create_subscription(
			Color,
			'/turtle1/color_sensor',
			self.color_callback,
			10,
		)

		self.start_time = self.get_clock().now()
		self.declare_parameter('linear_speed', 1.5)
		self.declare_parameter('angular_amplitude', 2.0)
		self.declare_parameter('omega', 1.0)
		timer_period = 0.05  # 20Hz
		self.timer = self.create_timer(timer_period, self.timer_callback)

	def timer_callback(self):
		t = (self.get_clock().now() - self.start_time).nanoseconds * 1e-9
		v = float(self.get_parameter('linear_speed').get_parameter_value().double_value)
		A = float(self.get_parameter('angular_amplitude').get_parameter_value().double_value)
		omega = float(self.get_parameter('omega').get_parameter_value().double_value)

		# Angular velocity is a sinusoid; with constant forward speed this
		# produces alternating curvature loops (approximate figure-eight).
		ang = A * math.sin(omega * t)

		msg = Twist()
		msg.linear.x = v
		msg.linear.y = 0.0
		msg.linear.z = 0.0
		msg.angular.x = 0.0
		msg.angular.y = 0.0
		msg.angular.z = ang

		self.pub.publish(msg)

	def color_callback(self, msg: Color):
		# Compare RGB tuple; print when it changes
		try:
			col = (int(msg.r), int(msg.g), int(msg.b))
		except Exception:
			# fallback if message fields differ
			col = (getattr(msg, 'r', None), getattr(msg, 'g', None), getattr(msg, 'b', None))

		if self.last_color is None or col != self.last_color:
			print(f"Color changed: r={col[0]} g={col[1]} b={col[2]}")
			self.get_logger().info(f"Color changed: {col}")
			self.last_color = col

	def destroy_node(self):
		# stop the turtle before shutting down
		stop = Twist()
		self.pub.publish(stop)
		super().destroy_node()


def main(args=None):
	rclpy.init(args=args)
	node = Figure8Publisher()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.shutdown()


if __name__ == '__main__':
	main()

