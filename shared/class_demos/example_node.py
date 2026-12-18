#!/usr/bin/env python3
"""
ROS2 Node that subscribes to turtlesim pose and plots it in Matplotlib
"""

import matplotlib
matplotlib.use('TkAgg')  # Use TkAgg backend for better thread compatibility

import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque


class TurtlePosePlotter(Node):
    def __init__(self):
        super().__init__('turtle_pose_plotter')
        
        # Subscribe to the turtle pose topic
        self.subscription = self.create_subscription(
            Pose,
            '/turtle1/pose',
            self.pose_callback,
            10
        )
        
        # Store pose data
        self.max_points = 200  # Keep last 200 points
        self.x_data = deque(maxlen=self.max_points)
        self.y_data = deque(maxlen=self.max_points)
        self.time_data = deque(maxlen=self.max_points)
        self.theta_data = deque(maxlen=self.max_points)
        
        # Set up matplotlib
        self.setup_plot()
        
        self.get_logger().info('Turtle Pose Plotter node started')
    
    def pose_callback(self, msg):
        """Callback for pose subscription"""
        self.x_data.append(msg.x)
        self.y_data.append(msg.y)
        self.theta_data.append(msg.theta)
        self.time_data.append(len(self.x_data))
    
    def setup_plot(self):
        """Set up the matplotlib figure and plots"""
        self.fig, self.axes = plt.subplots(2, 2, figsize=(12, 10))
        self.fig.suptitle('Turtle Pose Data')
        
        # Configure subplots
        self.axes[0, 0].set_xlabel('X Position')
        self.axes[0, 0].set_ylabel('Y Position')
        self.axes[0, 0].set_title('Turtle Trajectory')
        self.axes[0, 0].set_xlim(0, 11)
        self.axes[0, 0].set_ylim(0, 11)
        self.axes[0, 0].grid(True)
        
        self.axes[0, 1].set_xlabel('Sample')
        self.axes[0, 1].set_ylabel('X Position')
        self.axes[0, 1].set_title('X Position over Time')
        self.axes[0, 1].grid(True)
        
        self.axes[1, 0].set_xlabel('Sample')
        self.axes[1, 0].set_ylabel('Y Position')
        self.axes[1, 0].set_title('Y Position over Time')
        self.axes[1, 0].grid(True)
        
        self.axes[1, 1].set_xlabel('Sample')
        self.axes[1, 1].set_ylabel('Theta (radians)')
        self.axes[1, 1].set_title('Heading over Time')
        self.axes[1, 1].grid(True)
        
        plt.tight_layout()
        
        # Set up animation
        self.ani = FuncAnimation(self.fig, self.update_plot, interval=100, blit=False)
        plt.show()
    
    def update_plot(self, frame):
        """Update the plots"""
        if len(self.x_data) > 0:
            # Clear axes
            for ax in self.axes.flat:
                ax.clear()
            
            # Plot trajectory
            self.axes[0, 0].plot(list(self.x_data), list(self.y_data), 'b-', linewidth=2)
            self.axes[0, 0].plot(list(self.x_data)[-1], list(self.y_data)[-1], 'ro', markersize=8, label='Current')
            self.axes[0, 0].set_xlabel('X Position')
            self.axes[0, 0].set_ylabel('Y Position')
            self.axes[0, 0].set_title('Turtle Trajectory')
            self.axes[0, 0].set_xlim(0, 11)
            self.axes[0, 0].set_ylim(0, 11)
            self.axes[0, 0].grid(True)
            self.axes[0, 0].legend()
            
            # Plot X position
            self.axes[0, 1].plot(list(self.time_data), list(self.x_data), 'g-', linewidth=2)
            self.axes[0, 1].set_xlabel('Sample')
            self.axes[0, 1].set_ylabel('X Position')
            self.axes[0, 1].set_title('X Position over Time')
            self.axes[0, 1].grid(True)
            
            # Plot Y position
            self.axes[1, 0].plot(list(self.time_data), list(self.y_data), 'b-', linewidth=2)
            self.axes[1, 0].set_xlabel('Sample')
            self.axes[1, 0].set_ylabel('Y Position')
            self.axes[1, 0].set_title('Y Position over Time')
            self.axes[1, 0].grid(True)
            
            # Plot Theta
            self.axes[1, 1].plot(list(self.time_data), list(self.theta_data), 'r-', linewidth=2)
            self.axes[1, 1].set_xlabel('Sample')
            self.axes[1, 1].set_ylabel('Theta (radians)')
            self.axes[1, 1].set_title('Heading over Time')
            self.axes[1, 1].grid(True)


def main(args=None):
    rclpy.init(args=args)
    
    node = TurtlePosePlotter()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
