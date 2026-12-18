#!/usr/bin/env python3
"""
ROS2 node that calls the /spawn service from turtlesim to spawn a new turtle.

Usage:
- Start turtlesim in one terminal:
  `ros2 run turtlesim turtlesim_node`
- Run this script (after sourcing your ROS2 workspace) in another terminal:
  `python3 call_spawn_service.py`

The script will spawn a new turtle named 'turtle20' at position (5.5, 5.5)
with an initial angle of pi/4 radians. (It is called turtle20, not turtle2, so it
does not clash with a 'turtle2' you spawn yourself in the homework.)
"""

import rclpy
from rclpy.node import Node
from turtlesim.srv import Spawn
import math


class SpawnServiceCaller(Node):
    def __init__(self):
        super().__init__('spawn_service_caller')
        
        # Create a service client for the spawn service
        self.spawn_client = self.create_client(Spawn, '/spawn')
        
        # Wait for the service to be available
        while not self.spawn_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Spawn service not available, waiting...')
        
        self.get_logger().info('Spawn service is now available')
        
        # Call the spawn service
        self.call_spawn_service()
    
    def call_spawn_service(self):
        """Call the spawn service to create a new turtle"""
        
        # Create a Spawn service request
        request = Spawn.Request()
        request.x = 5.5
        request.y = 5.5
        request.theta = math.pi / 4  # 45 degrees
        request.name = 'turtle20'
        
        # Send the request asynchronously
        future = self.spawn_client.call_async(request)
        
        # Add a callback to handle the response
        future.add_done_callback(self.spawn_response_callback)
    
    def spawn_response_callback(self, future):
        """Handle the response from the spawn service"""
        try:
            response = future.result()
            if response.name == '':
                self.get_logger().error('Failed to spawn turtle: No name returned')
            else:
                self.get_logger().info(f'Successfully spawned turtle: {response.name}')
        except Exception as e:
            self.get_logger().error(f'Service call failed: {e}')
        
        # Shutdown the node after handling the response
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = SpawnServiceCaller()
    
    # Spin the node to process callbacks
    rclpy.spin(node)


if __name__ == '__main__':
    main()
