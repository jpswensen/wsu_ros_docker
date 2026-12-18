# Run this while SLAM + Nav2 are running (it needs the /map topic and the /map_saver/save_map service).

# Standard imports for having access to numpy, scipi, and matplotlib
import os
import time
import numpy as np
import scipy as sp
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from transform3d import Transform
from typing import List
from enum import Enum
from random import randint

# Standard imports for the ROS Client Library (rcl)
import rclpy
from rclpy.node import Node

# Imports for each of the messages that will be used by the node.
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from nav_msgs.msg import OccupancyGrid

# Imports for saving the map
from nav2_msgs.srv import SaveMap

# Imports for navigating to different locations
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.action._navigate_to_pose import NavigateToPose_FeedbackMessage

# Imports for processing the map and identifying waypoints
import cv2
from scipy.signal import convolve2d
# from sklearn.cluster import KMeans

class MapReaderNode(Node):

    first_map_received = False
    map = None

    
    def __init__(self):
        super().__init__('map_reader')
        
        
        # Set up the client for the map_saver service
        self.map_saver_client = self.create_client(SaveMap, '/map_saver/save_map')
        while not self.map_saver_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('map_saver service not available, waiting again...')

        # Subscribe to the map and odometry
        self.map_subscriber = self.create_subscription(OccupancyGrid,f'/map',self.on_map_received,1)

        # timer_period = 0.5  # seconds
        # self.timer = self.create_timer(timer_period, self.main_thread_timer)

    def on_map_received(self, msg:OccupancyGrid):
        #print('Map received')

        # Save the last map for comparison with the new map
        if self.map is not None:
            last_map = self.map.copy()
        
        # Extract the current map so that we can use it to calculate where to explore next
        mapdata=np.reshape(msg.data,(msg.info.height,msg.info.width))

        # TODO: Store this as a 3xNXM map where each layer is [value, x, y]. This should make it much easier to do the computations
        xrange = msg.info.origin.position.x + np.arange(0,msg.info.width*msg.info.resolution,msg.info.resolution)
        yrange = msg.info.origin.position.y + np.arange(0,msg.info.height*msg.info.resolution,msg.info.resolution)
        xv,yv = np.meshgrid(xrange,yrange, indexing='xy')
        newmap = np.stack((mapdata,xv,yv), axis=0)

        # If the map has changed, save the map to file so that we always have the latest version
        # TODO: do the comparisons with the old map: (1) matrix sized changed or (2) values of map changed
        if self.map is None or newmap.shape != last_map.shape or not np.array_equal(newmap,last_map):
            print('Saving map because it has changed')
            self.map = newmap
            self.save_map()

        # At the end, indicate the first map has been received and stores so that the planner can start functioning
        self.first_map_received = True

    ## Functions related to the map_saver
    def save_map(self):
        request = SaveMap.Request()
        # Set the request parameters
        request.map_topic = '/map'
        request.map_url = os.path.expanduser('~/pymap')  # writes ~/pymap.pgm and ~/pymap.yaml
        request.image_format = 'pgm'
        request.map_mode = 'trinary'
        request.free_thresh = 0.25
        request.occupied_thresh = 0.65

        self.future = self.map_saver_client.call_async(request)


if __name__ == '__main__':
    rclpy.init(args=None)

    map_reader_saver = MapReaderNode()
    rclpy.spin(map_reader_saver)
    rclpy.shutdown()