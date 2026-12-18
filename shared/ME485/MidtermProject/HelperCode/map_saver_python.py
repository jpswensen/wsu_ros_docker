# Saves the map that SLAM is currently building (needs SLAM + Nav2 running, which provide the
# /map_saver/save_map service).
#
# Usage:  python3 map_saver_python.py [path/to/map_name]
# This writes map_name.png (the image) and map_name.yaml (the metadata). By default the files
# are called map_from_python.* and are written to your home folder.
#
# This works with SLAM Toolbox (the Nav2 SLAM launch file). Cartographer has no /map_saver service: save its map with
#   ros2 run nav2_map_server map_saver_cli -f ~/my_map --occ 0.5 --free 0.49
# (Cartographer's /map values are about 48 for free space and 55-75 for walls, so the default thresholds of 0.25 / 0.65
# would save an all-grey "unknown" map.)
import os
import sys

import rclpy
from rclpy.node import Node
from nav2_msgs.srv import SaveMap

class MapSaverClient(Node):
    def __init__(self):
        super().__init__('map_saver_client')
        self.client = self.create_client(SaveMap, '/map_saver/save_map')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')
    
    def send_request(self, map_name):
        request = SaveMap.Request()
        # Set the request parameters
        request.map_url = map_name
        request.image_format = "png"
        request.free_thresh = 0.25
        request.occupied_thresh = 0.65

        self.future = self.client.call_async(request)

def main(args=None):
    rclpy.init(args=args)

    map_name = os.path.abspath(os.path.expanduser(sys.argv[1])) if len(sys.argv) > 1 \
        else os.path.expanduser("~/map_from_python")

    map_saver_client = MapSaverClient()
    map_saver_client.send_request(map_name)

    while rclpy.ok():
        rclpy.spin_once(map_saver_client)
        if map_saver_client.future.done():
            try:
                response = map_saver_client.future.result()
            except Exception as e:
                map_saver_client.get_logger().info(
                    'Service call failed %r' % (e,))
            else:
                map_saver_client.get_logger().info(
                    'Map saved: %r' % (response,))
            break

    map_saver_client.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
