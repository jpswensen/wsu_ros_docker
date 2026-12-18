# Floating RGBD Camera Package

A ROS 2 package providing a floating RGBD (depth) camera in Gazebo (gz sim, Gazebo Harmonic) simulation, similar to Intel RealSense cameras. This camera provides both RGB images and depth data, making it suitable for:

- SLAM (Simultaneous Localization and Mapping)
- 3D reconstruction
- Object detection with depth
- Point cloud processing
- Visual odometry

## Features

- **RGBD Sensing**: Publishes RGB images, depth images, and point clouds
- **Controllable Pose**: Move the camera freely in 3D space via velocity or pose commands
- **Configurable Intrinsics**: Load camera parameters from YAML files
- **Adjustable Depth Range**: Configure min/max sensing distances
- **Test Objects**: Spawns colored spheres at various depths for testing

## Topics

### Published Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/floating_rgbd_camera/color/image_raw` | `sensor_msgs/Image` | RGB color image |
| `/floating_rgbd_camera/color/camera_info` | `sensor_msgs/CameraInfo` | RGB camera calibration |
| `/floating_rgbd_camera/depth/image_raw` | `sensor_msgs/Image` | Depth image (32FC1, meters) |
| `/floating_rgbd_camera/depth/camera_info` | `sensor_msgs/CameraInfo` | Depth camera calibration |
| `/floating_rgbd_camera/depth/points` | `sensor_msgs/PointCloud2` | 3D point cloud in the optical frame (invalid points are NaN) |
| `/floating_rgbd_camera/depth/points_raw` | `sensor_msgs/PointCloud2` | Gazebo's point cloud in sensor axes (X forward, Y left, Z up); input of the converter that produces `depth/points` |
| `/clock` | `rosgraph_msgs/Clock` | Simulation time (image stamps are simulation time) |
| `/floating_rgbd_camera/pose` | `geometry_msgs/PoseStamped` | Current camera pose |
| `/floating_rgbd_camera/velocity` | `geometry_msgs/Twist` | Current camera velocity |

### Subscribed Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/floating_rgbd_camera/cmd_vel` | `geometry_msgs/Twist` | Velocity command (optical frame) |
| `/floating_rgbd_camera/set_pose` | `geometry_msgs/Pose` | Direct pose command (optical frame) |

## Installation

```bash
cd ~/shared/ros2_camera_ws
colcon build --packages-select floating_rgbd_camera
source install/setup.bash
```

Gazebo Harmonic and the ROS bridge (`ros_gz_sim`, `ros_gz_bridge`, `ros_gz_interfaces`)
are part of the container image.

## Usage

### Launch the RGBD Camera World

```bash
ros2 launch floating_rgbd_camera rgbd_camera_world.launch.py
```

This starts the Gazebo server and its GUI window.  Without a GUI (over SSH, or
for automated tests) use `headless:=true`; by default (`headless:=auto`) the GUI
is only opened when a `DISPLAY` is available.  Closing the Gazebo window stops
the whole launch.

```bash
ros2 launch floating_rgbd_camera rgbd_camera_world.launch.py headless:=true
```

The default spheres are placed in front of the camera along the world X axis
(`x = 1.5 ... 7 m`), while the camera initially looks along the world +Z axis
(see "Frame Conventions").  To see them, point the camera along +X, for
example:

```bash
ros2 topic pub --once /floating_rgbd_camera/set_pose geometry_msgs/msg/Pose \
    "{position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.7071068, z: 0.0, w: 0.7071068}}"
```

### Launch with Custom Parameters

```bash
ros2 launch floating_rgbd_camera rgbd_camera_world.launch.py \
    depth_min_range:=0.2 \
    depth_max_range:=8.0 \
    camera_update_rate:=15.0
```

### View the RGB Image

```bash
ros2 run rqt_image_view rqt_image_view /floating_rgbd_camera/color/image_raw
```

### View the Depth Image

```bash
ros2 run rqt_image_view rqt_image_view /floating_rgbd_camera/depth/image_raw
```

### Visualize Point Cloud in RViz

```bash
rviz2
# Add PointCloud2 display, set topic to /floating_rgbd_camera/depth/points
# Set Fixed Frame to "floating_rgbd_camera_optical_frame"
```

### Move the Camera

```bash
# Move forward (along optical axis)
ros2 topic pub --once /floating_rgbd_camera/cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.5}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

# Rotate around vertical axis (pan)
ros2 topic pub --once /floating_rgbd_camera/cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.3, z: 0.0}}"

# Stop movement
ros2 topic pub --once /floating_rgbd_camera/cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

## Parameters

### Camera Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `camera_update_rate` | `30.0` | Camera frame rate (Hz) |
| `camera_initial_pose` | `[0,0,0,0,0,0,1]` | Initial pose [x,y,z,angle,ax,ay,az] |
| `camera_initial_velocity` | `[0,0,0,0,0,0]` | Initial velocity [vx,vy,vz,wx,wy,wz] |
| `intrinsics_file` | (package default) | Path to camera intrinsics YAML |
| `depth_min_range` | `0.1` | Minimum depth sensing range (m) |
| `depth_max_range` | `10.0` | Maximum depth sensing range (m) |

### Sphere Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `num_spheres` | `12` | Number of spheres for random placement |
| `sphere_radius` | `0.05` | Sphere radius (m) |
| `sphere_distance` | `3.0` | Base distance for sphere placement |
| `random_spheres` | `False` | Use random vs explicit positions |
| `sphere_positions` | (see launch) | YAML list of [x,y,z] positions |

### Gazebo Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `headless` | `auto` | `true`: no Gazebo window; `false`: open the GUI; `auto`: headless when no `DISPLAY` is set |
| `gui_camera_x/y/z` | `0.0`, `0.0`, `-7.0` | Initial position of the Gazebo GUI viewport (world frame) |
| `gui_camera_roll/pitch/yaw` | `0.0`, `-1.5708`, `1.5708` | Initial orientation of the Gazebo GUI viewport (radians) |

## Frame Conventions

The camera uses the **optical frame convention** (REP-103):
- **X**: Right
- **Y**: Down  
- **Z**: Forward (optical axis)

Velocity commands (`cmd_vel`) and pose commands (`set_pose`) are interpreted in this optical frame.
The camera pose is the pose of this optical frame in the world: with the identity rotation the
camera looks along the world +Z axis with world +X to the right of the image and world +Y down.
Images, the depth image and `depth/points` use the frame `floating_rgbd_camera_optical_frame`
(there is no TF tree; set the RViz fixed frame to that name).

## Comparison with floating_camera

| Feature | floating_camera | floating_rgbd_camera |
|---------|-----------------|----------------------|
| RGB Image | ✓ | ✓ |
| Depth Image | ✗ | ✓ |
| Point Cloud | ✗ | ✓ |
| Camera Model | Basic | RealSense D435-style |
| Depth Range | N/A | 0.1m - 10.0m |

## Python API Example

```python
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import numpy as np

class DepthProcessor(Node):
    def __init__(self):
        super().__init__('depth_processor')
        self.bridge = CvBridge()
        
        self.depth_sub = self.create_subscription(
            Image,
            '/floating_rgbd_camera/depth/image_raw',
            self.depth_callback,
            10
        )
        
        self.cmd_pub = self.create_publisher(
            Twist,
            '/floating_rgbd_camera/cmd_vel',
            10
        )
    
    def depth_callback(self, msg):
        depth = self.bridge.imgmsg_to_cv2(msg, '32FC1')
        # Process depth image...
        center_depth = depth[msg.height//2, msg.width//2]
        self.get_logger().info(f'Center depth: {center_depth:.2f}m')
```

## License

Apache-2.0
