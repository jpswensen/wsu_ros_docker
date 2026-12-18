"""Headless variant of `ros2 launch turtlebot3_gazebo <world>.launch.py` for the tests.

The stock launch files always start the Gazebo GUI. This one runs only the gz sim server (with
EGL/software "headless rendering" so camera and lidar sensors still render) and reuses the stock
TurtleBot3 robot-state-publisher / spawn / bridge launch files, so the robot and its ROS topics are
exactly what students get. That includes the "camera on demand" of the patched image (docker/patch-tb3-sim.sh):
/camera/image_raw and /camera/camera_info are bridged lazily, so the Waffle's camera renders only while a ROS node
subscribes to them (tests that need images must subscribe; the others are not slowed down by the camera).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    tb3 = get_package_share_directory('turtlebot3_gazebo')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(tb3, 'worlds', 'empty_world.world')),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(tb3, 'models')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': ['-r -s -v2 --headless-rendering ', LaunchConfiguration('world')],
                'on_exit_shutdown': 'true',
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(tb3, 'launch', 'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(tb3, 'launch', 'spawn_turtlebot3.launch.py')),
            launch_arguments={
                'x_pose': LaunchConfiguration('x_pose'),
                'y_pose': LaunchConfiguration('y_pose'),
            }.items()),
    ])
