#!/usr/bin/env python3
"""TurtleBot3 in the Gazebo House world with the doorway blocked (ME485 Midterm Project).

This is turtlebot3_gazebo's turtlebot3_house.launch.py (Gazebo + robot + ROS bridges) with the world replaced by
turtlebot3_house_closed.world next to this file, so the robot cannot leave the house.  Same arguments:

    ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_closed.launch.py x_pose:=-2.0 y_pose:=1.25

Extra argument:  gui:=false  runs Gazebo without its window (e.g. on a slow computer or over SSH).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    here = os.path.dirname(os.path.abspath(__file__))
    tb3_share = get_package_share_directory('turtlebot3_gazebo')
    launch_file_dir = os.path.join(tb3_share, 'launch')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    world = LaunchConfiguration('world')

    gz_sim = os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('x_pose', default_value='-2.0'),
        DeclareLaunchArgument('y_pose', default_value='-0.5'),
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo window.'),
        DeclareLaunchArgument('world', default_value=os.path.join(here, 'turtlebot3_house_closed.world')),

        # Lets Gazebo find model://turtlebot3_house and the robot's meshes.
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(tb3_share, 'models')),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_sim),
            launch_arguments={'gz_args': ['-r -s -v2 ', world], 'on_exit_shutdown': 'true'}.items(),
            condition=IfCondition(gui)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_sim),
            # No window: let the camera and lidar render without a display.
            launch_arguments={'gz_args': ['-r -s -v2 --headless-rendering ', world],
                              'on_exit_shutdown': 'true'}.items(),
            condition=UnlessCondition(gui)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_sim),
            launch_arguments={'gz_args': '-g -v2 ', 'on_exit_shutdown': 'true'}.items(),
            condition=IfCondition(gui)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_file_dir, 'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': use_sim_time}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_file_dir, 'spawn_turtlebot3.launch.py')),
            launch_arguments={
                'x_pose': LaunchConfiguration('x_pose'),
                'y_pose': LaunchConfiguration('y_pose'),
            }.items()),
    ])
