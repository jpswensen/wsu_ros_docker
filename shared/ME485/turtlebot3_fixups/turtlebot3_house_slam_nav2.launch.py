#!/usr/bin/env python3
"""ME485 Midterm: TurtleBot3 in the (closed) Gazebo House + SLAM + Nav2 + RViz, in one launch file.

Phase 1 - mapping (SLAM builds the map while Nav2 drives the robot):

    ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_slam_nav2.launch.py

Save the map with       ros2 run nav2_map_server map_saver_cli -f ~/my_map
(or the map_saver_python.py helper).

Phase 2 - navigation on the saved map (no SLAM; start the robot where it was when you started mapping):

    ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_slam_nav2.launch.py slam:=False map:=$HOME/my_map.yaml

Arguments: slam, map, x_pose, y_pose, gui (Gazebo window), rviz, params_file, use_sim_time, bond_timeout.
bond_timeout: Nav2's lifecycle managers shut the whole stack down when a server misses its heartbeat for this long
(4 s by default). A software-rendered simulation on a busy or small computer can starve Nav2 for that long, so it is
20 s here; 0 turns the heartbeat check off.
It is turtlebot3_house_closed.launch.py (simulator + robot) plus Nav2's bringup_launch.py (SLAM Toolbox or
map_server + AMCL, and the navigation servers) with the TurtleBot3 Nav2 parameters.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    here = os.path.dirname(os.path.abspath(__file__))
    nav2_bringup = get_package_share_directory('nav2_bringup')
    tb3_nav = get_package_share_directory('turtlebot3_navigation2')
    model = os.environ.get('TURTLEBOT3_MODEL', 'waffle')

    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz_config = os.path.join(tb3_nav, 'rviz', 'tb3_navigation2.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('slam', default_value='True', description='True: build a map with SLAM; False: localize on `map`.'),
        DeclareLaunchArgument('map', default_value='', description='Map yaml file (used when slam:=False).'),
        DeclareLaunchArgument('x_pose', default_value='-2.0'),
        DeclareLaunchArgument('y_pose', default_value='1.25'),
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo window.'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz.'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('bond_timeout', default_value='20.0',
                              description="Seconds Nav2's lifecycle managers wait for a server heartbeat (0 = never)."),
        DeclareLaunchArgument('params_file', default_value=os.path.join(tb3_nav, 'param', f'{model}.yaml'),
                              description='Nav2 parameters (copy and edit the default to tune the planner).'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(here, 'turtlebot3_house_closed.launch.py')),
            launch_arguments={
                'x_pose': LaunchConfiguration('x_pose'),
                'y_pose': LaunchConfiguration('y_pose'),
                'gui': LaunchConfiguration('gui'),
                'use_sim_time': use_sim_time,
            }.items()),
        GroupAction([
            # Applies to every node started below that declares it, i.e. Nav2's lifecycle managers.
            SetParameter('bond_timeout', ParameterValue(LaunchConfiguration('bond_timeout'), value_type=float)),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav2_bringup, 'launch', 'bringup_launch.py')),
                launch_arguments={
                    'slam': LaunchConfiguration('slam'),
                    'map': LaunchConfiguration('map'),
                    'use_sim_time': use_sim_time,
                    'params_file': LaunchConfiguration('params_file'),
                }.items()),
        ]),
        Node(
            condition=IfCondition(LaunchConfiguration('rviz')),
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'),
    ])
