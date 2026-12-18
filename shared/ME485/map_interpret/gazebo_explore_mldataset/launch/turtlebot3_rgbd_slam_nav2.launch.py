#!/usr/bin/env python3
"""RGB-D TurtleBot3 Waffle in a gz sim world + SLAM Toolbox + the full Nav2 stack (+ optional RViz).

Includes turtlebot3_rgbd_world.launch.py (simulator, robot, ROS bridges) and Nav2's bringup_launch.py with
slam:=True, using the TurtleBot3 Waffle Nav2 parameters that ship with turtlebot3_navigation2.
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
    project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
    nav2_bringup_share = get_package_share_directory('nav2_bringup')
    turtlebot3_navigation_share = get_package_share_directory('turtlebot3_navigation2')

    world = LaunchConfiguration('world')
    model_file = LaunchConfiguration('model_file')
    entity_name = LaunchConfiguration('entity_name')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    z_pose = LaunchConfiguration('z_pose')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')

    default_params = os.path.join(turtlebot3_navigation_share, 'param', 'waffle.yaml')
    rviz_config = os.path.join(turtlebot3_navigation_share, 'rviz', 'tb3_navigation2.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('world'),
        DeclareLaunchArgument('model_file'),
        DeclareLaunchArgument('entity_name', default_value='waffle'),
        DeclareLaunchArgument('x_pose', default_value='-2.0'),
        DeclareLaunchArgument('y_pose', default_value='1.25'),
        DeclareLaunchArgument('z_pose', default_value='0.01'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Launch RViz for live scan/map visualization.'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_composition', default_value='False'),
        DeclareLaunchArgument('use_respawn', default_value='False'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('bond_timeout', default_value='20.0',
                              description="Seconds Nav2's lifecycle managers wait for a server heartbeat (0 = never)."),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(project_root, 'launch', 'turtlebot3_rgbd_world.launch.py')),
            launch_arguments={
                'world': world,
                'model_file': model_file,
                'entity_name': entity_name,
                'x_pose': x_pose,
                'y_pose': y_pose,
                'z_pose': z_pose,
                'gui': gui,
                'use_sim_time': use_sim_time,
            }.items()),
        GroupAction([
            # Nav2 stops everything when a server misses its 4 s heartbeat; software rendering can starve it that long.
            SetParameter('bond_timeout', ParameterValue(LaunchConfiguration('bond_timeout'), value_type=float)),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')),
                launch_arguments={
                    'slam': 'True',
                    'use_sim_time': use_sim_time,
                    'params_file': params_file,
                    'autostart': autostart,
                    'use_composition': use_composition,
                    'use_respawn': use_respawn,
                    'log_level': log_level,
                }.items()),
        ]),
        Node(
            condition=IfCondition(rviz),
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'),
    ])
