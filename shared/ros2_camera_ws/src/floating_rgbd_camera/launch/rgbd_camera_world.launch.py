"""Launch Gazebo (gz sim) with the floating RGBD camera and its spheres."""

import os
import shutil
import tempfile

from ament_index_python.packages import get_package_share_directory
from floating_rgbd_camera import world_builder
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Default sphere positions at various depths for depth testing
DEFAULT_POSITIONS = (
    '[[1.5,-0.3,0.0],[1.8,0.3,0.2],[2.0,0.0,-0.2],[3.0,-0.5,0.0],'
    '[3.5,0.5,0.3],[4.0,0.0,-0.3],[3.2,-0.2,0.4],[5.0,-0.8,0.0],'
    '[6.0,0.8,0.5],[7.0,0.0,-0.5],[5.5,0.4,0.2],[6.5,-0.6,-0.2]]')


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('floating_rgbd_camera')

    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    gui_pose = [float(cfg(f'gui_camera_{k}'))
                for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')]
    sdf = world_builder.build_world(
        num_spheres=int(cfg('num_spheres')),
        sphere_radius=float(cfg('sphere_radius')),
        sphere_distance=float(cfg('sphere_distance')),
        random_spheres=world_builder.parse_bool(cfg('random_spheres')),
        sphere_positions=cfg('sphere_positions'),
        camera_update_rate=float(cfg('camera_update_rate')),
        intrinsics_file=cfg('intrinsics_file'),
        camera_initial_pose=cfg('camera_initial_pose'),
        depth_min_range=float(cfg('depth_min_range')),
        depth_max_range=float(cfg('depth_max_range')),
        gui_camera_pose=gui_pose)

    world_dir = tempfile.mkdtemp(prefix='floating_rgbd_camera_')
    world_path = os.path.join(world_dir, f'{world_builder.WORLD_NAME}.sdf')
    with open(world_path, 'w') as f:
        f.write(sdf)

    headless = world_builder.resolve_headless(cfg('headless'), os.environ)
    # Closing the Gazebo window (or a server crash) ends the whole launch.
    server_cmd = ['gz', 'sim', '-r', '-s', '-v', '2']
    if headless and not (os.environ.get('DISPLAY')
                         or os.environ.get('WAYLAND_DISPLAY')):
        # No display to render on: let the server render with EGL.
        server_cmd.append('--headless-rendering')
    actions = [ExecuteProcess(cmd=server_cmd + [world_path], output='screen',
                              on_exit=[Shutdown()])]
    if not headless:
        actions.append(ExecuteProcess(cmd=['gz', 'sim', '-g', '-v', '2'],
                                      output='screen', on_exit=[Shutdown()]))

    actions += [
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='rgbd_camera_bridge',
            output='screen',
            parameters=[{'config_file': os.path.join(
                pkg_share, 'config', 'rgbd_camera_bridge.yaml')}],
            arguments=[f'/world/{world_builder.WORLD_NAME}/set_pose'
                       '@ros_gz_interfaces/srv/SetEntityPose'],
        ),
        Node(
            package='floating_rgbd_camera',
            executable='depth_points_optical.py',
            output='screen',
        ),
        Node(
            package='floating_rgbd_camera',
            executable='rgbd_camera_controller.py',
            output='screen',
            parameters=[{
                'camera_update_rate': ParameterValue(
                    LaunchConfiguration('camera_update_rate'), value_type=str),
                'camera_initial_pose': ParameterValue(
                    LaunchConfiguration('camera_initial_pose'), value_type=str),
                'camera_initial_velocity': ParameterValue(
                    LaunchConfiguration('camera_initial_velocity'),
                    value_type=str),
            }],
        ),
        RegisterEventHandler(OnShutdown(
            on_shutdown=lambda *_: shutil.rmtree(world_dir, ignore_errors=True))),
    ]
    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory('floating_rgbd_camera')
    intrinsics_default = os.path.join(pkg_share, 'config',
                                      'rgbd_camera_intrinsics.yaml')

    def arg(name, default, description=''):
        return DeclareLaunchArgument(name, default_value=default,
                                     description=description)

    return LaunchDescription([
        arg('num_spheres', '12'),
        arg('sphere_radius', '0.05'),
        arg('sphere_distance', '3.0'),
        arg('random_spheres', 'False',
            'Use random grid layout (True) or explicit positions (False)'),
        arg('sphere_positions', DEFAULT_POSITIONS,
            'YAML string of sphere positions when random_spheres=False'),
        arg('camera_update_rate', '30.0'),
        arg('intrinsics_file', intrinsics_default),
        arg('camera_initial_pose', '[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]',
            'Camera pose [x,y,z,angle,ax,ay,az] in axis-angle format '
            '(optical frame)'),
        arg('camera_initial_velocity', '[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]'),
        arg('headless', 'auto',
            'true: run only the Gazebo server (no GUI window, no X display '
            'needed); false: also open the Gazebo GUI; auto: headless when '
            'no DISPLAY is set'),

        # Depth camera parameters
        arg('depth_min_range', '0.1',
            'Minimum depth sensing range in meters'),
        arg('depth_max_range', '10.0',
            'Maximum depth sensing range in meters'),

        # Gazebo GUI camera (viewport) settings
        arg('gui_camera_x', '0.0',
            'Gazebo GUI camera X position (world frame)'),
        arg('gui_camera_y', '0.0',
            'Gazebo GUI camera Y position (world frame)'),
        arg('gui_camera_z', '-7.0',
            'Gazebo GUI camera Z position (world frame)'),
        arg('gui_camera_roll', '0.0', 'Gazebo GUI camera roll (radians)'),
        arg('gui_camera_pitch', '-1.5707963268',
            'Gazebo GUI camera pitch (radians)'),
        arg('gui_camera_yaw', '1.5707963268',
            'Gazebo GUI camera yaw (radians)'),

        OpaqueFunction(function=_launch_setup),
    ])
