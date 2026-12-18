#!/usr/bin/env python3
"""Generate a TurtleBot3 Waffle SDF with an RGB-D camera for Gazebo (gz sim).

The installed turtlebot3_gazebo Waffle model (found through the ROS package index, so it always matches
the installed TurtleBot3 version) is copied and modified:

* its camera is replaced by a gz-sim `rgbd_camera` sensor (RGB + depth + point cloud, RealSense R200
  style: 640x480, 15 Hz, 59 degree horizontal field of view), and
* a PosePublisher system is added so the exact simulator pose of the robot is published
  (`/model/<entity name>/pose`); the launch file bridges it to ROS as the ground-truth pose.

The sensor's gz topics are `<sensor name>/image`, `<sensor name>/depth_image`, `<sensor name>/points`
and `<sensor name>/camera_info`; config/rgbd_camera_bridge.yaml maps them to the ROS topic family
used by the RealSense R200 Gazebo model (/intel_realsense_r200_rgb/image_raw, ...).
"""
from __future__ import annotations

import argparse
import re
import xml.etree.ElementTree as ET
from pathlib import Path

DEFAULT_MODEL_NAME = 'turtlebot3_waffle_rgbd'


def default_source_dir() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory
    except ImportError as exc:
        raise SystemExit('ROS is not sourced (source /opt/ros/$ROS_DISTRO/setup.bash), so the installed '
                         'turtlebot3_gazebo package cannot be located. Or pass --source-model/--source-config.') from exc
    return Path(get_package_share_directory('turtlebot3_gazebo')) / 'models' / 'turtlebot3_waffle'


def text_element(parent: ET.Element, tag: str, text: str) -> ET.Element:
    element = ET.SubElement(parent, tag)
    element.text = text
    return element


def build_rgbd_sensor(args: argparse.Namespace) -> ET.Element:
    sensor = ET.Element('sensor', {'name': args.sensor_name, 'type': 'rgbd_camera'})
    text_element(sensor, 'always_on', 'true')
    text_element(sensor, 'visualize', str(args.visualize).lower())
    text_element(sensor, 'update_rate', str(args.update_rate))
    text_element(sensor, 'topic', args.sensor_name)
    text_element(sensor, 'gz_frame_id', args.frame_name)

    camera = ET.SubElement(sensor, 'camera', {'name': args.sensor_name})
    text_element(camera, 'horizontal_fov', str(args.horizontal_fov))
    image = ET.SubElement(camera, 'image')
    text_element(image, 'width', str(args.width))
    text_element(image, 'height', str(args.height))
    text_element(image, 'format', 'R8G8B8')
    clip = ET.SubElement(camera, 'clip')
    text_element(clip, 'near', str(args.near))
    text_element(clip, 'far', str(args.far))
    noise = ET.SubElement(camera, 'noise')
    text_element(noise, 'type', 'gaussian')
    text_element(noise, 'mean', '0.0')
    text_element(noise, 'stddev', str(args.noise_stddev))

    depth = ET.SubElement(camera, 'depth_camera')
    depth_clip = ET.SubElement(depth, 'clip')
    text_element(depth_clip, 'near', str(args.min_depth))
    text_element(depth_clip, 'far', str(args.max_depth))
    return sensor


def build_pose_publisher() -> ET.Element:
    plugin = ET.Element('plugin', {
        'filename': 'gz-sim-pose-publisher-system',
        'name': 'gz::sim::systems::PosePublisher',
    })
    text_element(plugin, 'publish_model_pose', 'true')
    text_element(plugin, 'publish_link_pose', 'false')
    text_element(plugin, 'publish_sensor_pose', 'false')
    text_element(plugin, 'publish_collision_pose', 'false')
    text_element(plugin, 'publish_visual_pose', 'false')
    text_element(plugin, 'use_pose_vector_msg', 'true')
    text_element(plugin, 'static_publisher', 'false')
    text_element(plugin, 'update_frequency', '30')
    return plugin


def find_camera_link(model: ET.Element) -> ET.Element:
    preferred_names = ['camera_rgb_frame', 'camera_rgb_optical_frame', 'camera_link']
    links = model.findall('link')
    for preferred_name in preferred_names:
        for link in links:
            if link.get('name') == preferred_name:
                return link
    raise RuntimeError('Could not find a camera link in the TurtleBot3 Waffle model.')


def make_rgbd_model(source_model: Path, output_model: Path, args: argparse.Namespace) -> None:
    tree = ET.parse(source_model)
    root = tree.getroot()
    model = root.find('model')
    if model is None:
        raise RuntimeError(f'No <model> element found in {source_model}')

    model.set('name', args.model_name)
    camera_link = find_camera_link(model)

    # The stock Waffle has a single 1080p camera: replace it with the RGB-D sensor.
    for sensor in list(camera_link.findall('sensor')):
        if sensor.get('type') in ('camera', 'rgbd_camera', 'depth_camera'):
            camera_link.remove(sensor)
    camera_link.append(build_rgbd_sensor(args))

    for plugin in list(model.findall('plugin')):
        if plugin.get('name') == 'gz::sim::systems::PosePublisher':
            model.remove(plugin)
    model.append(build_pose_publisher())

    ET.indent(tree, space='  ')
    output_model.parent.mkdir(parents=True, exist_ok=True)
    tree.write(output_model, encoding='utf-8', xml_declaration=False)


def write_model_config(source_config: Path, output_config: Path, model_name: str) -> None:
    if source_config.exists():
        config_text = source_config.read_text(encoding='utf-8')
        # The first <name> is the model's (later ones are authors).
        config_text = re.sub(r'<name>.*?</name>', f'<name>{model_name}</name>', config_text, count=1)
    else:
        config_text = f'''<?xml version="1.0"?>
<model>
  <name>{model_name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author><name>Generated locally</name></author>
  <description>TurtleBot3 Waffle with a gz-sim RGB-D camera.</description>
</model>
'''
    output_config.write_text(config_text, encoding='utf-8')


def parse_args() -> argparse.Namespace:
    project_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description='Generate a local TurtleBot3 Waffle SDF with an RGB-D camera.')
    parser.add_argument('--source-model', type=Path, default=None,
                        help='Waffle model.sdf to modify (default: the installed turtlebot3_gazebo one)')
    parser.add_argument('--source-config', type=Path, default=None,
                        help='Waffle model.config to copy (default: the installed turtlebot3_gazebo one)')
    parser.add_argument('--output-dir', type=Path, default=project_root / 'generated_models' / DEFAULT_MODEL_NAME)
    parser.add_argument('--model-name', default=DEFAULT_MODEL_NAME)
    parser.add_argument('--sensor-name', default='intel_realsense_r200',
                        help='sensor name = gz topic prefix; keep in sync with config/rgbd_camera_bridge.yaml')
    parser.add_argument('--frame-name', default='camera_rgb_frame')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--update-rate', type=float, default=15.0)
    parser.add_argument('--horizontal-fov', type=float, default=1.02974)
    parser.add_argument('--near', type=float, default=0.02)
    parser.add_argument('--far', type=float, default=20.0)
    parser.add_argument('--min-depth', type=float, default=0.1)
    parser.add_argument('--max-depth', type=float, default=20.0)
    parser.add_argument('--noise-stddev', type=float, default=0.007)
    parser.add_argument('--visualize', action='store_true')
    args = parser.parse_args()
    if args.source_model is None:
        args.source_model = default_source_dir() / 'model.sdf'
    if args.source_config is None:
        args.source_config = default_source_dir() / 'model.config'
    return args


def main() -> None:
    args = parse_args()
    if not args.source_model.exists():
        raise FileNotFoundError(f'Source model not found: {args.source_model}')

    output_model = args.output_dir / 'model.sdf'
    make_rgbd_model(args.source_model, output_model, args)
    write_model_config(args.source_config, args.output_dir / 'model.config', args.model_name)
    print(f'Generated RGB-D Waffle model: {output_model}')


if __name__ == '__main__':
    main()
