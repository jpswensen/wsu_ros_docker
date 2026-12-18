#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import json
import math
import signal
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Optional

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import TwistStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from tf2_msgs.msg import TFMessage


@dataclass
class PoseRecord:
    model_name: str
    pose_stamp_sec: float
    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float
    yaw: float


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(x_value: float, y_value: float, z_value: float, w_value: float) -> float:
    siny_cosp = 2.0 * (w_value * z_value + x_value * y_value)
    cosy_cosp = 1.0 - 2.0 * (y_value * y_value + z_value * z_value)
    return math.atan2(siny_cosp, cosy_cosp)


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


class RgbdExplorerCollector(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__('rgbd_explorer_collector')
        self.args = args
        self.bridge = CvBridge()
        self.output_dir = Path(args.output_dir).expanduser().resolve()
        self.rgb_dir = self.output_dir / 'rgb'
        self.depth_raw_dir = self.output_dir / 'depth_raw'
        self.depth_mm_dir = self.output_dir / 'depth_mm'
        self.rgb_dir.mkdir(parents=True, exist_ok=True)
        self.depth_raw_dir.mkdir(parents=True, exist_ok=True)
        self.depth_mm_dir.mkdir(parents=True, exist_ok=True)

        self.metadata_csv_file = (self.output_dir / 'metadata.csv').open('w', newline='', encoding='utf-8')
        self.metadata_jsonl_file = (self.output_dir / 'metadata.jsonl').open('w', encoding='utf-8')
        self.csv_writer = csv.DictWriter(self.metadata_csv_file, fieldnames=self.metadata_fields())
        self.csv_writer.writeheader()

        self.sample_count = 0
        self.last_saved_wall_time = 0.0
        self.last_saved_pose: Optional[PoseRecord] = None
        self.latest_pose: Optional[PoseRecord] = None
        self.latest_scan: Optional[LaserScan] = None
        self.selected_model_name: Optional[str] = None
        self.pose_warning_sent = False
        self.start_wall_time = time.monotonic()
        self.stop_requested = False
        self.closed = False
        self.rgb_camera_info: Optional[CameraInfo] = None
        self.depth_camera_info: Optional[CameraInfo] = None

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        # On ROS 2 Jazzy the TurtleBot3 takes geometry_msgs/TwistStamped on /cmd_vel.
        self.cmd_vel_pub = self.create_publisher(TwistStamped, args.cmd_vel_topic, 10)
        self.create_subscription(LaserScan, args.scan_topic, self.scan_callback, sensor_qos)
        # Exact simulator pose of the robot (gz-sim PosePublisher, bridged as a tf2_msgs/TFMessage).
        self.create_subscription(TFMessage, args.ground_truth_topic, self.ground_truth_callback, 10)
        self.create_subscription(CameraInfo, args.rgb_info_topic, self.rgb_info_callback, sensor_qos)
        self.create_subscription(CameraInfo, args.depth_info_topic, self.depth_info_callback, sensor_qos)

        self.rgb_sub = Subscriber(self, Image, args.rgb_topic, qos_profile=sensor_qos)
        self.depth_sub = Subscriber(self, Image, args.depth_topic, qos_profile=sensor_qos)
        self.sync = ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub],
            queue_size=args.sync_queue,
            slop=args.sync_slop,
        )
        self.sync.registerCallback(self.image_pair_callback)

        self.create_timer(args.control_period, self.control_tick)
        self.create_timer(args.status_period, self.status_tick)
        self.write_manifest()
        self.get_logger().info(f'Collecting dataset in {self.output_dir}')

    @staticmethod
    def metadata_fields() -> list[str]:
        return [
            'sample_id',
            'world_label',
            'model_name',
            'rgb_path',
            'depth_raw_path',
            'depth_mm_path',
            'rgb_stamp_sec',
            'depth_stamp_sec',
            'pose_stamp_sec',
            'x',
            'y',
            'z',
            'qx',
            'qy',
            'qz',
            'qw',
            'yaw',
        ]

    def write_manifest(self) -> None:
        manifest = {
            'created_wall_time': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
            'world_label': self.args.world_label,
            'topics': {
                'rgb': self.args.rgb_topic,
                'depth': self.args.depth_topic,
                'rgb_info': self.args.rgb_info_topic,
                'depth_info': self.args.depth_info_topic,
                'scan': self.args.scan_topic,
                'cmd_vel': self.args.cmd_vel_topic,
                'ground_truth': self.args.ground_truth_topic,
            },
            'collection': {
                'duration': self.args.duration,
                'capture_period': self.args.capture_period,
                'min_translation': self.args.min_translation,
                'min_yaw_deg': self.args.min_yaw_deg,
                'max_samples': self.args.max_samples,
                'pose_model': self.args.pose_model,
            },
            'controller': {
                'linear_speed': self.args.linear_speed,
                'angular_speed': self.args.angular_speed,
                'safety_distance': self.args.safety_distance,
                'clear_distance': self.args.clear_distance,
                'target_wall_distance': self.args.target_wall_distance,
            },
        }
        (self.output_dir / 'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')

    def rgb_info_callback(self, msg: CameraInfo) -> None:
        if self.rgb_camera_info is None:
            self.rgb_camera_info = msg
            self.write_camera_info()

    def depth_info_callback(self, msg: CameraInfo) -> None:
        if self.depth_camera_info is None:
            self.depth_camera_info = msg
            self.write_camera_info()

    def write_camera_info(self) -> None:
        payload = {}
        if self.rgb_camera_info is not None:
            payload['rgb'] = self.camera_info_to_dict(self.rgb_camera_info)
        if self.depth_camera_info is not None:
            payload['depth'] = self.camera_info_to_dict(self.depth_camera_info)
        if payload:
            (self.output_dir / 'camera_info.json').write_text(json.dumps(payload, indent=2), encoding='utf-8')

    @staticmethod
    def camera_info_to_dict(msg: CameraInfo) -> dict:
        return {
            'width': msg.width,
            'height': msg.height,
            'distortion_model': msg.distortion_model,
            'd': list(msg.d),
            'k': list(msg.k),
            'r': list(msg.r),
            'p': list(msg.p),
            'frame_id': msg.header.frame_id,
        }

    def scan_callback(self, msg: LaserScan) -> None:
        self.latest_scan = msg

    def ground_truth_callback(self, msg: TFMessage) -> None:
        names = [transform.child_frame_id for transform in msg.transforms]
        model_index = self.find_model_index(names)
        if model_index is None:
            if not self.pose_warning_sent:
                self.get_logger().warning(
                    f"Could not find pose model '{self.args.pose_model}' in the ground-truth poses: {names}")
                self.pose_warning_sent = True
            return

        transform = msg.transforms[model_index]
        position = transform.transform.translation
        orientation = transform.transform.rotation
        self.latest_pose = PoseRecord(
            model_name=names[model_index],
            # Simulation time at which the pose was sampled (same clock as the image stamps).
            pose_stamp_sec=stamp_to_sec(transform.header.stamp),
            x=position.x,
            y=position.y,
            z=position.z,
            qx=orientation.x,
            qy=orientation.y,
            qz=orientation.z,
            qw=orientation.w,
            yaw=quaternion_to_yaw(orientation.x, orientation.y, orientation.z, orientation.w),
        )

    def find_model_index(self, model_names: list[str]) -> Optional[int]:
        if self.selected_model_name in model_names:
            return model_names.index(self.selected_model_name)

        if self.args.pose_model != 'auto':
            if self.args.pose_model in model_names:
                self.selected_model_name = self.args.pose_model
                return model_names.index(self.args.pose_model)
            return None

        preferred_names = ['waffle', 'turtlebot3_waffle_rgbd', 'turtlebot3_waffle']
        for preferred_name in preferred_names:
            if preferred_name in model_names:
                self.selected_model_name = preferred_name
                return model_names.index(preferred_name)

        for model_name in model_names:
            lower_name = model_name.lower()
            if 'waffle' in lower_name or 'turtlebot' in lower_name:
                self.selected_model_name = model_name
                return model_names.index(model_name)
        return None

    def control_tick(self) -> None:
        if self.stop_requested:
            self.publish_stop()
            return

        elapsed = time.monotonic() - self.start_wall_time
        if self.args.duration > 0.0 and elapsed >= self.args.duration:
            self.request_stop(f'duration reached: {self.args.duration:.1f}s')
            return

        if self.args.max_samples > 0 and self.sample_count >= self.args.max_samples:
            self.request_stop(f'max samples reached: {self.args.max_samples}')
            return

        if self.latest_scan is None:
            self.publish_stop()
            return

        front_min = self.sector_min(0.0, math.radians(40.0))
        front_left_min = self.sector_min(math.radians(35.0), math.radians(35.0))
        front_right_min = self.sector_min(math.radians(-35.0), math.radians(35.0))
        right_min = self.sector_min(math.radians(-90.0), math.radians(45.0))

        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        twist = command.twist
        if front_min < self.args.safety_distance or front_left_min < self.args.safety_distance:
            twist.angular.z = self.args.angular_speed
        elif front_right_min < self.args.safety_distance:
            twist.linear.x = 0.04
            twist.angular.z = self.args.angular_speed * 0.7
        elif math.isfinite(right_min) and right_min < self.args.wall_detect_distance:
            wall_error = self.args.target_wall_distance - right_min
            twist.linear.x = self.args.linear_speed
            twist.angular.z = clamp(
                self.args.wall_gain * wall_error,
                -self.args.angular_speed,
                self.args.angular_speed,
            )
        elif front_min > self.args.clear_distance:
            twist.linear.x = self.args.linear_speed * 0.85
            twist.angular.z = -self.args.angular_speed * 0.25
        else:
            twist.angular.z = self.args.angular_speed * 0.5

        self.cmd_vel_pub.publish(command)

    def sector_min(self, center_angle: float, width: float) -> float:
        if self.latest_scan is None:
            return math.inf

        half_width = width * 0.5
        min_range = math.inf
        for range_index, range_value in enumerate(self.latest_scan.ranges):
            if not math.isfinite(range_value):
                continue
            if range_value < self.latest_scan.range_min or range_value > self.latest_scan.range_max:
                continue
            sample_angle = self.latest_scan.angle_min + range_index * self.latest_scan.angle_increment
            if abs(normalize_angle(sample_angle - center_angle)) <= half_width:
                min_range = min(min_range, range_value)
        return min_range

    def image_pair_callback(self, rgb_msg: Image, depth_msg: Image) -> None:
        if self.stop_requested or self.latest_pose is None:
            return
        if not self.should_save_sample():
            return

        sample_name = f'{self.sample_count:06d}'
        rgb_path = self.rgb_dir / f'{sample_name}.png'
        depth_raw_path = self.depth_raw_dir / f'{sample_name}.npy'
        depth_mm_path = self.depth_mm_dir / f'{sample_name}.png'

        try:
            rgb_image = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
            depth_image = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
        except CvBridgeError as exc:
            self.get_logger().warning(f'Could not convert image pair: {exc}')
            return

        depth_array = np.asarray(depth_image)
        depth_millimeters = self.depth_to_millimeters(depth_array)

        if not cv2.imwrite(str(rgb_path), rgb_image):
            self.get_logger().error(f'Could not write RGB image: {rgb_path}')
            return
        np.save(depth_raw_path, depth_array)
        if not cv2.imwrite(str(depth_mm_path), depth_millimeters):
            self.get_logger().error(f'Could not write depth image: {depth_mm_path}')
            return

        pose = self.latest_pose
        row = {
            'sample_id': sample_name,
            'world_label': self.args.world_label,
            'model_name': pose.model_name,
            'rgb_path': str(rgb_path.relative_to(self.output_dir)),
            'depth_raw_path': str(depth_raw_path.relative_to(self.output_dir)),
            'depth_mm_path': str(depth_mm_path.relative_to(self.output_dir)),
            'rgb_stamp_sec': f'{stamp_to_sec(rgb_msg.header.stamp):.9f}',
            'depth_stamp_sec': f'{stamp_to_sec(depth_msg.header.stamp):.9f}',
            'pose_stamp_sec': f'{pose.pose_stamp_sec:.9f}',
            'x': f'{pose.x:.9f}',
            'y': f'{pose.y:.9f}',
            'z': f'{pose.z:.9f}',
            'qx': f'{pose.qx:.9f}',
            'qy': f'{pose.qy:.9f}',
            'qz': f'{pose.qz:.9f}',
            'qw': f'{pose.qw:.9f}',
            'yaw': f'{pose.yaw:.9f}',
        }
        self.csv_writer.writerow(row)
        self.metadata_csv_file.flush()
        json_payload = dict(row)
        json_payload['pose'] = asdict(pose)
        self.metadata_jsonl_file.write(json.dumps(json_payload) + '\n')
        self.metadata_jsonl_file.flush()

        self.last_saved_wall_time = time.monotonic()
        self.last_saved_pose = pose
        self.sample_count += 1

        if self.sample_count % self.args.log_every == 0:
            self.get_logger().info(f'Saved {self.sample_count} RGBD samples')

    def depth_to_millimeters(self, depth_array: np.ndarray) -> np.ndarray:
        if np.issubdtype(depth_array.dtype, np.floating):
            depth_meters = depth_array.astype(np.float32)
            depth_mm = np.nan_to_num(depth_meters * 1000.0, nan=0.0, posinf=0.0, neginf=0.0)
        elif depth_array.dtype == np.uint16:
            if self.args.depth_units == 'meter':
                depth_mm = depth_array.astype(np.float32) * 1000.0
            else:
                depth_mm = depth_array.astype(np.float32)
        else:
            depth_mm = depth_array.astype(np.float32)
        return np.clip(depth_mm, 0.0, 65535.0).astype(np.uint16)

    def should_save_sample(self) -> bool:
        now_wall_time = time.monotonic()
        if now_wall_time - self.last_saved_wall_time < self.args.capture_period:
            return False
        if self.last_saved_pose is None or self.latest_pose is None:
            return True

        translation = math.hypot(
            self.latest_pose.x - self.last_saved_pose.x,
            self.latest_pose.y - self.last_saved_pose.y,
        )
        yaw_delta = abs(normalize_angle(self.latest_pose.yaw - self.last_saved_pose.yaw))
        return translation >= self.args.min_translation or yaw_delta >= math.radians(self.args.min_yaw_deg)

    def status_tick(self) -> None:
        elapsed = time.monotonic() - self.start_wall_time
        pose_status = 'pose ready' if self.latest_pose is not None else 'waiting for exact pose'
        scan_status = 'scan ready' if self.latest_scan is not None else 'waiting for scan'
        self.get_logger().info(
            f'elapsed={elapsed:.1f}s samples={self.sample_count} {pose_status}, {scan_status}')

    def request_stop(self, reason: str) -> None:
        if not self.stop_requested:
            self.get_logger().info(f'Stopping collection: {reason}')
        self.stop_requested = True
        self.publish_stop()

    def publish_stop(self) -> None:
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        self.cmd_vel_pub.publish(command)

    def close(self) -> None:
        if self.closed:
            return
        self.publish_stop()
        self.write_camera_info()
        self.metadata_csv_file.flush()
        self.metadata_jsonl_file.flush()
        self.metadata_csv_file.close()
        self.metadata_jsonl_file.close()
        self.closed = True
        self.get_logger().info(f'Finished with {self.sample_count} samples in {self.output_dir}')


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Explore a Gazebo TurtleBot3 world and collect RGBD frames with exact poses.')
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--duration', type=float, default=600.0)
    parser.add_argument('--world-label', default='unknown_world')
    parser.add_argument('--rgb-topic', default='/intel_realsense_r200_rgb/image_raw')
    parser.add_argument('--depth-topic', default='/intel_realsense_r200_depth/depth/image_raw')
    parser.add_argument('--rgb-info-topic', default='/intel_realsense_r200_rgb/camera_info')
    parser.add_argument('--depth-info-topic', default='/intel_realsense_r200_depth/depth/camera_info')
    parser.add_argument('--scan-topic', default='/scan')
    parser.add_argument('--cmd-vel-topic', default='/cmd_vel')
    parser.add_argument('--ground-truth-topic', default='/ground_truth/pose',
                        help='tf2_msgs/TFMessage with the exact simulator pose (child_frame_id = model name)')
    parser.add_argument('--pose-model', default='auto',
                        help="name of the robot entity in the ground-truth topic ('auto' picks the Waffle)")
    parser.add_argument('--capture-period', type=float, default=1.0)
    parser.add_argument('--min-translation', type=float, default=0.08)
    parser.add_argument('--min-yaw-deg', type=float, default=8.0)
    parser.add_argument('--max-samples', type=int, default=0)
    parser.add_argument('--sync-queue', type=int, default=20)
    parser.add_argument('--sync-slop', type=float, default=0.08)
    parser.add_argument('--depth-units', choices=['auto', 'meter', 'millimeter'], default='auto')
    parser.add_argument('--linear-speed', type=float, default=0.12)
    parser.add_argument('--angular-speed', type=float, default=0.65)
    parser.add_argument('--control-period', type=float, default=0.1)
    parser.add_argument('--safety-distance', type=float, default=0.42)
    parser.add_argument('--clear-distance', type=float, default=0.85)
    parser.add_argument('--target-wall-distance', type=float, default=0.65)
    parser.add_argument('--wall-detect-distance', type=float, default=1.25)
    parser.add_argument('--wall-gain', type=float, default=1.15)
    parser.add_argument('--status-period', type=float, default=10.0)
    parser.add_argument('--log-every', type=int, default=25)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    # Keep the ROS context valid on Ctrl-C so the robot can still be stopped and the files closed properly.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)  # `kill` behaves like Ctrl-C
    node = RgbdExplorerCollector(args)
    try:
        while rclpy.ok() and not node.stop_requested:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        node.get_logger().info('Interrupted by user')
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
