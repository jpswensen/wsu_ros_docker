#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import json
import math
import random
import signal
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Optional

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Quaternion, TwistStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from scipy.cluster.vq import kmeans2
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener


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


@dataclass
class FrontierGoal:
    x: float
    y: float
    yaw: float
    size_cells: int
    score: float
    distance: float
    source: str = 'frontier'


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(x_value: float, y_value: float, z_value: float, w_value: float) -> float:
    siny_cosp = 2.0 * (w_value * z_value + x_value * y_value)
    cosy_cosp = 1.0 - 2.0 * (y_value * y_value + z_value * z_value)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quaternion(yaw: float) -> Quaternion:
    quaternion = Quaternion()
    quaternion.z = math.sin(yaw * 0.5)
    quaternion.w = math.cos(yaw * 0.5)
    return quaternion


def origin_yaw(map_msg: OccupancyGrid) -> float:
    orientation = map_msg.info.origin.orientation
    return quaternion_to_yaw(orientation.x, orientation.y, orientation.z, orientation.w)


def cell_to_world(map_msg: OccupancyGrid, col: float, row: float) -> tuple[float, float]:
    resolution = map_msg.info.resolution
    local_x = (col + 0.5) * resolution
    local_y = (row + 0.5) * resolution
    yaw = origin_yaw(map_msg)
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    origin = map_msg.info.origin.position
    world_x = origin.x + cos_yaw * local_x - sin_yaw * local_y
    world_y = origin.y + sin_yaw * local_x + cos_yaw * local_y
    return world_x, world_y


class FrontierNav2RgbdCollector(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__(
            'frontier_nav2_rgbd_collector',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, args.use_sim_time)],
        )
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
        self.latest_map: Optional[OccupancyGrid] = None
        self.selected_model_name: Optional[str] = None
        self.pose_warning_sent = False
        self.map_warning_time = 0.0
        self.tf_warning_time = 0.0
        self.start_wall_time = time.monotonic()
        self.stop_requested = False
        self.closed = False
        self.rgb_camera_info: Optional[CameraInfo] = None
        self.depth_camera_info: Optional[CameraInfo] = None
        self.active_goal: Optional[FrontierGoal] = None
        self.goal_handle = None
        self.goal_sent_wall_time = 0.0
        self.blacklisted_goals: list[tuple[float, float, float]] = []
        self.visited_goals: list[tuple[float, float, float]] = []
        self.no_frontier_since: Optional[float] = None
        self.latest_frontier_count = 0
        self.patrol_rng = random.Random(self.args.patrol_seed)
        self.in_patrol_mode = False

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        # On ROS 2 Jazzy the TurtleBot3 takes geometry_msgs/TwistStamped on /cmd_vel.
        self.cmd_vel_pub = self.create_publisher(TwistStamped, args.cmd_vel_topic, 10)
        self.create_subscription(OccupancyGrid, args.map_topic, self.map_callback, map_qos)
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

        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, args.navigate_action)

        self.create_timer(args.exploration_period, self.exploration_tick)
        self.create_timer(args.status_period, self.status_tick)
        self.write_manifest()
        self.get_logger().info(f'Collecting frontier/Nav2 dataset in {self.output_dir}')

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
            'map_x',
            'map_y',
            'map_yaw',
            'nav_goal_x',
            'nav_goal_y',
            'nav_goal_yaw',
            'frontier_size_cells',
            'frontier_score',
        ]

    def write_manifest(self) -> None:
        manifest = {
            'created_wall_time': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
            'mode': 'slam_nav2_frontier',
            'world_label': self.args.world_label,
            'topics': {
                'rgb': self.args.rgb_topic,
                'depth': self.args.depth_topic,
                'rgb_info': self.args.rgb_info_topic,
                'depth_info': self.args.depth_info_topic,
                'map': self.args.map_topic,
                'cmd_vel': self.args.cmd_vel_topic,
                'ground_truth': self.args.ground_truth_topic,
                'navigate_action': self.args.navigate_action,
            },
            'frames': {
                'map_frame': self.args.map_frame,
                'base_frame': self.args.base_frame,
            },
            'collection': {
                'duration': self.args.duration,
                'capture_period': self.args.capture_period,
                'min_translation': self.args.min_translation,
                'min_yaw_deg': self.args.min_yaw_deg,
                'max_samples': self.args.max_samples,
                'pose_model': self.args.pose_model,
            },
            'frontier_exploration': {
                'free_threshold': self.args.free_threshold,
                'occupied_threshold': self.args.occupied_threshold,
                'min_frontier_cells': self.args.min_frontier_cells,
                'obstacle_padding_cells': self.args.obstacle_padding_cells,
                'min_goal_distance': self.args.min_goal_distance,
                'max_goal_distance': self.args.max_goal_distance,
                'goal_timeout': self.args.goal_timeout,
                'cluster_method': self.args.cluster_method,
                'kmeans_k': self.args.kmeans_k,
                'selection_mode': self.args.selection_mode,
                'nearest_throwaway_distance': self.args.nearest_throwaway_distance,
            },
            'patrol': {
                'enabled': self.args.patrol_mode,
                'entry_delay': self.args.patrol_entry_delay,
                'min_distance': self.args.patrol_min_distance,
                'max_distance': self.args.patrol_max_distance,
                'sample_count': self.args.patrol_sample_count,
                'history': self.args.patrol_history,
                'seed': self.args.patrol_seed,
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

    def map_callback(self, msg: OccupancyGrid) -> None:
        self.latest_map = msg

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

    def exploration_tick(self) -> None:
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

        self.prune_goal_memory()

        if self.latest_map is None:
            self.throttled_warning('map', f'Waiting for {self.args.map_topic}')
            return

        robot_pose = self.lookup_robot_map_pose()
        if robot_pose is None:
            return

        if not self.nav_client.wait_for_server(timeout_sec=0.05):
            self.throttled_warning('nav', f'Waiting for Nav2 action server {self.args.navigate_action}')
            return

        if self.active_goal is not None:
            if time.monotonic() - self.goal_sent_wall_time > self.args.goal_timeout:
                self.get_logger().warning('Nav2 goal timed out; canceling and blacklisting this frontier')
                self.blacklist_goal(self.active_goal)
                self.cancel_active_goal()
                return
            # Dynamic re-planning: if a significantly better frontier has appeared, preempt.
            if self.active_goal.source == 'frontier' and self.args.replan_score_gain > 0.0:
                frontiers = self.extract_frontiers(robot_pose)
                if frontiers and frontiers[0].score > self.active_goal.score + self.args.replan_score_gain:
                    self.get_logger().info(
                        f'Preempting frontier goal (score {self.active_goal.score:.2f}) '
                        f'for better frontier (score {frontiers[0].score:.2f})'
                    )
                    self.cancel_active_goal()
                    self.send_nav_goal(frontiers[0])
            return

        frontiers = self.extract_frontiers(robot_pose)
        self.latest_frontier_count = len(frontiers)
        if frontiers:
            self.no_frontier_since = None
            if self.in_patrol_mode:
                self.get_logger().info('New frontiers detected; leaving patrol mode')
                self.in_patrol_mode = False
            self.send_nav_goal(frontiers[0])
            return

        if self.no_frontier_since is None:
            self.no_frontier_since = time.monotonic()
        no_frontier_time = time.monotonic() - self.no_frontier_since

        if self.args.stop_when_no_frontiers and no_frontier_time >= self.args.no_frontier_patience:
            self.request_stop('no reachable frontiers remain')
            return

        if not self.args.patrol_mode:
            return

        if no_frontier_time < self.args.patrol_entry_delay:
            return

        patrol_goal = self.select_patrol_goal(robot_pose)
        if patrol_goal is None:
            self.throttled_warning('patrol', 'Patrol mode active but no reachable free cells found')
            return

        if not self.in_patrol_mode:
            self.get_logger().info(
                f'Entering patrol mode after {no_frontier_time:.1f}s without frontiers')
            self.in_patrol_mode = True
        self.send_nav_goal(patrol_goal)

    def throttled_warning(self, key: str, message: str) -> None:
        now = time.monotonic()
        attr_name = f'{key}_warning_time'
        last_time = getattr(self, attr_name, 0.0)
        if now - last_time >= 10.0:
            self.get_logger().warning(message)
            setattr(self, attr_name, now)

    def lookup_robot_map_pose(self) -> Optional[tuple[float, float, float]]:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.args.map_frame,
                self.args.base_frame,
                Time(),
                timeout=Duration(seconds=0.05),
            )
        except TransformException as exc:
            self.throttled_warning('tf', f'Waiting for TF {self.args.map_frame}->{self.args.base_frame}: {exc}')
            return None

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = quaternion_to_yaw(rotation.x, rotation.y, rotation.z, rotation.w)
        return translation.x, translation.y, yaw

    def extract_frontiers(self, robot_pose: tuple[float, float, float]) -> list[FrontierGoal]:
        map_msg = self.latest_map
        if map_msg is None or map_msg.info.width == 0 or map_msg.info.height == 0:
            return []

        width = map_msg.info.width
        height = map_msg.info.height
        grid = np.asarray(map_msg.data, dtype=np.int16).reshape((height, width))
        free_mask = np.logical_and(grid >= 0, grid <= self.args.free_threshold)
        unknown_mask = grid == -1
        occupied_mask = grid >= self.args.occupied_threshold

        neighbor_kernel = np.ones((3, 3), dtype=np.uint8)
        unknown_neighbors = cv2.dilate(unknown_mask.astype(np.uint8), neighbor_kernel, iterations=1).astype(bool)
        frontier_mask = np.logical_and(free_mask, unknown_neighbors)

        if self.args.obstacle_padding_cells > 0:
            kernel_size = self.args.obstacle_padding_cells * 2 + 1
            obstacle_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))
            occupied_near = cv2.dilate(occupied_mask.astype(np.uint8), obstacle_kernel, iterations=1).astype(bool)
            frontier_mask = np.logical_and(frontier_mask, np.logical_not(occupied_near))

        if not np.any(frontier_mask):
            return []

        if self.args.cluster_method == 'kmeans':
            goals = self.cluster_frontiers_kmeans(map_msg, frontier_mask, unknown_mask, robot_pose)
        else:
            goals = self.cluster_frontiers_components(map_msg, frontier_mask, unknown_mask, robot_pose)

        if self.args.selection_mode == 'nearest':
            throwaway = max(self.args.nearest_throwaway_distance, 0.0)
            goals = [goal for goal in goals if goal.distance >= throwaway]
            goals.sort(key=lambda goal: goal.distance)
        else:
            goals.sort(key=lambda goal: goal.score, reverse=True)
        return goals

    def cluster_frontiers_components(
        self,
        map_msg: OccupancyGrid,
        frontier_mask: np.ndarray,
        unknown_mask: np.ndarray,
        robot_pose: tuple[float, float, float],
    ) -> list[FrontierGoal]:
        component_count, labels, stats, centroids = cv2.connectedComponentsWithStats(
            frontier_mask.astype(np.uint8),
            connectivity=8,
        )

        robot_x, robot_y, _ = robot_pose
        goals: list[FrontierGoal] = []
        for label in range(1, component_count):
            size_cells = int(stats[label, cv2.CC_STAT_AREA])
            if size_cells < self.args.min_frontier_cells:
                continue

            rows, cols = np.where(labels == label)
            if len(rows) == 0:
                continue

            centroid_col, centroid_row = centroids[label]
            centered_distances = np.square(cols - centroid_col) + np.square(rows - centroid_row)
            selected_index = int(np.argmin(centered_distances))
            goal_row = float(rows[selected_index])
            goal_col = float(cols[selected_index])
            goal_x, goal_y = cell_to_world(map_msg, goal_col, goal_row)
            distance = math.hypot(goal_x - robot_x, goal_y - robot_y)

            if distance < self.args.min_goal_distance:
                continue
            if self.args.max_goal_distance > 0.0 and distance > self.args.max_goal_distance:
                continue
            if self.is_goal_in_memory(goal_x, goal_y):
                continue

            unknown_yaw = self.frontier_unknown_yaw(map_msg, labels, label, unknown_mask, goal_x, goal_y)
            travel_yaw = math.atan2(goal_y - robot_y, goal_x - robot_x)
            yaw = unknown_yaw if unknown_yaw is not None else travel_yaw
            information_score = size_cells * map_msg.info.resolution * self.args.frontier_size_weight
            distance_penalty = distance * self.args.frontier_distance_weight
            score = information_score - distance_penalty
            goals.append(FrontierGoal(goal_x, goal_y, yaw, size_cells, score, distance, 'frontier'))
        return goals

    def cluster_frontiers_kmeans(
        self,
        map_msg: OccupancyGrid,
        frontier_mask: np.ndarray,
        unknown_mask: np.ndarray,
        robot_pose: tuple[float, float, float],
    ) -> list[FrontierGoal]:
        rows, cols = np.where(frontier_mask)
        point_count = int(rows.size)
        if point_count < max(self.args.min_frontier_cells, 1):
            return []

        k = max(1, min(self.args.kmeans_k, point_count))
        points = np.column_stack((cols.astype(np.float64), rows.astype(np.float64)))
        try:
            centroids, assignments = kmeans2(points, k, minit='++', seed=0)
        except Exception:
            try:
                centroids, assignments = kmeans2(points, k, minit='points', seed=0)
            except Exception as exc:
                self.get_logger().warning(f'kmeans2 failed ({exc}); falling back to connected components')
                return self.cluster_frontiers_components(map_msg, frontier_mask, unknown_mask, robot_pose)

        robot_x, robot_y, _ = robot_pose
        goals: list[FrontierGoal] = []
        for cluster_index in range(centroids.shape[0]):
            member_mask = assignments == cluster_index
            cluster_size = int(np.sum(member_mask))
            if cluster_size < self.args.min_frontier_cells:
                continue
            cluster_cols = cols[member_mask]
            cluster_rows = rows[member_mask]
            centroid_col = float(centroids[cluster_index, 0])
            centroid_row = float(centroids[cluster_index, 1])
            centered_distances = np.square(cluster_cols - centroid_col) + np.square(cluster_rows - centroid_row)
            selected_index = int(np.argmin(centered_distances))
            goal_row = float(cluster_rows[selected_index])
            goal_col = float(cluster_cols[selected_index])
            goal_x, goal_y = cell_to_world(map_msg, goal_col, goal_row)
            distance = math.hypot(goal_x - robot_x, goal_y - robot_y)

            if distance < self.args.min_goal_distance:
                continue
            if self.args.max_goal_distance > 0.0 and distance > self.args.max_goal_distance:
                continue
            if self.is_goal_in_memory(goal_x, goal_y):
                continue

            cluster_label_grid = np.zeros_like(frontier_mask, dtype=np.int32)
            cluster_label_grid[cluster_rows, cluster_cols] = 1
            unknown_yaw = self.frontier_unknown_yaw(map_msg, cluster_label_grid, 1, unknown_mask, goal_x, goal_y)
            travel_yaw = math.atan2(goal_y - robot_y, goal_x - robot_x)
            yaw = unknown_yaw if unknown_yaw is not None else travel_yaw
            information_score = cluster_size * map_msg.info.resolution * self.args.frontier_size_weight
            distance_penalty = distance * self.args.frontier_distance_weight
            score = information_score - distance_penalty
            goals.append(FrontierGoal(goal_x, goal_y, yaw, cluster_size, score, distance, 'frontier'))
        return goals

    def select_patrol_goal(self, robot_pose: tuple[float, float, float]) -> Optional[FrontierGoal]:
        map_msg = self.latest_map
        if map_msg is None or map_msg.info.width == 0 or map_msg.info.height == 0:
            return None

        width = map_msg.info.width
        height = map_msg.info.height
        grid = np.asarray(map_msg.data, dtype=np.int16).reshape((height, width))
        free_mask = np.logical_and(grid >= 0, grid <= self.args.free_threshold)
        occupied_mask = grid >= self.args.occupied_threshold

        if self.args.obstacle_padding_cells > 0:
            kernel_size = self.args.obstacle_padding_cells * 2 + 1
            obstacle_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))
            occupied_near = cv2.dilate(occupied_mask.astype(np.uint8), obstacle_kernel, iterations=1).astype(bool)
            free_mask = np.logical_and(free_mask, np.logical_not(occupied_near))

        rows, cols = np.where(free_mask)
        if rows.size == 0:
            return None

        robot_x, robot_y, _ = robot_pose
        sample_count = min(self.args.patrol_sample_count, int(rows.size))
        sample_indices = self.patrol_rng.sample(range(int(rows.size)), sample_count)

        best_candidate: Optional[FrontierGoal] = None
        best_metric = -math.inf
        patrol_min = max(self.args.patrol_min_distance, self.args.min_goal_distance)
        patrol_max = self.args.patrol_max_distance if self.args.patrol_max_distance > 0.0 else math.inf

        for sample_index in sample_indices:
            row_value = float(rows[sample_index])
            col_value = float(cols[sample_index])
            world_x, world_y = cell_to_world(map_msg, col_value, row_value)
            distance = math.hypot(world_x - robot_x, world_y - robot_y)
            if distance < patrol_min or distance > patrol_max:
                continue
            if self.is_goal_in_memory(world_x, world_y):
                continue

            visited_penalty = 0.0
            for stored_x, stored_y, _ in self.visited_goals[-self.args.patrol_history:]:
                visited_penalty -= 1.0 / (1.0 + math.hypot(world_x - stored_x, world_y - stored_y))
            metric = distance + visited_penalty + self.patrol_rng.uniform(0.0, 0.25)
            if metric > best_metric:
                best_metric = metric
                best_candidate = FrontierGoal(
                    world_x,
                    world_y,
                    math.atan2(world_y - robot_y, world_x - robot_x),
                    0,
                    metric,
                    distance,
                    'patrol',
                )

        if best_candidate is None:
            self.visited_goals = []
        return best_candidate

    def frontier_unknown_yaw(
        self,
        map_msg: OccupancyGrid,
        labels: np.ndarray,
        label: int,
        unknown_mask: np.ndarray,
        goal_x: float,
        goal_y: float,
    ) -> Optional[float]:
        cluster_mask = labels == label
        neighbor_kernel = np.ones((3, 3), dtype=np.uint8)
        adjacent_unknown = np.logical_and(
            unknown_mask,
            cv2.dilate(cluster_mask.astype(np.uint8), neighbor_kernel, iterations=1).astype(bool),
        )
        unknown_rows, unknown_cols = np.where(adjacent_unknown)
        if len(unknown_rows) == 0:
            return None
        unknown_col = float(np.mean(unknown_cols))
        unknown_row = float(np.mean(unknown_rows))
        unknown_x, unknown_y = cell_to_world(map_msg, unknown_col, unknown_row)
        return math.atan2(unknown_y - goal_y, unknown_x - goal_x)

    def is_goal_in_memory(self, x_value: float, y_value: float) -> bool:
        for stored_x, stored_y, _ in self.blacklisted_goals:
            if math.hypot(x_value - stored_x, y_value - stored_y) <= self.args.blacklist_radius:
                return True
        for stored_x, stored_y, _ in self.visited_goals:
            if math.hypot(x_value - stored_x, y_value - stored_y) <= self.args.visited_radius:
                return True
        return False

    def prune_goal_memory(self) -> None:
        now = time.monotonic()
        self.blacklisted_goals = [
            goal for goal in self.blacklisted_goals
            if now - goal[2] <= self.args.blacklist_timeout
        ]

    def blacklist_goal(self, goal: FrontierGoal) -> None:
        self.blacklisted_goals.append((goal.x, goal.y, time.monotonic()))

    def mark_goal_visited(self, goal: FrontierGoal) -> None:
        self.visited_goals.append((goal.x, goal.y, time.monotonic()))

    def send_nav_goal(self, frontier_goal: FrontierGoal) -> None:
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = self.args.map_frame
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = frontier_goal.x
        goal_msg.pose.pose.position.y = frontier_goal.y
        goal_msg.pose.pose.orientation = yaw_to_quaternion(frontier_goal.yaw)

        self.active_goal = frontier_goal
        self.goal_handle = None
        self.goal_sent_wall_time = time.monotonic()
        future = self.nav_client.send_goal_async(goal_msg)
        future.add_done_callback(self.goal_response_callback)
        self.get_logger().info(
            f'Sent {frontier_goal.source} goal x={frontier_goal.x:.2f} y={frontier_goal.y:.2f} '
            f'size={frontier_goal.size_cells} score={frontier_goal.score:.2f}')

    def goal_response_callback(self, future) -> None:
        goal = self.active_goal
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().warning(f'Nav2 goal send failed: {exc}')
            if goal is not None:
                self.blacklist_goal(goal)
            self.active_goal = None
            self.goal_handle = None
            return

        if not goal_handle.accepted:
            self.get_logger().warning('Nav2 rejected frontier goal')
            if goal is not None:
                self.blacklist_goal(goal)
            self.active_goal = None
            self.goal_handle = None
            return

        self.goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.goal_result_callback)

    def goal_result_callback(self, future) -> None:
        goal = self.active_goal
        try:
            result = future.result()
            status = result.status
        except Exception as exc:
            self.get_logger().warning(f'Nav2 goal result failed: {exc}')
            status = GoalStatus.STATUS_ABORTED

        if goal is not None:
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info('Frontier goal reached')
                self.mark_goal_visited(goal)
            else:
                self.get_logger().warning(f'Frontier goal ended with status {status}; blacklisting')
                self.blacklist_goal(goal)

        self.active_goal = None
        self.goal_handle = None

    def cancel_active_goal(self) -> None:
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.active_goal = None
        self.goal_handle = None
        self.publish_stop()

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
        map_pose = self.lookup_robot_map_pose()
        active_goal = self.active_goal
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
            'map_x': '' if map_pose is None else f'{map_pose[0]:.9f}',
            'map_y': '' if map_pose is None else f'{map_pose[1]:.9f}',
            'map_yaw': '' if map_pose is None else f'{map_pose[2]:.9f}',
            'nav_goal_x': '' if active_goal is None else f'{active_goal.x:.9f}',
            'nav_goal_y': '' if active_goal is None else f'{active_goal.y:.9f}',
            'nav_goal_yaw': '' if active_goal is None else f'{active_goal.yaw:.9f}',
            'frontier_size_cells': '' if active_goal is None else str(active_goal.size_cells),
            'frontier_score': '' if active_goal is None else f'{active_goal.score:.9f}',
        }
        self.csv_writer.writerow(row)
        self.metadata_csv_file.flush()
        json_payload = dict(row)
        json_payload['pose'] = asdict(pose)
        if active_goal is not None:
            json_payload['active_frontier_goal'] = asdict(active_goal)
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
        map_status = 'map ready' if self.latest_map is not None else 'waiting for map'
        goal_status = 'no active goal' if self.active_goal is None else (
            f'goal=({self.active_goal.x:.2f}, {self.active_goal.y:.2f})')
        self.get_logger().info(
            f'elapsed={elapsed:.1f}s samples={self.sample_count} frontiers={self.latest_frontier_count} '
            f'{pose_status}, {map_status}, {goal_status}')

    def request_stop(self, reason: str) -> None:
        if not self.stop_requested:
            self.get_logger().info(f'Stopping collection: {reason}')
        self.stop_requested = True
        self.cancel_active_goal()
        self.publish_stop()

    def publish_stop(self) -> None:
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        self.cmd_vel_pub.publish(command)

    def close(self) -> None:
        if self.closed:
            return
        self.cancel_active_goal()
        self.write_camera_info()
        self.metadata_csv_file.flush()
        self.metadata_jsonl_file.flush()
        self.metadata_csv_file.close()
        self.metadata_jsonl_file.close()
        self.closed = True
        self.get_logger().info(f'Finished with {self.sample_count} samples in {self.output_dir}')


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Use SLAM/Nav2 frontier exploration while collecting RGBD frames and exact Gazebo poses.')
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--duration', type=float, default=600.0)
    parser.add_argument('--world-label', default='unknown_world')
    parser.add_argument('--rgb-topic', default='/intel_realsense_r200_rgb/image_raw')
    parser.add_argument('--depth-topic', default='/intel_realsense_r200_depth/depth/image_raw')
    parser.add_argument('--rgb-info-topic', default='/intel_realsense_r200_rgb/camera_info')
    parser.add_argument('--depth-info-topic', default='/intel_realsense_r200_depth/depth/camera_info')
    parser.add_argument('--map-topic', default='/map')
    parser.add_argument('--cmd-vel-topic', default='/cmd_vel')
    parser.add_argument('--ground-truth-topic', default='/ground_truth/pose',
                        help='tf2_msgs/TFMessage with the exact simulator pose (child_frame_id = model name)')
    parser.add_argument('--navigate-action', default='/navigate_to_pose')
    parser.add_argument('--pose-model', default='auto',
                        help="name of the robot entity in the ground-truth topic ('auto' picks the Waffle)")
    parser.add_argument('--map-frame', default='map')
    parser.add_argument('--base-frame', default='base_link')
    parser.add_argument('--capture-period', type=float, default=1.0)
    parser.add_argument('--min-translation', type=float, default=0.08)
    parser.add_argument('--min-yaw-deg', type=float, default=8.0)
    parser.add_argument('--max-samples', type=int, default=0)
    parser.add_argument('--sync-queue', type=int, default=20)
    parser.add_argument('--sync-slop', type=float, default=0.08)
    parser.add_argument('--depth-units', choices=['auto', 'meter', 'millimeter'], default='auto')
    parser.add_argument('--free-threshold', type=int, default=20)
    parser.add_argument('--occupied-threshold', type=int, default=65)
    parser.add_argument('--min-frontier-cells', type=int, default=12)
    parser.add_argument('--obstacle-padding-cells', type=int, default=4)
    parser.add_argument('--min-goal-distance', type=float, default=1.0)
    parser.add_argument('--max-goal-distance', type=float, default=0.0)
    parser.add_argument('--frontier-size-weight', type=float, default=2.0,
                        help='Weight applied to frontier cell count in the information-gain score. '
                             'Raise this to prefer large/distant frontiers over small nearby ones.')
    parser.add_argument('--frontier-distance-weight', type=float, default=1.0,
                        help='Weight applied to goal distance as a penalty in the score formula.')
    parser.add_argument('--replan-score-gain', type=float, default=3.0,
                        help='Preempt the current frontier goal when a new one scores this much higher. '
                             'Set to 0 to disable dynamic re-planning.')
    parser.add_argument('--goal-timeout', type=float, default=120.0)
    parser.add_argument('--blacklist-radius', type=float, default=0.5)
    parser.add_argument('--blacklist-timeout', type=float, default=240.0)
    parser.add_argument('--visited-radius', type=float, default=0.4)
    parser.add_argument('--exploration-period', type=float, default=2.0)
    parser.add_argument('--cluster-method', choices=['components', 'kmeans'], default='components',
                        help='Frontier clustering algorithm. "components" uses 8-connectivity flood fill (Yamauchi-style); "kmeans" mirrors the course-solution k-means approach.')
    parser.add_argument('--kmeans-k', type=int, default=4,
                        help='Number of clusters when --cluster-method kmeans is selected.')
    parser.add_argument('--selection-mode', choices=['score', 'nearest'], default='score',
                        help='"score" picks the largest frontier with a distance penalty; "nearest" picks the closest frontier beyond --nearest-throwaway-distance.')
    parser.add_argument('--nearest-throwaway-distance', type=float, default=1.0,
                        help='Frontiers closer than this (meters) are skipped when --selection-mode is nearest, mirroring the course solution.')
    parser.add_argument('--patrol-mode', dest='patrol_mode', action='store_true',
                        help='When no frontiers remain, drive to random reachable free cells until --duration expires.')
    parser.add_argument('--no-patrol-mode', dest='patrol_mode', action='store_false',
                        help='Disable patrol mode; the robot will idle once frontiers are exhausted.')
    parser.set_defaults(patrol_mode=True)
    parser.add_argument('--patrol-entry-delay', type=float, default=10.0,
                        help='Seconds with zero frontiers before patrol mode kicks in.')
    parser.add_argument('--patrol-min-distance', type=float, default=1.5,
                        help='Minimum distance (meters) for a patrol goal.')
    parser.add_argument('--patrol-max-distance', type=float, default=0.0,
                        help='Maximum distance for a patrol goal; 0 means unlimited.')
    parser.add_argument('--patrol-sample-count', type=int, default=400,
                        help='Number of random free cells to sample per patrol goal pick.')
    parser.add_argument('--patrol-history', type=int, default=12,
                        help='Number of recent visited goals to discourage when picking patrol targets.')
    parser.add_argument('--patrol-seed', type=int, default=0,
                        help='Deterministic RNG seed for patrol goal sampling.')
    parser.add_argument('--stop-when-no-frontiers', action='store_true')
    parser.add_argument('--no-frontier-patience', type=float, default=45.0)
    parser.add_argument('--status-period', type=float, default=10.0)
    parser.add_argument('--log-every', type=int, default=25)
    parser.add_argument('--use-sim-time', dest='use_sim_time', action='store_true')
    parser.add_argument('--no-use-sim-time', dest='use_sim_time', action='store_false')
    parser.set_defaults(use_sim_time=True)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    # Keep the ROS context valid on Ctrl-C so the robot can still be stopped and the files closed properly.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)  # `kill` behaves like Ctrl-C
    node = FrontierNav2RgbdCollector(args)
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
