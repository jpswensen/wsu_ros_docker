# Gazebo RGBD Exploration Dataset

This folder contains ROS 2 Jazzy / Gazebo (gz sim, "Gazebo Harmonic") workflows for collecting TurtleBot3 Waffle RGBD images with exact simulator poses for DeepVisualWaypoint-style training data.

The preferred launcher uses stock TurtleBot3 world files, generates a local Waffle SDF whose camera is a gz-sim `rgbd_camera` sensor (RealSense R200 style: RGB + depth + point cloud) and which publishes its exact simulator pose, spawns it into the selected world with `ros_gz_sim`, launches SLAM Toolbox and the full Nav2 navigation stack, then runs a clustered frontier explorer. The node saves synchronized RGB and depth frames and records the robot pose from the ground-truth pose topic (`/ground_truth/pose`), not odometry or SLAM.

## Quick Start

From this workspace folder:

```bash
cd ~/shared/ME485/map_interpret
./gazebo_explore_mldataset/bash/run_frontier_collection.sh --world turtlebot3_house --duration 600
```

Useful alternatives:

```bash
./gazebo_explore_mldataset/bash/list_worlds.sh
./gazebo_explore_mldataset/bash/run_frontier_collection.sh --world turtlebot3_world --duration 300 --gui
./gazebo_explore_mldataset/bash/run_frontier_collection.sh --world /path/to/custom.world --duration 1200 --output-dir /tmp/tb3_rgbd_runs
```

The launcher is headless by default (no Gazebo window; the camera and lidar still render, no display is needed), which is usually better for a remote VS Code session or a slow computer. Add `--gui` when a desktop session is available.

Durations and capture periods are wall-clock seconds. The simulator runs slower than real time without a GPU (a Waffle with a camera typically runs at a fraction of real time in a Docker container), so a 600 second collection covers far less than 600 simulated seconds.

## Outputs

Each run creates a timestamped folder under `gazebo_explore_mldataset/datasets/` unless `--output-dir` is provided:

```text
datasets/<timestamp>_<world>_waffle_frontier/
  rgb/                  color PNG frames
  depth_raw/            raw depth arrays as .npy (meters, float32)
  depth_mm/             16-bit depth PNGs in millimeters
  logs/                 Gazebo, SLAM, and Nav2 launch log
  metadata.csv          one row per synchronized RGBD sample
  metadata.jsonl        same records, one JSON object per line
  manifest.json         run configuration
  camera_info.json      RGB/depth intrinsics if camera_info topics were seen
```

`metadata.csv` and `metadata.jsonl` include image filenames, image timestamps, exact simulator pose, quaternion, yaw, current SLAM map-frame pose, and the active frontier goal when available. The pose time stamp `pose_stamp_sec` is simulation time, the same clock as the image stamps. The default exact-pose model name is the spawned Gazebo entity `waffle`.

## Default Topics

`scripts/make_rgbd_waffle_model.py` replaces the Waffle's 1080p camera with an `rgbd_camera` sensor (640x480 at 15 Hz). `config/rgbd_camera_bridge.yaml` bridges it to the topic family used by the RealSense R200 Gazebo model (`mlherd/ros2_turtlebot3_waffle_intel_realsense`):

```text
/intel_realsense_r200_rgb/image_raw
/intel_realsense_r200_rgb/camera_info
/intel_realsense_r200_depth/depth/image_raw      (32-bit float, meters)
/intel_realsense_r200_depth/depth/camera_info
/intel_realsense_r200_depth/points               (sensor_msgs/PointCloud2)
```

The collector also uses:

```text
/scan
/cmd_vel               geometry_msgs/msg/TwistStamped (this is what TurtleBot3 uses on Jazzy)
/map
/navigate_to_pose
/ground_truth/pose     tf2_msgs/msg/TFMessage, child_frame_id = model name (exact pose from gz sim)
```

`/ground_truth/pose` comes from a gz-sim `PosePublisher` system that `make_rgbd_waffle_model.py` adds to the model (gz topic `/model/<entity name>/pose`, bridged by `launch/turtlebot3_rgbd_world.launch.py`). It replaces `/gazebo/model_states` of Gazebo Classic.

Override topic names from the launcher when using a different robot/model:

```bash
./gazebo_explore_mldataset/bash/run_frontier_collection.sh \
  --rgb-topic /camera/color/image_raw \
  --depth-topic /camera/depth/image_raw \
  --pose-model my_robot
```

## Exploration Behavior

`scripts/frontier_nav2_collect_rgbd.py` subscribes to the live SLAM occupancy grid, finds free cells adjacent to unknown space, clusters those frontier cells, filters clusters near obstacles, and sends the best cluster representative to Nav2 as a `NavigateToPose` goal. Nav2 handles path planning, local control, obstacle avoidance, recovery behaviors, and goal status. Failed or timed-out frontiers are temporarily blacklisted.

This produces a richer set of viewpoints than the wall-following fallback because goals are chosen from the known/unknown boundary throughout the map rather than only from one side of room perimeters.

The older `scripts/explore_and_collect_rgbd.py` and `bash/run_collection.sh` wall-following workflow is kept as a low-dependency fallback for machines where Nav2 is unavailable.

Important collection options:

```bash
--duration 600          collection duration in seconds
--capture-period 1.0    minimum seconds between saved RGBD pairs
--min-translation 0.08  minimum pose translation before another save
--min-yaw-deg 8.0       minimum yaw change before another save
--max-samples 0         zero means unlimited until duration ends
--min-frontier-cells 12 minimum frontier cluster size
--goal-timeout 120      seconds before canceling a stuck Nav2 goal
```

## Custom Worlds

For stock TurtleBot3 worlds, pass the basename with or without `.world`, for example `turtlebot3_house` or `turtlebot3_world.world`.

For worlds from another collection such as `gazebo_models_worlds_collection`, pass an absolute or relative `.world` / `.sdf` path:

```bash
./gazebo_explore_mldataset/bash/run_frontier_collection.sh --world ~/worlds/my_world.world --duration 900
```

The world has to load gz sim's Physics, UserCommands, Sensors (`ogre2`) and IMU systems like the stock TurtleBot3 worlds do; otherwise the lidar and camera do not produce data. If the custom world references extra Gazebo models, set `GZ_SIM_RESOURCE_PATH` before launching so Gazebo can resolve them.
