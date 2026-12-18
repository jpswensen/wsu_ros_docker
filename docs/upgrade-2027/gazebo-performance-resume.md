# TB3 simulation performance patches: status

Camera on demand, 5 Hz lidar and a longer collision-monitor timeout for the TurtleBot3 simulation in the Jazzy/Harmonic image.
Background and measurements: [gazebo-performance.md](gazebo-performance.md).

Status: implemented and verified on **amd64**. Still open: the arm64 build and test run, and a clean benchmark on an idle machine (see "Remaining steps").

## 1. What the change is

All changes are build-time edits of the *installed* TurtleBot3 packages (idempotent, they fail loudly if a value is not the expected one) plus the course files and tests that depend on them.

| File | Change |
|---|---|
| `docker/patch-tb3-sim.sh` | Build-time patch of the INSTALLED `ros-jazzy-turtlebot3-gazebo` / `-navigation2`: (3) waffle + waffle_pi lidar 10 -> 5 Hz; (4a) bridge YAML of waffle, waffle_pi, burger_cam: `camera/image_raw` (sensor_msgs/Image, gz.msgs.Image, GZ_TO_ROS) + `camera/camera_info` both `lazy: true`; (4b) `spawn_turtlebot3.launch.py` no longer starts `ros_gz_image image_bridge`; (5) every `turtlebot3_navigation2/param/*.yaml` (burger, burger_cam, waffle, waffle_pi): `collision_monitor.scan.source_timeout` 0.2 -> 0.5. Header comments rewritten (stale numbers removed; ogre (1.x) note corrected: server-only RTF 0.88 vs 0.39 measured, but not recommended: PBR textures, gz-sensors#665). |
| `Dockerfile` | Step 6b comment only (no functional change; cache keys unaffected). |
| `shared/ME485/other/nav2_params.orig` | the students' copy of waffle.yaml: same `source_timeout: 0.5` + header explaining the one difference to the package file. |
| `shared/ME485/map_interpret/gazebo_explore_mldataset/config/rgbd_camera_bridge.yaml` | all RGB-D entries `lazy: true` (points already were): the RGB-D camera renders only while the collector/RViz subscribes. (The two launch files there use the installed `turtlebot3_waffle_bridge.yaml` plus this file; no code change needed.) |
| `tests/platform/test_platform_tb3_patch.py` | lidar 5 Hz for burger/burger_cam/waffle/waffle_pi (waffle_pi spells the scan `<ray>`), no launch file starts image_bridge (AST), lazy camera entries, everything else not lazy, collision_monitor timeout 0.5 in all four nav2 param files (>= 2 scan periods), course nav2_params.orig == installed waffle.yaml, `/usr/local/bin/wsu-patch-tb3-sim` is a no-op on the patched image. |
| `tests/platform/test_platform_tb3_camera_on_demand.py` (new, sim, offline-capable) | no gz subscriber on /camera/image_raw and /camera/camera_info while no ROS subscriber (`gz topic -i`), image arrives after subscribing (<= ~5 s), camera_info alone does not pull the image topic, subscriber gone -> gz subscriber gone, no `/camera/image_raw/*` sub-topics, /scan period 0.2 s sim. |
| `tests/me485/test_nav2_collision_monitor.py` (new, sim, slow) | course SLAM+Nav2 launch, waffle, rotate in place via `/cmd_vel_smoothed`, <= 2 % of 250 `/cmd_vel` outputs may be zero. Fails on the unpatched image (153/250 zero). |
| `tests/me485/test_hw6_waffle.py`, `me485_support.py` | waffle: scan period 0.2 s, image exactly 640x480, RTF recorded with the camera subscribed and again after `Probe.stop_collecting()` (new helper) = camera idle. |
| `tests/me485/launch/tb3_headless.launch.py`, `tests/me485/test_midterm_workflow.py`, `tests/README_TESTS.md` | docstrings only. |
| `tests/bench_rtf.sh` | new scenario `waffle_house_server_cam` (server only, a raw rclpy subscriber on /camera/image_raw); other waffle rows now say "nobody subscribed to the camera"; 6 scenarios / ~25 min. |

### Why the collision-monitor timeout changed

Nav2 parameter review: slam_toolbox (`mapper_params_online_sync`), AMCL, the costmaps, the Cartographer config and the course Python (ControllerTutorial, mldataset: latest-scan callbacks) assume nothing about a 10 Hz scan. One real problem: `collision_monitor.scan.source_timeout: 0.2` equals one 5 Hz scan period.

Measured with the course SLAM+Nav2 launch, headless, forward command on `/cmd_vel_smoothed`, counting zero outputs of `/cmd_vel`:

| Configuration | Zero outputs |
|---|---|
| waffle, 5 Hz lidar, timeout 0.2 | 47/204 and 60/269 (about 22 %) |
| waffle, 10 Hz lidar, timeout 0.2 | 0/242 |
| stock burger, 5 Hz lidar, timeout 0.2 | 0/212, 0/289 (marginal; cause not found) |
| waffle, 5 Hz lidar, timeout 0.5 | 0/217 |
| waffle, 5 Hz lidar, timeout 1.0 | 0/353 |

Safety trade-off of 0.5 s: the monitor acts on scans up to 0.5 s old, i.e. up to 0.13 m of travel at the Waffle's 0.26 m/s before a stale-scan stop (the old 0.2 s bound was 0.05 m; burger: 0.11 m at 0.22 m/s). The obstacle polygons are unchanged.

## 2. What was verified (amd64)

amd64 image built from this commit.

* Patch script on stock packages (apt `--reinstall` of both packages in a throw-away container): the first run patches 19 files (9 worlds, 2 lidar models + waffle camera, 3 bridge YAMLs, launch file, 4 nav2 params), the second run patches 0, an unexpected value in a YAML exits 1 with a message.
* New and changed platform/ME485 tests (`test_platform_tb3_patch`, `test_platform_tb3_camera_on_demand`, `test_nav2_collision_monitor`): **42 passed**; forced stops **0 of 250**; first image 3.3 s after subscribing.
* Full amd64 suite: **269 passed, 1 failed** (the known flaky test below); with `--network none -- -m "not slow"`: **254 passed, 16 deselected**.
* Behaviour in a throw-away container (patched files, server only, house world, 8 CPUs, RTF by `gz stats`): no subscriber on the camera topics RTF **0.95**; subscriber on `/camera/image_raw` **0.45** (image 15.0 Hz sim); subscriber on `/camera/camera_info` only 0.55 (info published, no frame rendered). A lazy `camera_info` without subscriber therefore behaves like "no camera" (0.95 with the 5 Hz lidar), not like the 0.52 of a non-lazy bridge.
* gz level: `gz topic -i -t /camera/image_raw` shows "No subscribers" until a ROS node subscribes; `/scan` keeps its always-on subscriber.
* Consumers: the stock `image_bridge` advertised `/camera/image_raw/{compressed,compressedDepth,theora,zstd}`; with `parameter_bridge` these no longer exist (raw `/camera/image_raw` only). No course code, test or RViz config in `shared/` or `tests/` uses them, and the TB3 Nav2 RViz image display points at a topic that does not exist in Jazzy, so it does not wake the camera. All course launch files include the stock `spawn_turtlebot3.launch.py` or the installed bridge YAML, so they are covered by the patch; the mldataset generated model copies the installed waffle model at run time (lidar 5 Hz follows).

### Known flaky test

`tests/me485/test_controller_tutorial.py::test_tuned_controller_makes_progress_toward_its_goal`: the progress assertions pass, then `'Traceback' not in proc.log()` fails because the student script `controller_demo.py` prints an rclpy `RuntimeError: Unable to convert call argument '0'` from `take_message` after the test's SIGINT (a shutdown race inside rclpy). It failed once in a full-suite run on a heavily loaded machine, passed 3 of 3 when re-run alone, and passed in every other full run. It is independent of this change and the test was not edited to hide it. If it recurs: make the test tolerate that shutdown race or fix the demo's shutdown.

### Benchmark so far (indicative only)

`tests/bench_rtf.sh --platform linux/amd64`, 3 rounds, Intel Mac, 8-CPU container. Other programs on the Mac were using about 1-2 cores during the run (and more in round 1), so **no row is a clean measurement**; a clean run will most likely read higher.

| Simulation | RTF median (min-max) |
|---|---|
| `floating_camera` half (960x540) | 0.92 (0.91-0.92) |
| `floating_camera` full (1920x1080) | 0.70 (0.68-0.71) |
| waffle, house, server only, nobody subscribed to the camera | 0.76 (0.73-0.80) |
| waffle, house, server only, ROS node subscribed to /camera/image_raw | 0.38 (0.21-0.39) |
| waffle, house, Gazebo window, nobody subscribed | 0.56 (0.27-0.65) |
| burger, house, Gazebo window | 0.60 (0.57-0.63) |

## 3. Remaining steps (final validation)

1. **arm64 build and tests** (not yet done for this change):
   * native on an Apple Silicon Mac: `docker compose build` (or `docker buildx build --platform linux/arm64 --load -t wsu-ros:jazzy-arm64 .`), then `tests/run_in_docker.sh -- tests/platform`, then `tests/run_in_docker.sh -- tests/me485/test_hw6_waffle.py tests/me485/test_nav2_collision_monitor.py tests/me485/test_mldataset.py`, optionally the whole suite (`tests/run_in_docker.sh`).
   * emulated on an Intel host (slow, QEMU): add `--platform linux/arm64` to the `run_in_docker.sh` calls (timeouts are multiplied). RTF under QEMU is not comparable; a native arm64 host is needed for the README numbers.
2. **Idle-machine benchmark:** run `tests/bench_rtf.sh` (about 25 min) on a machine with no other work (check `ps -A -o %cpu,comm | sort -rn | head`: only the Docker VM should show) and update the README table from it.
3. Watch the flaky `test_controller_tutorial` test described above.
