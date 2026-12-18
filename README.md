# wsu_ros_docker

A Docker image for the WSU robotics classes (ME485, ME583): a full Linux desktop in your web browser with ROS 2, Gazebo and TurtleBot3 already installed. It runs natively on Intel/AMD (`amd64`) and Apple Silicon (`arm64`) computers.

## What is inside

| | |
|---|---|
| Desktop | Ubuntu 24.04 with the MATE desktop, served to your browser by KasmVNC (`http://localhost:3000`) |
| Robotics | ROS 2 **Jazzy** (`/opt/ros/jazzy`), Gazebo **Harmonic** (`gz sim`, via `ros_gz`), TurtleBot3 (burger/waffle/waffle_pi simulation + bringup), Nav2, Cartographer, SLAM Toolbox, RViz, rqt, turtlesim, colcon |
| Python | Python 3.12 with numpy, scipy, scikit-learn (including `sklearn.cluster.HDBSCAN`), matplotlib (TkAgg), OpenCV (`cv2`, `cv_bridge`), `transforms3d`, `transform3d`, `tf_transformations`, pytest |
| Tools | VS Code (`code`), Firefox, build-essential/cmake, git, vim, nano, gedit, an ssh server, a VNC server (port 5901) |

MATLAB is no longer part of the image: the courses use Python only.

Everything is pinned (Ubuntu and ROS package snapshots, VS Code and Firefox versions), so two builds give the same software; see [For instructors](#for-instructors).

# Installation (students)

Prerequisites
- Docker Desktop (macOS, Windows or Linux) installed and running: https://www.docker.com/products/docker-desktop/
- A computer with at least 4 CPU cores (8 recommended) and 16 GB RAM. In Docker Desktop (Settings → Resources) give Docker at least 4 CPUs and 8 GB of memory.
- About 20 GB of free disk space (the image is ~3 GB to download and ~10 GB unpacked).
- **No GPU:** Docker Desktop on macOS (and Windows) cannot give a container your GPU, so Gazebo draws everything with the CPU (software rendering). Simulations with cameras run noticeably slower than real time, see [Performance notes](#performance-notes).

Steps

1. Clone the repository and go into it
   ```
   git clone https://github.com/jpswensen/wsu_ros_docker.git
   cd wsu_ros_docker
   ```
2. Build the image and start the container (this builds for your computer's own architecture, so Apple Silicon Macs get a native `arm64` image):
   ```
   docker compose up -d
   ```
   The first build takes roughly 30–60 minutes (it downloads about 3 GB and installs ~1,800 packages); later starts take seconds.

   **Alternative: prebuilt image.** If your instructor gave you an image archive (`wsu-ros-jazzy-arm64.tar.zst` for Apple Silicon, `wsu-ros-jazzy-amd64.tar.zst` for Intel/AMD; check yours with `uname -m`: `arm64` or `x86_64`), load it first and then start the container; `docker compose up -d` uses the loaded image `wsu-ros:jazzy` and does not build anything:
   ```
   zstd -dc wsu-ros-jazzy-arm64.tar.zst | docker load
   docker compose up -d
   ```
   (`zstd` is available from Homebrew/apt/winget; an uncompressed `.tar` can be loaded with `docker load -i file.tar`.)
3. Open the desktop in a web browser: **http://localhost:3000**

   Chrome (and probably other Chromium-based browsers) asks for clipboard access on your first click into the desktop: "localhost:3000 wants to see text and images copied to the clipboard". Choose **Allow** (copy/paste from your computer into the desktop then works automatically) or **Block**. Until you choose, the prompt covers the top-left of the desktop, including the panel Menu, so clicks there seem to do nothing.
4. Optional ways in:
   - `ssh -p 2222 me485@localhost` (password `me485`): a shell with the same ROS environment as a desktop terminal.
   - A VNC client on `localhost:5901` (password `me485`).

Managing the container (run in the `wsu_ros_docker` folder):
- Start (detached): `docker compose up -d`
- Stop and remove the container: `docker compose down`
- Tail logs: `docker compose logs -f`
- Rebuild after the Dockerfile changed: `docker compose build`

## Where to work: the `shared` folder

The `shared` folder of this repository is mounted inside the container at `/home/me485/shared` (`~/shared`). **Do your schoolwork there.** Everything else in the container is thrown away when the container is removed (`docker compose down`), while `shared` lives on your computer and survives; it is also how you move files between your computer and the container.

In every terminal (desktop terminal or `ssh`) ROS 2 Jazzy is already sourced, `ROS_DOMAIN_ID=30` and `TURTLEBOT3_MODEL=waffle` are set. You can install more software with `sudo apt update && sudo apt install <package>` (no password needed; internet access required).

# Quick checks

Open a terminal in the desktop (MATE Terminal) and try the following. Use a second terminal for the second command of each pair.

## ROS 2 talker / listener
```
ros2 run demo_nodes_cpp talker
ros2 run demo_nodes_cpp listener
```
The listener prints `I heard: [Hello World: N]`.

## turtlesim
```
ros2 run turtlesim turtlesim_node
ros2 run turtlesim turtle_teleop_key
```
Turtlesim takes plain `geometry_msgs/msg/Twist` on `/turtle1/cmd_vel`.

## TurtleBot3 in Gazebo (gz sim)
```
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
ros2 run turtlebot3_teleop teleop_keyboard
```
Other worlds: `empty_world.launch.py`, `turtlebot3_house.launch.py` (all accept `x_pose:=… y_pose:=…`). Use `export TURTLEBOT3_MODEL=burger` before launching for the faster model without a camera.

> **`/cmd_vel` is `geometry_msgs/msg/TwistStamped` on Jazzy** (simulation and real robots with the Jazzy bringup), not `Twist`. A node that publishes plain `Twist` to `/cmd_vel` does nothing. Fill `twist.linear` / `twist.angular` and set `header.stamp` to the current time. From the command line:
> ```
> ros2 topic info /cmd_vel
> ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.1}}}"
> ```
> `teleop_keyboard` already publishes `TwistStamped`. Lab robots must run the Jazzy TurtleBot3 bringup to match.

This image makes the TurtleBot3 simulation cheaper to run without a GPU: the Waffle's camera is 640x480 at 15 Hz and is rendered only while a ROS node subscribes to it, the Waffle's lidar runs at 5 Hz, and the TurtleBot3 worlds use a 4 ms physics step instead of 1 ms. The real Waffle's camera is 640x480 too; topics, frame and field of view are unchanged. See [Performance notes](#performance-notes).

`/odom` starts at (0, 0) at the spawn pose; if you launched with `x_pose`/`y_pose`, `/odom` is offset from the Gazebo world frame by that amount.

## Camera and laser scan on the Waffle

- The Waffle's camera (640x480 at 15 Hz when rendered) is bridged with `lazy: true`: Gazebo renders it only while a ROS node subscribes to `/camera/image_raw` or `/camera/camera_info`. The first image arrives within a few seconds after a node subscribes (about 1 s heartbeat plus one render; 3.3 s measured on a busy machine). A `camera_info` subscriber alone keeps the camera rendering, without images. The compressed image sub-topics (`compressed`, `compressedDepth`, `theora`, `zstd`) are not bridged; use the raw topic.
- The Waffle's lidar (`/scan`, 360 samples, frame `base_scan`) publishes at 5 Hz, like the Burger (stock Waffle: 10 Hz). Do not assume a rate; read the message timestamps.
- Nav2's `collision_monitor` on every TurtleBot3 model waits 0.5 s for a scan before it treats the scan as stale (stock: 0.2 s). With the 5 Hz Waffle scan, the 0.2 s timeout made the monitor force 47 of 204 and 60 of 269 commands sent on `/cmd_vel_smoothed` to zero on `/cmd_vel` ("Robot to stop due to invalid source") in two headless SLAM + Nav2 forward runs; with 0.5 s, 0 of 217 were forced to zero. The longer timeout costs travel: at the Waffle's 0.26 m/s, a stale scan stops the robot after up to 0.13 m instead of 0.05 m.

## SLAM + Nav2 in the (closed) Gazebo house: the ME485 launch files
`~/shared/ME485/turtlebot3_fixups/` contains launch files that need no changes to `/opt/ros` (no `sudo`, no copying):
```
# stock House with the doorway closed (same arguments as turtlebot3_house.launch.py; gui:=false = no Gazebo window)
ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_closed.launch.py x_pose:=-2.0 y_pose:=1.25

# Phase 1: SLAM + Nav2 + RViz in one command, build the map; save it with:
ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_slam_nav2.launch.py
ros2 run nav2_map_server map_saver_cli -f ~/my_map      # if it says "Failed to spin map subscription", run it again

# Phase 2: navigate on the saved map (start the robot where it was when you started mapping)
ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_slam_nav2.launch.py slam:=False map:=$HOME/my_map.yaml
```
Arguments: `slam`, `map`, `x_pose`, `y_pose`, `gui`, `rviz`, `params_file`, `use_sim_time`, `bond_timeout`. `bond_timeout` (default 20 seconds) is how long Nav2's lifecycle manager waits for a server's heartbeat before it shuts the whole stack down (`CRITICAL FAILURE: SERVER … IS DOWN`; Nav2's own default is 4 s). A slow, CPU-only simulation on a busy computer can miss that deadline, so the launch file waits longer; `bond_timeout:=0` switches the check off. To change planner/costmap parameters (`inflation_radius`, `cost_scaling_factor`, update frequencies, …) copy the parameter file, edit the copy and pass it in; never edit files under `/opt/ros`:
```
cp ~/shared/ME485/other/nav2_params.orig ~/nav2_params.yaml
ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_slam_nav2.launch.py params_file:=$HOME/nav2_params.yaml
```
Cartographer alternative: `ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True`. Cartographer's occupancy values top out around 55–75, so `map_saver_cli`'s default occupied threshold (0.65) saves no walls; lower the thresholds when saving its map (SLAM Toolbox works with the defaults):
```
ros2 run nav2_map_server map_saver_cli -f ~/my_map --occ 0.5 --free 0.49
```

Do not use `ros2 launch nav2_bringup tb3_simulation_launch.py …` for the course robot: on Jazzy it spawns Nav2's own minimal TurtleBot3, whose `/cmd_vel` is plain `Twist`, not the robot your code drives.

## Spawning objects into the running simulation (HW6, Midterm)
With a world running (for example `ros2 launch turtlebot3_gazebo empty_world.launch.py`), in another terminal:
```
python3 ~/shared/ME485/HW6/add_object_gazebo.py                      # a traffic cone at x=1.0, y=0.0
python3 ~/shared/ME485/HW6/add_object_gazebo.py --x 1.5 --y -0.5     # somewhere else
python3 ~/shared/ME485/HW6/add_object_gazebo.py --model "Fire Hydrant" --name fire_hydrant --x 1.0
python3 ~/shared/ME485/HW6/add_object_gazebo.py --box 2.0 0.1 1.0 --name wall_1 --x 1.5 --y 1.0 --yaw 30   # a 2 m x 0.1 m x 1 m wall
python3 ~/shared/ME485/HW6/add_object_gazebo.py --remove wall_1
```
Positions are in the Gazebo world frame (meters, yaw in degrees). The cone and the fire hydrant (Gazebo Fuel models "Construction Cone" and "Fire Hydrant") are stored in the image, so this also works without internet; other Fuel models are downloaded the first time and need internet.

## Floating camera (ME583)
Build the workspace once, then launch (the Gazebo window opens):
```
cd ~/shared/ros2_camera_ws
colcon build
source install/setup.bash
ros2 launch floating_camera camera_world.launch.py
```
You should see a camera with twelve colored spheres in its field of view. List the topics with `ros2 topic list`:
`/floating_camera/floating_camera/image_raw` and `.../camera_info` (images), `/floating_camera/pose` and `/floating_camera/velocity` (state) and `/floating_camera/cmd_vel` (velocity command, `geometry_msgs/msg/Twist`), `/floating_camera/set_pose` (`geometry_msgs/msg/Pose`) and `/clock`.

Useful arguments:
- `resolution:=half` renders 960x540 instead of 1920x1080 (same field of view): much cheaper without a GPU, use it on slow machines.
- `headless:=true` runs only the Gazebo server, with no window (works over `ssh`; by default `headless:=auto` opens the window only when a display is available).
- `camera_update_rate:=15.0`, `num_spheres:=25 random_spheres:=True`, `sphere_radius:=0.1`, `sphere_positions:="[[1,0,5],[2,0,5]]"`.

## RGBD (depth) camera
```
cd ~/shared/ros2_camera_ws
colcon build --packages-select floating_rgbd_camera
source install/setup.bash
ros2 launch floating_rgbd_camera rgbd_camera_world.launch.py            # add headless:=true for no window
ros2 run rqt_image_view rqt_image_view /floating_rgbd_camera/depth/image_raw
```
It publishes `/floating_rgbd_camera/color/image_raw`, `.../depth/image_raw` (32FC1, meters), `.../depth/points` (PointCloud2) and the matching `camera_info`. Move it with `/floating_rgbd_camera/cmd_vel` (`Twist`) or `/floating_rgbd_camera/set_pose`. See `shared/ros2_camera_ws/src/floating_rgbd_camera/README.md` for all topics, parameters and frame conventions.

# Performance notes

Gazebo runs on the CPU here (Mesa llvmpipe, software rendering), which is the main limit; the real-time factor (RTF, 1.0 = real time) of simulations with cameras is below 1.0 (see the table). Docker Desktop on macOS and Windows cannot pass a GPU into the container. GPU passthrough is only possible on Linux hosts (uncomment the `devices: /dev/dri:/dev/dri` lines in `docker-compose.yml`; not tested with this image).

To keep the TurtleBot3 simulation usable on CPU only, this image changes these parts of the installed TurtleBot3 packages (see [Camera and laser scan on the Waffle](#camera-and-laser-scan-on-the-waffle)):
- **Waffle camera: 640x480 at 15 Hz** (stock Jazzy: 1920x1080 at 30 Hz), rendered only while a ROS node subscribes to it (lazy bridge). This matches the resolution of the real Waffle's camera; the topics (`/camera/image_raw`, `/camera/camera_info`), the frame and the field of view are unchanged.
- **Physics step 4 ms** (`max_step_size` 0.004, `real_time_update_rate` 250) in all stock TurtleBot3 worlds instead of 1 ms.
- **Waffle and Waffle Pi lidar at 5 Hz** (stock: 10 Hz). `/scan`, its samples, topic and frame are unchanged.
- **Collision monitor scan timeout 0.5 s on all TurtleBot3 models** (stock: 0.2 s), so a 5 Hz scan is not counted as stale.

The table below is the output of `tests/bench_rtf.sh` with its default settings (6 interleaved scenarios, 3 rounds, 30-second measurement windows after a 25-second warm-up, container limited to 8 CPUs), so other machines can be compared directly by running the same command (about 25 minutes). Machine: Intel i9-9980HK MacBook Pro, Docker Desktop, container limited to 8 CPUs. The Gazebo window rows use a virtual X server (Xvfb). Native `arm64` performance on Apple Silicon has not been measured yet.

| Simulation | RTF median (min–max) | runs |
|---|---|---|
| `floating_camera`, `headless:=true resolution:=half` (960x540) | 0.92 (0.91–0.92) | 3 |
| `floating_camera`, `headless:=true` (1920x1080) | 0.70 (0.68–0.71) | 3 |
| TurtleBot3 **waffle**, `turtlebot3_house`, server only, nobody subscribed to the camera | 0.76 (0.73–0.80) | 3 |
| TurtleBot3 **waffle**, `turtlebot3_house`, server only, a ROS node subscribed to `/camera/image_raw` | 0.38 (0.21–0.39) | 3 |
| TurtleBot3 **waffle**, `turtlebot3_house`, with the Gazebo window, nobody subscribed to the camera | 0.56 (0.27–0.65) | 3 |
| TurtleBot3 **burger**, `turtlebot3_house`, with the Gazebo window | 0.60 (0.57–0.63) | 3 |

Measured while other programs were using the Mac (host load average 7–9, a build spike in round 1), so an idle machine is faster; on an idle host, spot checks with the same simulation settings gave 0.95 (waffle, server only, nobody subscribed) and 0.45 (camera subscribed); the table will be re-measured on an idle machine in the final validation batch.

Recommendations:
- For long runs (SLAM, Nav2) start the simulation **without the Gazebo window** (`gui:=false` in the ME485 launch files, or headless) and watch it in RViz. The Gazebo window's rendering cost is the difference between table rows 3 and 5 (waffle in the house world, nobody subscribed to the camera): 0.76 against 0.56 here, about 0.2 of RTF.
- The desktop and the remote display are not the bottleneck: the display server and the MATE session together measured at most 0.10 CPU core (≤3% of a 2- or 4-CPU container, 97% is Gazebo itself), and replacing MATE by lighter window managers (XFCE, IceWM) or KasmVNC by xrdp gave no real-time-factor gain. See [docs/upgrade-2027/remote-desktop-eval.md](docs/upgrade-2027/remote-desktop-eval.md).
- The **waffle** is fine for non-camera work as long as nothing subscribes to its camera (`export TURTLEBOT3_MODEL=waffle`): with the Gazebo window and nobody subscribed it runs at 0.56 of real time (row 5; range 0.27–0.65), against 0.60 for the **burger** (row 6); the two are within that run-to-run spread. The burger is still the lighter option because it has no camera, so use it when you do not need a camera (`export TURTLEBOT3_MODEL=burger`).
- For the floating camera use `resolution:=half` (and `headless:=true` when you do not need the window).
- The Waffle's camera renders only while a ROS node subscribes to it (see [Camera and laser scan on the Waffle](#camera-and-laser-scan-on-the-waffle)); compare table rows 3 and 4 for the cost of a subscriber.
- Close Gazebo/RViz windows you do not need, and give Docker at least 8 CPUs if you can (Docker Desktop → Settings → Resources). On the image before the lazy-camera and 5 Hz lidar change, 2 CPUs ran at about half the RTF of 8 (0.17 vs 0.29–0.33), and 14 CPUs gave the same RTF as 8, so more than 8 does not help the TurtleBot3 simulation.

# Running the test suite

From the repository folder (needs the image; no desktop required):
```
tests/run_in_docker.sh                                  # everything, native architecture
tests/run_in_docker.sh -- -m "not slow"                 # skip the long SLAM/Nav2 tests
tests/run_in_docker.sh --platform linux/arm64 -- tests/platform
```
It starts a throw-away container, builds `shared/ros2_camera_ws` outside `shared/` and runs pytest headless. See [tests/README_TESTS.md](tests/README_TESTS.md) for options, markers and how to write tests.

# Clipboard between host and guest (noVNC)

Summary
- **Chrome (and probably other Chromium-based browsers) asks for clipboard access on your first click into the desktop** ("wants to see text and images copied to the clipboard"). Choose **Allow** for automatic host → guest paste, or **Block** to use the manual steps below. Until you choose, the prompt covers the top-left of the desktop, including the panel Menu.
- Guest → Host works: copying in the guest appears in the noVNC Clipboard panel.
- Host → Guest requires an explicit user action in the noVNC Clipboard panel due to browser security (unless you chose Allow); keyboard paste (Ctrl+Shift+V) pastes the remote clipboard, not your host clipboard.

Recommended workflows
1) Quick paste from host to guest via the noVNC Clipboard panel:
   - Open the control bar (the small tab at the left edge of the page) → Clipboard (📋).
   - Click the "Paste from local"/down-arrow button, or click into the panel and press Cmd/Ctrl+V to import your host clipboard.
   - Close the toolbar and press Ctrl+Shift+V in the guest terminal to paste (this pastes the now-updated remote clipboard).

2) Right-click paste inside the guest terminal:
   - Right-click → Paste often succeeds because the browser allows paste on that user gesture.
   - Note: the noVNC Clipboard inspector won’t auto-update to show host clipboard contents unless you import/paste into it.

Browser settings
- Ensure your browser allows clipboard for http://localhost:3000.
  - Chrome/Edge: Lock icon → Site settings → Clipboard → Allow. Reload the page.
  - Firefox: accept the clipboard prompt when shown. If needed, set `dom.events.asyncClipboard` to `true` in `about:config`.

Terminal tips inside the guest
- Use MATE Terminal (the default) for the standard shortcuts Ctrl+Shift+C/V.
- If selection/middle-click paste works but keyboard paste is inconsistent, install and start the X clipboard bridge (`autocutsel` is not preinstalled):
  ```
  sudo apt update && sudo apt install autocutsel
  autocutsel -fork -selection PRIMARY
  autocutsel -fork -selection CLIPBOARD
  ```
  This keeps PRIMARY and CLIPBOARD in sync inside the guest. It doesn’t replace the browser’s need for a user gesture to import host clipboard, but it improves consistency once the remote clipboard is set.

# For instructors

## What is pinned and how to bump it

All pins are `ARG`s at the top of the `Dockerfile` and are recorded as image labels (`docker image inspect wsu-ros:jazzy --format '{{json .Config.Labels}}'`: `wsu.base.image`, `wsu.ubuntu.snapshot`, `wsu.ros.snapshot`, `wsu.vscode.version`, `wsu.firefox.version`, `wsu.kasmvnc.version`).

| Pin | Where | How to bump |
|---|---|---|
| Base image | `BASE_IMAGE` = `ghcr.io/linuxserver/baseimage-kasmvnc:ubuntunoble-8076605d-ls70@sha256:c6d902c2…` (multi-arch index digest) | `docker buildx imagetools inspect <tag>` prints the index digest. This base is frozen: linuxserver no longer builds Ubuntu 24.04 desktop bases (KasmVNC is superseded by Selkies and `baseimage-selkies:ubuntunoble` is deprecated), so it will not change (its KasmVNC server is replaced by the pinned release in the next row). A later move to Ubuntu 26.04 / ROS Lyrical would need `baseimage-selkies:ubunturesolute` (HTTPS on port 3001, different session scripts) and is a separate piece of work. |
| Ubuntu packages | `UBUNTU_SNAPSHOT` (`YYYYMMDDTHHMMSSZ`, https://snapshot.ubuntu.com) | Pick a date after the base image was built (2025-07-12) and in the past. The Dockerfile rewrites the base's `/etc/apt/sources.list` to `https://snapshot.ubuntu.com/ubuntu/<date>/` (`apt --snapshot` crashes in this base's apt). |
| ROS 2 + Gazebo packages | `ROS_SNAPSHOT` (e.g. `2026-11-16`) | Dates available: `curl -s http://snapshots.ros.org/jazzy/` (http, not https). Gazebo Harmonic comes from the ROS repo (`ros-jazzy-gz-*-vendor`), so no separate Gazebo pin exists. Snapshots get no security updates and are kept for at least six months. |
| VS Code | `VSCODE_VERSION` + `VSCODE_SHA256_AMD64` / `_ARM64` | `for a in x64 arm64; do curl -fsSL -o /tmp/code-$a.deb https://update.code.visualstudio.com/<version>/linux-deb-$a/stable; sha256sum /tmp/code-$a.deb; done` |
| KasmVNC server | `KASMVNC_VERSION` (1.5.2) + `KASMVNC_SHA256_AMD64` / `_ARM64` (Dockerfile step 6d) | Pick a release at https://github.com/kasmtech/KasmVNC/releases and take the sha256 of its two noble packages (`kasmvncserver_ubuntu_noble_<version>_<amd64\|arm64>.deb`; GitHub shows `digest: sha256:…` per asset, or `curl -fsSL <url> \| sha256sum`; releases up to 1.5.0 omit `ubuntu_` in the name). Only `Xkasmvnc` (→ `/usr/local/bin/Xvnc`) and `www` (→ `/usr/local/share/kasmvnc/www`) are taken from the .deb; the build fails unless `Xvnc -version` reports that version, and `tests/platform` checks it (`WSU_EXPECT_KASMVNC`). Why it exists: the base's frozen KasmVNC 1.3.3 segfaulted in `rfb::VNCServerST::writeUpdate` on about 45% of the connects made within 2 s of the web server coming up (every crash restarts the whole MATE session); 1.5.2 gave 0 crashes in 30. |
| Firefox | `FIREFOX_VERSION` + `FIREFOX_SHA256_AMD64` / `_ARM64` | `curl -s https://archive.mozilla.org/pub/firefox/releases/<version>/SHA256SUMS \| grep -E ' linux-(x86_64\|aarch64)/en-US/firefox-<version>.tar.xz$'` |
| Gazebo Fuel models | `docker/prewarm-fuel.sh` (`…/models/<Name>/<version>`) | `curl -s "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Construction%20Cone" \| jq .version`. Currently Ground Plane 5, Sun 3, Construction Cone 3, Fire Hydrant 3. Add models here; this is the last layer, so it rebuilds in seconds. |
| PyPI packages | `docker/requirements-pip.txt` (`==` and `--hash`) | `curl -s https://pypi.org/pypi/<pkg>/<version>/json \| jq -r '.urls[] \| "\(.filename) \(.digests.sha256)"'`; list both the wheel and the sdist hash. Only `transform3d` is installed from PyPI; everything else comes from apt. |
| TurtleBot3 simulation patch | `docker/patch-tb3-sim.sh` (Dockerfile step 6b) | Edits the *installed* TurtleBot3 packages: Waffle camera 1920x1080@30 Hz → 640x480@15 Hz with a lazy bridge (rendered only while subscribed; no `image_bridge`; compressed sub-topics removed); Waffle and Waffle Pi lidar 10 → 5 Hz and Nav2 collision-monitor `source_timeout` 0.2 → 0.5 s; physics step 1 ms → 4 ms (`real_time_update_rate` 1000 → 250) in the stock worlds. The build fails if the stock values are not found (e.g. after a package update changes the files), so adjust the script then. A student's `sudo apt upgrade` that updates those packages reverts the patch; `sudo wsu-patch-tb3-sim` re-applies it. `tests/platform/test_platform_tb3_patch.py` checks the result. |
| apt signing keys | `keys/` (vendored, see `keys/README.md`) | The **ROS snapshot key expires 2027-06-01**: a rebuild after that date needs a renewed key (command in `keys/README.md`); images that are already built are not affected. The live ROS key in the image expires 2030-06-01. |

Layer order is deliberate (base → apt snapshot upgrade → ROS → desktop/tools → VS Code → Firefox → pip → users/ssh → TurtleBot3 patch → Fuel cache), so late additions (pip, patch, Fuel models) do not rebuild the ROS layers.

The image ends with **live** apt sources: the base's original Ubuntu archive/ports sources and `http://packages.ros.org/ros2/ubuntu` (vendored key), so students can `sudo apt install …` later. The packages in the image themselves come from the pinned snapshots; a student's `apt upgrade` moves them to current versions.

## Building

```
docker compose build                                    # host architecture, tag wsu-ros:jazzy
docker buildx build --platform linux/arm64 --load -t wsu-ros:jazzy-arm64 .   # one architecture, into the local Docker
docker buildx build --platform linux/amd64,linux/arm64 -t <registry>/wsu-ros:jazzy --push .   # multi-arch image in a registry
```
Building the other architecture than the host's uses QEMU emulation and is slow: on an Intel Mac (Docker Desktop) a full arm64 build took about 3.5 hours (apt upgrade 39 min, ROS packages 117 min, desktop/tools 47 min, VS Code 7 min) versus about 36 minutes for amd64; a rebuild after a change to the late layers (patch, Fuel cache, apt restore) took 42 s on either architecture. Build arm64 on an Apple Silicon Mac (or an arm64 CI runner) and amd64 on an Intel/AMD machine when you can. The image is ~3 GB compressed (registry size) and ~10 GB unpacked.

## Archives for students

Per architecture, on a machine of that architecture (or with `--platform`):
```
docker tag wsu-ros:jazzy-arm64 wsu-ros:jazzy             # the tag docker-compose.yml expects
docker save wsu-ros:jazzy | zstd -T0 -19 -o wsu-ros-jazzy-arm64.tar.zst
```
Students load it with `zstd -dc wsu-ros-jazzy-arm64.tar.zst | docker load` (see Installation).

Background for these choices (why Jazzy/Noble/Harmonic, the base image options, pinning, measured numbers, open items): [docs/upgrade-2027/research.md](docs/upgrade-2027/research.md). The comparison of KasmVNC and xrdp and of MATE and lighter desktops (CPU accounting, real-time factor, what students would notice, how to drop the frozen base later): [docs/upgrade-2027/remote-desktop-eval.md](docs/upgrade-2027/remote-desktop-eval.md).

## Testing a new image

`tests/run_in_docker.sh [--platform linux/amd64|linux/arm64] [--image TAG]` (see [tests/README_TESTS.md](tests/README_TESTS.md)); `tests/platform/` checks the architecture, packages, Python modules, VS Code/Firefox, the pre-warmed Fuel cache, the TurtleBot3 sim patch, the desktop menu/pop-up setup, ROS pub/sub and a headless Gazebo camera + lidar render.

Measure the real-time factor of the CPU-only simulations (the README "Performance notes" table, comparable between machines) with `tests/bench_rtf.sh [--platform …] [--cpus N] [--rounds N] [--seconds N]`: it runs six interleaved scenarios in a throw-away container and prints a markdown table with the host CPU, `uname -m` and the Docker VM size (about 25 minutes with the defaults; `--rounds 1 --seconds 10` is a quick check).

# Known problems

- **Slow simulation:** Gazebo renders on the CPU. Even with the image's cheaper Waffle camera, its lazy rendering and the 4 ms physics step, the waffle in the house world runs at 0.76 of real time without a camera subscriber (table row 3, measured while the Mac was busy) on the Intel i9-9980HK MacBook Pro, Docker Desktop, container limited to 8 CPUs, and slower computers will see less (see Performance notes).
- **Default credentials, open ports:** the `me485` account (ssh, VNC) uses the password `me485`, the desktop itself has no login, and `docker-compose.yml` publishes the ports on all network interfaces and mounts `/var/run/docker.sock`. Use it on a trusted network only.
- **Frozen base image:** the linuxserver KasmVNC base is no longer updated upstream (see the instructor section; only its KasmVNC server is replaced, by the pinned 1.5.2 release); Ubuntu and ROS packages are fixed at the snapshot dates and receive no security updates until the image is rebuilt with newer pins.
- **Host → guest clipboard** needs a manual step in the browser (see the Clipboard section).
- **ROS 2 Humble material:** commands for `ros-humble-*`, Gazebo Classic (`gazebo_ros`, `/spawn_entity`, `GAZEBO_MODEL_PATH`) and `Twist` on the TurtleBot3 `/cmd_vel` no longer apply.
