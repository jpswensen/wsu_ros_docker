# ME485 handout changes for ROS 2 Jazzy + Gazebo (gz sim)

Line numbers are those of the files in the course folder (`.tex` lines; docx = `textutil -convert txt` line numbers).
Nothing in the OneDrive course folder was edited; this list says what to change there.
"ME485 launch" = `~/shared/ME485/turtlebot3_fixups/...` (repo: `shared/ME485/turtlebot3_fixups/`).
It matches the repo and the image as of the ME485 port, including the image patches described under "Facts" (waffle camera 640x480 @ 15 Hz rendered only while subscribed, waffle lidar 5 Hz, collision monitor 0.5 s on all TurtleBot3 models, 4 ms physics step).

## Facts behind the changes (all observed on the Jazzy image / sources)
- ROS is in `/opt/ros/jazzy`. Gazebo is now **gz sim** ("Gazebo Harmonic"): no `gazebo_ros`, `gazebo_msgs`, `/spawn_entity`, `GAZEBO_MODEL_PATH`, `/usr/share/gazebo/setup.bash`, and no "Insert" panel (it is the **Resource Spawner**).
- `ros2 launch turtlebot3_gazebo {empty_world,turtlebot3_world,turtlebot3_house}.launch.py` (note `.launch.py`; `empty_world.launch` does not exist). They always open the Gazebo window; x_pose / y_pose arguments work as before. TB3 launch files add the TB3 models to `GZ_SIM_RESOURCE_PATH` themselves. The image has the Fuel models these worlds need (Ground Plane, Sun) cached, so they start offline.
- **`/cmd_vel` is `geometry_msgs/msg/TwistStamped`** for the simulated TurtleBot3 and for the real robot's Jazzy bringup (`enable_stamped_cmd_vel: true`). A node that publishes plain `Twist` does nothing (verified: the robot does not move). `ros2 run turtlebot3_teleop teleop_keyboard` already publishes TwistStamped. Turtlesim (`/turtleX/cmd_vel`) is still plain `Twist`. If a lab robot still runs the Humble SBC image it takes `Twist`: check `ros2 topic info /cmd_vel`.
- `/odom`, `/scan` (`LaserScan`, frame `base_scan`, 360 rays, 0.12-3.5 m), `/tf` keep their meaning. `/scan` is 5 Hz on the Waffle (stock Jazzy: 10 Hz; the Burger is 5 Hz too), so do not assume a rate. `/odom` starts at (0,0) at the spawn pose, so with `x_pose:=..` it is offset from the Gazebo world frame.
- **Waffle camera:** `/camera/image_raw` (`rgb8`, frame `camera_rgb_frame`) and `/camera/camera_info`. The stock Jazzy waffle camera is 1920x1080 @ 30 Hz; **the course image patches it to 640x480 @ 15 Hz** (same topics, frame and field of view; the real Waffle's camera is 640x480 too). Code must read the size from the message / `camera_info`, not assume 1920x1080. The camera renders only while a node subscribes to `/camera/image_raw` or `/camera/camera_info`: the first image arrives within a few seconds after subscribing (about 1 s heartbeat plus one render; 3.3 s measured on a busy machine), and `camera_info` alone keeps it running without images. The compressed sub-topics (`compressed`, `compressedDepth`, `theora`, `zstd`) are not bridged; use the raw topic.
- **Physics step 4 ms** (`max_step_size` 0.004, `real_time_update_rate` 250, target real-time factor still 1) in the course image's TurtleBot3 worlds instead of the stock 1 ms. Odometry, drives and turns behave the same (checked: 1 m drive, 90 degree turn and the ControllerTutorial controller agree with the 1 ms results to about 1 cm / 0.01 rad).
- **Performance without a GPU** (software rendering): expect a real-time factor (RTF) of roughly **0.55 for the Waffle and 0.6 for the Burger in the House world** (both with the Gazebo window) on the Intel i9-9980HK MacBook Pro, Docker Desktop, container limited to 8 CPUs (lower with fewer CPUs or a slower CPU; `tests/bench_rtf.sh` measures your own machine). These numbers come from a busy machine, so an idle one is faster. Without the window, the Waffle runs at about 0.75 with nobody subscribed to its camera and at about 0.4 while a node subscribes to it. The Gazebo window's cost in that benchmark is about 0.2 of RTF, but on the real desktop its 3D view is also streamed to the browser, so `gui:=false` in the ME485 launch files is still the better choice for long SLAM/Nav2 sessions. Simulated time passes more slowly than wall-clock time, so robots look slow but behave correctly: base controllers on `/odom` and the simulation clock (`use_sim_time`), not on wall-clock sleeps.
- **Collision monitor:** the Nav2 `collision_monitor` scan timeout is 0.5 s on all TurtleBot3 models (Waffle, Waffle Pi, Burger; stock 0.2 s), so a 5 Hz scan is not counted as stale.
- **Map values differ between SLAM packages:** SLAM Toolbox publishes `/map` with 0 (free), 100 (occupied), -1 (unknown); Cartographer publishes probabilities, about 48 for free space and 55-75 for walls (never 0 or 100 in a normal run). `map_saver` marks a cell occupied above `--occ` (default 0.65) and free below `--free` (default about 0.2), so with Cartographer the defaults turn the whole map into "unknown" (all grey, no walls). SLAM Toolbox maps are saved correctly with the defaults.
- Nav2 / SLAM: `slam_toolbox` through Nav2's `bringup_launch.py slam:=True`, Cartographer via `turtlebot3_cartographer`. The "phantom obstacle" of Humble was not reproducible (4 startups, valid first scans), so no patched `bringup_launch.py` is needed. The class command `ros2 launch nav2_bringup tb3_simulation_launch.py ...` now spawns Nav2's *own* minimal TB3 (`nav2_minimal_tb3_sim`, `/cmd_vel` = plain Twist), which is not the robot HW6 code drives: use the ME485 launch below instead.
- Nav2 stops itself ("CRITICAL FAILURE: SERVER ... IS DOWN") when a server misses its heartbeat for 4 s. A slow software-rendered simulation on a busy or small computer can cause that. The ME485 SLAM + Nav2 launch has a `bond_timeout` argument (default 20 s, `bond_timeout:=0` turns the check off).

## Homework/HW2/ME485_SPR26_HW2.tex
| line | now wrong | replace with |
|---|---|---|
| 41 | `Ubuntu 22.04 (Jammy) and ROS2 (Humble Hawkbill)` | `Ubuntu 24.04 (Noble) and ROS 2 (Jazzy Jalisco)` |
| 43, 45 | `Ubuntu 22.04`; `ROS2 Humble on Ubuntu 22.04 at https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html` | `Ubuntu 24.04`; `ROS 2 Jazzy on Ubuntu 24.04 at https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html` |
| 46 | `Ubuntu 22.04` ... `docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html` ... `ROS2 Hunble` | `Ubuntu 24.04` ... `https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html` ... `ROS 2 Jazzy` |
| 55, 63 | `https://docs.ros.org/en/humble/Tutorials.html`, `.../en/humble/Tutorials/Beginner-CLI-Tools/...` | same URLs with `/en/jazzy/` |
| 58 (optional) | `Gazebo, rviz, and turtlebot3` | `Gazebo (gz sim), rviz, and turtlebot3` |
| 64-65 | "Launch the basic turtlebot3 simulation in Gazebo" / "... with navigation and SLAM" | add the commands: `ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py`; SLAM+Nav2: `ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_slam_nav2.launch.py`; add: "Without a GPU the simulation runs slower than real time (about 0.55 for the Waffle with the Gazebo window, on a busy machine); that is expected." |

## Homework/HW3/ME485_SPR25_HW3.tex
No command changes (`ros2 run demo_nodes_cpp talker|listener`, `ros2 interface show geometry_msgs/msg/Twist` all verified). Housekeeping: file name `SPR25` -> `SPR26`.

## Homework/HW5/ME485_SPR26_HW5.tex
| line | change |
|---|---|
| 46 | `ROS 2 (Humble or later)` -> `ROS 2 (Jazzy or later)`; `https://docs.ros.org/en/humble/Tutorials.html` -> `.../en/jazzy/Tutorials.html` |
| 63, 77, 106 | No change: turtlesim and the student's own turtle node still use plain `geometry_msgs/msg/Twist` on `cmd_vel`; `ros2 run turtlesim turtlesim_node` and `/spawn` verified. (Do not "fix" these to TwistStamped.) |

## Homework/HW6/ME485_S26_HW6.tex
| line | now wrong | replace with |
|---|---|---|
| 47 | `ROS~2 (Humble or later)` | `ROS~2 (Jazzy or later)`; "in Gazebo" stays true |
| 50 (notebox) | `The Turtlebot3 accepts velocity commands as \texttt{geometry\_msgs/msg/Twist} messages` | `The Turtlebot3 accepts velocity commands as \texttt{geometry\_msgs/msg/TwistStamped} messages on \texttt{/cmd\_vel} (the header's \texttt{stamp} should be the current time, \texttt{frame\_id} may stay empty; the velocities are in the \texttt{twist} field)` |
| 50 (notebox, add) | -- | optional sentence: `The camera publishes 640x480 \texttt{rgb8} images at 15 Hz on \texttt{/camera/image\_raw} only while a node subscribes to it (the first image arrives within a few seconds: about 1 s heartbeat plus one render; 3.3 s measured on a busy machine).` (The HW6 .tex has no camera/resolution sentence; if a lecture slide or handout says 1920x1080, change it to 640x480 @ 15 Hz.) |
| 64-65 | VMware image / WSL2 launch hints | `Launch it with \texttt{ros2 launch turtlebot3\_gazebo turtlebot3\_house.launch.py} (optionally \texttt{x\_pose:=-1.0 y\_pose:=2.0}). A Gazebo window opens. Without a GPU the simulation runs slower than real time (about 0.55 for the Waffle with the Gazebo window, on a busy machine); that is expected.` |
| 77 | `publishes \texttt{geometry\_msgs/msg/Twist} messages ... which topic the Twist messages arrive on` | `publishes \texttt{geometry\_msgs/msg/TwistStamped} messages ... which topic the TwistStamped messages arrive on (use \texttt{ros2 topic info /cmd\_vel})` |
| 89 (Option A) | `\texttt{empty\_world.launch} and the script shared in class to place a traffic cone ... Note that you will need to have inserted the traffic cone manually at least once beforehand (e.g., via the Gazebo Insert panel) so that the model file is downloaded to your machine---the script requires the model to already be present locally.` | `\texttt{ros2 launch turtlebot3\_gazebo empty\_world.launch.py} and the script shared in class (\texttt{python3 ~/shared/ME485/HW6/add\_object\_gazebo.py --x 1.0 --y 0.0}) to place a traffic cone into the world. The cone is the Fuel model ``Construction Cone''; it is already stored in the Docker image, so no manual insertion is needed (elsewhere the first run downloads it and needs internet).` |
| 115 | `the \texttt{/odom} frame is relative to the world coordinate system shown by the red/green/blue axes in Gazebo` | add: `(the /odom frame starts at the robot's initial pose; if you launched the robot with x_pose/y_pose, odom is offset from the Gazebo world frame by that amount, and add_object_gazebo.py positions are in the Gazebo world frame)` |
| 128 | `Compute a Twist command` | `Compute a velocity command (linear.x, angular.z)` |
| 134 (notebox) | `The driving portion ... is very similar to the demonstration code given for turtlesim` | append: `Note that turtlesim takes \texttt{Twist} while the Turtlebot3 takes \texttt{TwistStamped}.` |

## Projects/MidtermProject/ME485_SPR26_MidtermProject.tex
| line | now wrong | replace with |
|---|---|---|
| 54-56 (notebox) | `replacement launch files and model files are provided to address the ``phantom obstacle at startup'' problem and to block the doorway to the house.` | `a replacement launch file and world (\texttt{turtlebot3\_house\_closed}) are provided to block the doorway to the house; a combined SLAM + Nav2 launch file is provided too. (The ``phantom obstacle at startup'' problem of the old Gazebo no longer occurs, no fix is needed.)` Also the helper code list: add `\texttt{add\_object\_gazebo.py --box ...}` for walls. |
| 47 or 49 (add a note) | -- | `Without a GPU the simulator runs slower than real time (about 0.55 for the Waffle and 0.6 for the Burger in the House with the Gazebo window, measured on a busy machine on the Intel i9-9980HK MacBook Pro, Docker Desktop, container limited to 8 CPUs; slower computers are slower); plan your testing time accordingly. Launching with \texttt{gui:=false} (and RViz only when needed) is slightly faster.` |
| 70 | `\texttt{empty\_world.launch}` | `\texttt{ros2 launch turtlebot3\_gazebo empty\_world.launch.py}` |
| 72 | `using the Insert panel or a spawn script` | `using the Gazebo \emph{Resource Spawner} / shapes toolbar or the spawn script: \texttt{python3 ~/shared/ME485/HW6/add\_object\_gazebo.py --box 2.0 0.1 1.0 --name wall\_1 --x 1.5 --y 1.0 --yaw 30} (length width height in m; \texttt{--remove wall\_1} deletes it)` |
| 111 | `using the custom launch file` | `using the provided launch file: \texttt{ros2 launch ~/shared/ME485/turtlebot3\_fixups/turtlebot3\_house\_slam\_nav2.launch.py}` (Phase 2: `... slam:=False map:=$HOME/my_map.yaml`). The doorway is closed in this launch file. If Nav2 stops with "CRITICAL FAILURE: SERVER ... IS DOWN" on a slow computer, raise \texttt{bond\_timeout:=40} (default 20 s, \texttt{0} disables the check). |
| 133 | `resume a \texttt{gmapping} session` | `resume a SLAM Toolbox (or Cartographer) session` |
| 128-136 (map saving) | save the map | SLAM Toolbox (the provided launch file): `ros2 run nav2_map_server map_saver_cli -f ~/my_map` or the `map_saver_python.py` helper (writes `.png` + `.yaml`) work with their default thresholds. **Cartographer** (`ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True`): `ros2 run nav2_map_server map_saver_cli -f ~/my_map --occ 0.5 --free 0.49` (Cartographer's map has about 48 for free space and 55-75 for walls, so the default thresholds would save an all-grey map; `map_saver_python.py` needs the Nav2/SLAM Toolbox launch and does not work with Cartographer). If `map_saver_cli` prints "Failed to spin map subscription", just run it again. |

## Projects/FinalProject/ME485_SPR26_FinalProject.tex
| line | change |
|---|---|
| 67 | After "physical TurtleBot3 robots" add: `The robots must run the Jazzy TurtleBot3 bringup; /cmd_vel is geometry_msgs/msg/TwistStamped there (as in simulation).` |

## Guides/WSU_ROS_Docker_Instructions_R1.docx (text line numbers)
| line | change |
|---|---|
| 3 | "Last Updated" date |
| 14-15 | Prerequisites: "at least 4 cores and 16GB of RAM" -> `at least 4 cores and 16 GB of RAM; 8 CPUs (given to Docker) are recommended for the TurtleBot3 simulations`; add: `There is no GPU acceleration inside the container, so Gazebo is rendered in software: expect the Waffle simulation in the House world to run at about 0.55 real time and the Burger at about 0.6 (with the Gazebo window, measured on a busy machine) on the Intel i9-9980HK MacBook Pro, Docker Desktop, container limited to 8 CPUs; fewer CPUs or a slower CPU is slower. The robot looks slow, but programs behave correctly; use the ME485 launch files with gui:=false when you do not need the Gazebo window.` |
| 33-34 | image archive name `wsu_ros_docker-webtop_20260113.tar.zst` -> the new archive name |
| 51 | `/opt/ros/humble` -> `/opt/ros/jazzy` |
| 62-64 | `ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py` unchanged. Replace the "models have to be downloaded the first time" paragraph by: "The Docker image already contains the models these worlds need, so it works without internet; the window may take a minute to appear and the robot moves slower than real time (see the prerequisites)"; keep the hint for other worlds |
| 68-70 | `ros2 run turtlebot3_teleop teleop_keyboard` unchanged (publishes TwistStamped on Jazzy) |

`WSU ROS Docker Instructions_ORIG.docx`: lines 12 (hardware), 49 (`/opt/ros/humble`), 58-62 (launch + download paragraph) change exactly like R1 lines 14-15, 51, 62-64.

## Guides/CommonROSCommands.docx (text line numbers)
| line | now wrong | replace with |
|---|---|---|
| 5-7 | `.bashrc`: `export ROS_DOMAIN_ID=30 #TURTLEBOT3 source /usr/share/gazebo/setup.bash export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:/opt/ros/humble/share/turtlebot3_gazebo/models source /opt/ros/humble/setup.bash export TURTLEBOT3_MODEL=waffle` | three separate lines: `source /opt/ros/jazzy/setup.bash` / `export TURTLEBOT3_MODEL=waffle` / `export ROS_DOMAIN_ID=30`. The `gazebo/setup.bash` and `GAZEBO_MODEL_PATH` lines are gone (the TurtleBot3 launch files set `GZ_SIM_RESOURCE_PATH`). |
| 10-11 | `sudo apt install ros-humble-turtlebot3*` / `ros-humble-gazebo*` | `sudo apt install ros-jazzy-turtlebot3 ros-jazzy-turtlebot3-simulations ros-jazzy-ros-gz` (already in the Docker image) |
| 31 | `/opt/ros/humble/share/name_of_package/launch` | `/opt/ros/jazzy/share/name_of_package/launch` |
| 37 (HW5) | `ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py x_pose:=-1.0 y_pose:=2.0` | unchanged (verified) |
| 42 (Midterm) | `ros2 run nav2_map_server map_saver_cli -f ~/desired_map_name` | unchanged for SLAM Toolbox (the launch file below); add: "if it says `Failed to spin map subscription`, run it again". For **Cartographer** use `ros2 run nav2_map_server map_saver_cli -f ~/desired_map_name --occ 0.5 --free 0.49` (Cartographer's map values are about 48 = free and 55-75 = wall, so the default thresholds 0.65 / 0.25 would give an all-grey map) |
| 46-48 | `ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False slam:=True world:=/opt/ros/humble/share/turtlebot3_gazebo/worlds/turtlebot3_house.world y_pose:=1.25 map:=...` | Mapping: `ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_slam_nav2.launch.py` (`y_pose:=1.25` is the default). Navigating on the saved map: `ros2 launch ~/shared/ME485/turtlebot3_fixups/turtlebot3_house_slam_nav2.launch.py slam:=False map:=$HOME/desired_map_name.yaml` (set the 2D Pose Estimate in RViz if the robot is not at its mapping start pose). Options: `gui:=false`, `rviz:=false`, `bond_timeout:=40` (Nav2 heartbeat limit in seconds, default 20; on a slow computer "CRITICAL FAILURE: SERVER ... IS DOWN" means raise it). Cartographer alternative: `ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True` |
| 50-59 | `sudo gedit /opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml`; defaults `inflation_radius 0.55`, `cost_scaling_factor 3.0` | never edit under `/opt/ros`: `cp ~/shared/ME485/other/nav2_params.orig ~/nav2_params.yaml`, edit it (`inflation_radius` default is 0.5 and `cost_scaling_factor` 5.0 in the Jazzy TB3 file; suggested 0.35 / 10.0, in both `local_costmap` and `global_costmap`), run with `... turtlebot3_house_slam_nav2.launch.py params_file:=$HOME/nav2_params.yaml` |
| 61-63 | update/publish frequency | same file; `update_frequency` / `publish_frequency` (local 5.0/2.0, global 1.0/1.0 by default). Warning stays: do not speed these up on a slow computer. |
| 61-63 (add) | -- | `~/shared/ME485/other/nav2_params.orig` sets `collision_monitor` `scan.source_timeout` to 0.5 s for all TurtleBot3 models (stock 0.2 s). Keep it when you copy the file: a 5 Hz Waffle scan is otherwise counted as stale (in our headless forward runs, 22–23% of the Waffle's commands were forced to zero). |
| new | -- | Add a section "Spawning objects": `python3 ~/shared/ME485/HW6/add_object_gazebo.py` (cone), `--box L W H` (wall), `--model "Fire Hydrant"`, `--remove NAME`. And: "`/cmd_vel` is TwistStamped". And a section "Performance": the real-time-factor expectations above (Waffle about 0.55, Burger about 0.6 in the House with the Gazebo window, busy machine; `gui:=false` is faster). |

## Syllabus
No version-specific text. Optional: L41 "Install Gazebo and Turtlebot nodes" -> "ROS 2 Jazzy, Gazebo (gz sim) and TurtleBot3".
