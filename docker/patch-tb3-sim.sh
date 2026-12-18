#!/bin/bash
# Image-build patch for the installed ros-jazzy-turtlebot3-gazebo: a cheaper simulation for
# software rendering (no GPU). Run once at build time (Dockerfile step 6b), as root.
#
# WHY these changes (gz sim 8 / Gazebo Harmonic): every rendering sensor (camera, gpu_lidar) is
# rendered by ONE render thread and the physics waits for it whenever a sensor update is due, so the
# real-time factor (RTF) pays the full render cost; on llvmpipe (software GL) one 640x480 frame takes
# about 90 ms and one 360 degree gpu_lidar scan about 145 ms of wall time (Intel i9-9980HK, Docker VM
# with 8 CPUs, house world). A camera only renders while some gz-transport subscriber exists, and a
# gpu_lidar scan costs about as much as a camera frame, so the rates and the subscriptions are what matter.
#
#  1. Waffle camera: stock 1920x1080 @ 30 Hz  ->  640x480 @ 15 Hz (the real Waffle's camera is
#     640x480 too). Topic /camera/image_raw, /camera/camera_info, frame camera_rgb_frame and the
#     horizontal FOV are unchanged. spawn_turtlebot3.launch.py loads
#     <turtlebot3_gazebo share>/models/turtlebot3_<model>/model.sdf by FILE PATH, so a
#     GZ_SIM_RESOURCE_PATH overlay would not work: the installed file is patched.
#  2. Physics step 1 ms -> 4 ms in every stock TurtleBot3 world, with real_time_update_rate
#     1000 -> 250 so the target real-time factor stays 1.0 (max_step_size * real_time_update_rate).
#     Waffle in the house world, server only: RTF 0.31 at 1 ms vs 0.37 at 4 ms with the camera
#     rendering (one run each; the render cost dominates, the step matters little); odometry, a 1 m
#     drive, a 90 degree turn and the ControllerTutorial controller behave the same as at 1 ms.
#  3. Lidar rate: waffle and waffle_pi hls_lfcd_lds (gpu_lidar) 10 Hz -> 5 Hz, which is what the burger
#     already has, what the Humble/Gazebo Classic waffle had (CPU ray sensor at 5 Hz) and what the
#     real LDS-01 does. Samples (360), range and topic /scan are unchanged. The rendered lidar was the
#     largest single cost (about half of all render time at 10 Hz); with 5 Hz and no camera the waffle
#     runs at the burger's speed. (gz-sim 8.15 has no CPU lidar; the 8.16 one needs DART's bullet
#     collision detector, which was slower here than rendering the lidar: RTF 0.32 vs 0.69, lidar only.)
#  4. Camera on demand: ros_gz_image's image_bridge (started by spawn_turtlebot3.launch.py) subscribes to
#     the gz camera topic unconditionally, so the camera rendered at 15 Hz from the moment the robot was
#     spawned, whether or not a ROS node used the images. The image_bridge node is removed from the spawn
#     launch file, and the bridge YAML of waffle, waffle_pi and burger_cam (identical stock files, the
#     launch file is shared) gets a `lazy: true` entry for camera/image_raw (sensor_msgs/msg/Image) and
#     `lazy: true` for camera/camera_info: ros_gz_bridge's parameter_bridge then subscribes to gz only
#     while a ROS node subscribes to the topic (checked every second; the first image arrives about a
#     second plus one render after `ros2 topic echo` / rqt_image_view / RViz subscribe). /scan, /odom, /tf,
#     /imu, /joint_states stay always on. Waffle, house world, server only, 8 CPUs (this patch applied in
#     a throw-away container, one run each): no subscriber on the camera topics RTF 0.95; a subscriber on
#     /camera/image_raw 0.45; a subscriber on /camera/camera_info only 0.55 (no frame is rendered, but the
#     camera stays "active" for the Sensors system). Behaviour change: image_bridge also advertised the
#     image_transport sub-topics (/camera/image_raw/compressed, /compressedDepth, /theora, /zstd); a
#     parameter_bridge publishes the raw sensor_msgs/Image only, so those sub-topics no longer exist.
#
#  5. Nav2 collision monitor: the parameter files of turtlebot3_navigation2 (burger, burger_cam, waffle,
#     waffle_pi) have collision_monitor.scan.source_timeout 0.2 s. The monitor stops the robot ("Robot to stop
#     due to invalid source") when the newest scan is older than that; a 5 Hz scan is up to 0.2 s old plus its
#     delivery delay, so with the 5 Hz Waffle lidar the stock value stopped the Waffle for about 22 % of the
#     commands in the course's SLAM+Nav2 launch (measured: 47 of 204 and 60 of 269 zero commands; 0 of 242 with
#     the 10 Hz lidar, 0 of 217 with 0.5 s). The burger, whose lidar was always 5 Hz, stopped 0 of 212 and 0 of
#     289 in the same test, but it has the same zero-margin arithmetic, so all four files get 0.5 s (2.5 scan
#     periods). Trade-off: the monitor now acts on scans up to 0.5 s old, i.e. up to 0.13 m of travel at the
#     Waffle's 0.26 m/s maximum speed before a stale-scan stop (0.05 m with 0.2 s; the burger's maximum is
#     0.22 m/s). The obstacle polygons are unchanged.
#
# The script is idempotent and FAILS LOUDLY (exit 1) when the stock values are not there, so a
# package update that changes the files cannot silently produce an unpatched image.
# NOT recommended: the ogre (1.x) render engine for the sensors. Measured once, server only, with the
# camera and the 10 Hz lidar (the old settings): RTF 0.88 with ogre vs 0.39 with ogre2, so the engine
# IS the biggest multiplier of the render cost, but ogre 1.x cannot render the PBR wood texture
# (yellow/black "missing texture" walls) and gz-sensors#665 reports wrong gpu_lidar rays with an OGRE 1
# server engine; scan/image correctness was not verified. An earlier note here said the engine gave "no
# RTF gain with the Gazebo window on": the window is a separate process (`gz sim -g`, ogre2) and was not
# re-measured with ogre.
# The floating-camera packages generate their own ogre2 worlds (1 ms step); none of this touches them.
set -euo pipefail

# ROS' setup.bash is not `set -u` safe
set +u
# shellcheck disable=SC1091
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
set -u

SHARE=$(ros2 pkg prefix --share turtlebot3_gazebo)

python3 - "$SHARE/models/turtlebot3_waffle/model.sdf" <<'PY'
import re, sys
p = sys.argv[1]
s = open(p).read()
m = re.search(r'<sensor name="camera" type="camera">.*?</sensor>', s, re.S)
if m and '<width>640</width>' in m.group(0) and '<update_rate>15</update_rate>' in m.group(0):
    print(p, 'already patched')
    sys.exit(0)
if not m or '<width>1920</width>' not in m.group(0) or '<update_rate>30</update_rate>' not in m.group(0):
    sys.exit(f'{p}: stock 1920x1080 @ 30 Hz camera sensor not found')
b = m.group(0)
b = b.replace('<update_rate>30</update_rate>', '<update_rate>15</update_rate>')
b = b.replace('<width>1920</width>', '<width>640</width>').replace('<height>1080</height>', '<height>480</height>')
open(p, 'w').write(s[:m.start()] + b + s[m.end():])
print('patched', p)
PY

python3 - "$SHARE"/worlds/*.world <<'PY'
import re, sys
STEP_STOCK, RATE_STOCK = re.compile(r'<max_step_size>0\.001</max_step_size>'), re.compile(r'<real_time_update_rate>1000(?:\.0)?</real_time_update_rate>')
STEP_NEW, RATE_NEW = '<max_step_size>0.004</max_step_size>', '<real_time_update_rate>250.0</real_time_update_rate>'
failed = []
for p in sys.argv[1:]:
    s = open(p).read()
    if STEP_STOCK.search(s) and RATE_STOCK.search(s):
        s = STEP_STOCK.sub(STEP_NEW, s, count=1)
        s = RATE_STOCK.sub(RATE_NEW, s, count=1)
        open(p, 'w').write(s)
        print('patched', p)
    elif STEP_NEW in s and RATE_NEW in s:
        print(p, 'already patched')
    else:
        failed.append(p)
if failed:
    sys.exit('stock physics values (0.001 s step, 1000 Hz) not found in: ' + ', '.join(failed))
PY

# 3. lidar 10 Hz -> 5 Hz (waffle, waffle_pi; the burgers already have 5 Hz)
python3 - "$SHARE" <<'PY'
import re, sys
share = sys.argv[1]
failed = []
for model in ('waffle', 'waffle_pi'):
    p = f'{share}/models/turtlebot3_{model}/model.sdf'
    s = open(p).read()
    m = re.search(r'<sensor name="hls_lfcd_lds" type="gpu_lidar">.*?</sensor>', s, re.S)
    if not m or len(re.findall(r'<update_rate>', m.group(0))) != 1:
        failed.append(f'{p}: hls_lfcd_lds gpu_lidar sensor with one update_rate not found')
    elif '<update_rate>5</update_rate>' in m.group(0):
        print(p, 'lidar already 5 Hz')
    elif '<update_rate>10</update_rate>' in m.group(0):
        b = m.group(0).replace('<update_rate>10</update_rate>', '<update_rate>5</update_rate>')
        open(p, 'w').write(s[:m.start()] + b + s[m.end():])
        print('patched', p, '(lidar 10 Hz -> 5 Hz)')
    else:
        failed.append(f'{p}: stock 10 Hz lidar update_rate not found')
if failed:
    sys.exit('\n'.join(failed))
PY

# 4a. camera/image_raw and camera/camera_info through parameter_bridge with `lazy: true`
python3 - "$SHARE" <<'PY'
import sys
import yaml

share = sys.argv[1]
STOCK_INFO = '''- ros_topic_name: "camera/camera_info"
  gz_topic_name: "camera/camera_info"
  ros_type_name: "sensor_msgs/msg/CameraInfo"
  gz_type_name: "gz.msgs.CameraInfo"
  direction: GZ_TO_ROS
'''
LAZY = '''# Camera on demand (wsu-patch-tb3-sim): gz subscribes (= the camera renders) only while a ROS node subscribes.
- ros_topic_name: "camera/image_raw"
  gz_topic_name: "camera/image_raw"
  ros_type_name: "sensor_msgs/msg/Image"
  gz_type_name: "gz.msgs.Image"
  direction: GZ_TO_ROS
  lazy: true

- ros_topic_name: "camera/camera_info"
  gz_topic_name: "camera/camera_info"
  ros_type_name: "sensor_msgs/msg/CameraInfo"
  gz_type_name: "gz.msgs.CameraInfo"
  direction: GZ_TO_ROS
  lazy: true
'''

def entries(text):
    return {e['ros_topic_name']: e for e in (yaml.safe_load(text) or [])}

failed = []
for model in ('waffle', 'waffle_pi', 'burger_cam'):
    p = f'{share}/params/turtlebot3_{model}_bridge.yaml'
    s = open(p).read()
    e = entries(s)
    if 'camera/image_raw' in e:
        if e['camera/image_raw'].get('lazy') is True and e.get('camera/camera_info', {}).get('lazy') is True:
            print(p, 'already patched')
        else:
            failed.append(f'{p}: has a camera/image_raw entry that is not the patched lazy one')
        continue
    s = s.rstrip('\n') + '\n'
    if s.count(STOCK_INFO) != 1 or not s.endswith(STOCK_INFO):
        failed.append(f'{p}: stock camera/camera_info entry (last in the file) not found')
        continue
    new = s[:-len(STOCK_INFO)] + LAZY
    e = entries(new)
    assert e['camera/image_raw']['lazy'] is True and e['camera/camera_info']['lazy'] is True
    open(p, 'w').write(new)
    print('patched', p)
if failed:
    sys.exit('\n'.join(failed))
PY

# 4b. no image_bridge in the spawn launch file
python3 - "$SHARE/launch/spawn_turtlebot3.launch.py" <<'PY'
import re, sys
p = sys.argv[1]
s = open(p).read()
NODE = re.compile(r"    start_gazebo_ros_image_bridge_cmd = Node\(\n.*?\n    \)\n", re.S)
ADD = "    ld.add_action(start_gazebo_ros_image_bridge_cmd) if TURTLEBOT3_MODEL != 'burger' else None\n"
NOTE = ("    # wsu-patch-tb3-sim: no ros_gz_image image_bridge here. It subscribes to the gz camera topic\n"
        "    # unconditionally, so the camera would render all the time. /camera/image_raw and\n"
        "    # /camera/camera_info are lazy entries of params/turtlebot3_<model>_bridge.yaml instead.\n")
if "executable='image_bridge'" not in s and 'wsu-patch-tb3-sim' in s:
    print(p, 'already patched')
    sys.exit(0)
m = NODE.search(s)
if not m or "executable='image_bridge'" not in m.group(0) or s.count(ADD) != 1:
    sys.exit(f'{p}: stock image_bridge node / add_action lines not found')
s = s[:m.start()] + NOTE + s[m.end():]
s = s.replace(ADD, '')
compile(s, p, 'exec')
open(p, 'w').write(s)
print('patched', p)
PY

# 5. collision monitor scan source_timeout 0.2 -> 0.5 s in every Nav2 parameter file of turtlebot3_navigation2
python3 - "$(ros2 pkg prefix --share turtlebot3_navigation2)/param" <<'PY'
import glob, sys
param_dir = sys.argv[1]
# (the costmap layers spell it `observation_sources: scan` without quotes: this form is the collision monitor's only)
STOCK = '    observation_sources: ["scan"]\n    scan:\n      source_timeout: 0.2\n'
NEW = ('    observation_sources: ["scan"]\n    scan:\n'
       '      # wsu-patch-tb3-sim: 0.2 s is one 5 Hz scan period and stopped the robot ("invalid source"); 0.5 s = 2.5 periods\n'
       '      source_timeout: 0.5\n')
files = sorted(glob.glob(f'{param_dir}/*.yaml'))   # burger, burger_cam, waffle, waffle_pi (the humble/ sub-directory is not used)
failed = []
if not files:
    failed.append(f'{param_dir}: no parameter files found')
for p in files:
    s = open(p).read()
    if s.count(NEW) == 1:
        print(p, 'already patched')
    elif s.count(STOCK) == 1:
        open(p, 'w').write(s.replace(STOCK, NEW))
        print('patched', p, '(collision_monitor scan source_timeout 0.2 -> 0.5)')
    else:
        failed.append(f'{p}: stock collision_monitor scan source_timeout 0.2 not found')
if failed:
    sys.exit('\n'.join(failed))
PY
