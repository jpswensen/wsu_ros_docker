"""Headless Gazebo Harmonic smoke test.

Proves the rendering setup that every camera / TurtleBot3 test relies on: with only
Xvfb + Mesa llvmpipe (software GL, set up by tests/run_all.sh) `gz sim -s` renders

  * a `camera` sensor      (a red box must show up as red pixels)
  * a `gpu_lidar` sensor   (the box face must be measured at ~1.5 m)

and ros_gz_bridge delivers both to ROS 2 (sensor_msgs/Image, sensor_msgs/LaserScan).
"""
import math
import os

import pytest

from wsu_helpers import spin_until

pytestmark = [pytest.mark.sim, pytest.mark.timeout(300)]

WORLD = """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="wsu_headless">
    <physics name="fast" type="ode"><max_step_size>0.01</max_step_size></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.2 0.3 0.8 1</background></scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.1 0.1 0.1 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground"><static>true</static><link name="l">
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
        <material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material></visual>
      <collision name="c"><geometry><plane><normal>0 0 1</normal></plane></geometry></collision>
    </link></model>
    <model name="red_box"><static>true</static><pose>2 0 0.5 0 0 0</pose><link name="l">
      <visual name="v"><geometry><box><size>1 3 1</size></box></geometry>
        <material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual>
      <collision name="c"><geometry><box><size>1 3 1</size></box></geometry></collision>
    </link></model>
    <model name="rig"><static>true</static><pose>0 0 0.5 0 0 0</pose><link name="l">
      <sensor name="camera" type="camera">
        <update_rate>10</update_rate><topic>wsu/camera</topic><always_on>true</always_on>
        <camera><horizontal_fov>1.2</horizontal_fov>
          <image><width>160</width><height>120</height><format>R8G8B8</format></image>
          <clip><near>0.1</near><far>20</far></clip></camera>
      </sensor>
      <sensor name="lidar" type="gpu_lidar">
        <update_rate>10</update_rate><topic>wsu/scan</topic><always_on>true</always_on>
        <lidar>
          <scan><horizontal><samples>90</samples><min_angle>-0.5</min_angle><max_angle>0.5</max_angle></horizontal></scan>
          <range><min>0.1</min><max>10</max><resolution>0.01</resolution></range>
        </lidar>
      </sensor>
    </link></model>
  </world>
</sdf>
"""


@pytest.fixture
def headless_world(tmp_path, procs):
    if not os.environ.get("DISPLAY"):
        pytest.skip("no DISPLAY: run through tests/run_all.sh (starts Xvfb)")
    world = tmp_path / "wsu_headless.sdf"
    world.write_text(WORLD)
    env = os.environ.copy()
    sim = procs.start(["gz", "sim", "-s", "-r", "-v", "3", str(world)], "gzsim", env=env)
    procs.start(["ros2", "run", "ros_gz_bridge", "parameter_bridge",
                 "/wsu/camera@sensor_msgs/msg/Image[gz.msgs.Image",
                 "/wsu/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"], "bridge")
    return sim


def test_camera_and_gpu_lidar_render_headless(headless_world, procs, rclpy_context):
    import numpy as np
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, LaserScan

    node = rclpy.create_node("wsu_sensor_probe", context=rclpy_context)
    images, scans = [], []
    node.create_subscription(Image, "/wsu/camera", images.append, qos_profile_sensor_data)
    node.create_subscription(LaserScan, "/wsu/scan", scans.append, qos_profile_sensor_data)
    ex = SingleThreadedExecutor(context=rclpy_context)
    ex.add_node(node)

    ok = spin_until(ex, lambda: images and scans, 200)
    assert ok, (f"images={len(images)} scans={len(scans)}\n--- gz sim ---\n{procs.log_tail(headless_world)}")

    img = images[-1]
    assert (img.width, img.height, img.encoding) == (160, 120, "rgb8")
    px = np.frombuffer(img.data, dtype=np.uint8).reshape(img.height, img.width, 3).astype(int)
    assert px.max() - px.min() > 40, "image is (nearly) uniform: nothing was rendered"
    red = (px[..., 0] > 80) & (px[..., 1] < 40) & (px[..., 2] < 40)
    assert red.sum() > 200, (f"red box not visible ({red.sum()} red pixels); channel means "
                             f"{px.reshape(-1, 3).mean(0)}, centre pixel {px[60, 80]}, corner {px[0, 0]}, "
                             f"bottom {px[119, 80]}")
    # the blue-ish sky/background and the grey ground must be there too
    assert ((px[..., 2] > px[..., 0] + 40)).any()

    scan = scans[-1]
    finite = [r for r in scan.ranges if math.isfinite(r)]
    assert len(scan.ranges) == 90 and finite, "lidar returned no hits"
    assert min(finite) == pytest.approx(1.5, abs=0.15), f"expected the box face at 1.5 m, got {min(finite)}"
