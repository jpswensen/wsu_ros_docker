"""HW6 with the course robot: TurtleBot3 Waffle (5 Hz lidar + 640x480 camera on demand) in the empty world and in
the Gazebo House.

The stock TurtleBot3 launch components are used headless (see launch/tb3_headless.launch.py). Without a GPU the
Waffle's camera is expensive: it renders only while a ROS node subscribes (docker/patch-tb3-sim.sh), and these tests
subscribe to it, so they are slow and are given long timeouts. The real-time factor is recorded in the report
(`-rP` shows it) with the camera rendering and again after the subscribers are gone (camera idle).
"""

import math
import statistics
import time

import numpy as np
import pytest

from me485_support import odom_xy, scaled, sim_real_time_factor, start_tb3_sim

pytestmark = [pytest.mark.sim, pytest.mark.slow, pytest.mark.timeout(1500)]


@pytest.mark.parametrize('world, x, y', [('empty_world', 0.0, 0.0), ('turtlebot3_house', -2.0, -0.5)])
def test_waffle_publishes_scan_odom_camera_and_obeys_cmd_vel(stack, probe, record_property, world, x, y):
    from geometry_msgs.msg import TwistStamped
    from sensor_msgs.msg import CameraInfo, Image

    images = probe.collect('/camera/image_raw', Image, maxlen=2)
    infos = probe.collect('/camera/camera_info', CameraInfo, maxlen=2)
    _, topics = start_tb3_sim(stack, probe, world=world, model='waffle', x=x, y=y, timeout=900)

    scan = topics['scan'].latest
    assert len(scan.ranges) == 360
    # The patched waffle lidar runs at 5 Hz in simulated time (gz sim steps its sensors in lock-step: exact).
    scans = topics['scan'].wait(12, timeout=300)
    assert len(scans) >= 12, 'fewer than 12 scans'
    stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in scans[-12:]]
    assert statistics.median(b - a for a, b in zip(stamps, stamps[1:])) == pytest.approx(0.2, abs=0.01)
    if world == 'turtlebot3_house':
        assert any(math.isfinite(r) for r in scan.ranges), 'the lidar sees nothing in the house'
    assert topics['odom'].latest.header.frame_id == 'odom'

    # Camera: one full frame (rendering is slow without a GPU). The subscriptions above made the lazy bridge
    # subscribe to the camera, so it renders.
    frames = images.wait(1, timeout=900)
    assert frames, 'no /camera/image_raw message'
    image = frames[-1]
    assert image.encoding == 'rgb8' and image.header.frame_id == 'camera_rgb_frame'
    assert (image.width, image.height) == (640, 480)           # the image's cheaper camera (stock: 1920x1080)
    pixels = np.frombuffer(bytes(image.data), dtype=np.uint8)
    assert pixels.size == image.width * image.height * 3
    assert pixels.std() > 5, 'camera image is blank'
    info = infos.wait(1, timeout=60)[-1]
    assert (info.width, info.height) == (image.width, image.height)

    rtf = sim_real_time_factor(stack, seconds=15)
    record_property('real_time_factor', rtf)
    print(f'\n[{world}] Waffle real-time factor (software rendering, camera subscribed): {rtf}')

    # Nobody subscribes to the camera any more: it stops rendering (see test_platform_tb3_camera_on_demand.py for
    # the exact check). Recorded, not asserted: the speed-up depends on the machine.
    probe.stop_collecting(images)
    probe.stop_collecting(infos)
    time.sleep(5)
    rtf_idle = sim_real_time_factor(stack, seconds=15)
    record_property('real_time_factor_camera_idle', rtf_idle)
    print(f'[{world}] Waffle real-time factor (camera idle): {rtf_idle}')

    # TwistStamped on /cmd_vel moves the robot.
    publisher = probe.publisher('/cmd_vel', TwistStamped)
    x0, y0 = odom_xy(topics['odom'].latest)
    deadline = time.monotonic() + scaled(600)
    clock = probe.node.get_clock()
    moved = 0.0
    while time.monotonic() < deadline and moved < 0.12:
        msg = TwistStamped()
        msg.header.stamp = clock.now().to_msg()
        msg.twist.linear.x = 0.15
        publisher.publish(msg)
        time.sleep(0.05)
        x1, y1 = odom_xy(topics['odom'].latest)
        moved = math.hypot(x1 - x0, y1 - y0)
    publisher.publish(TwistStamped())
    assert moved >= 0.12, f'the robot only moved {moved:.3f} m'
