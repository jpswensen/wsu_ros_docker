"""TurtleBot3 waffle: the camera renders only while a ROS node subscribes, the lidar runs at 5 Hz.

docker/patch-tb3-sim.sh removes ros_gz_image's image_bridge (it subscribed to the gz camera topic
unconditionally) and bridges camera/image_raw and camera/camera_info through parameter_bridge with
`lazy: true`. gz sim only renders a camera that has a gz-transport subscriber (gz-sensors
CameraSensor::Update), so "no gz subscriber on /camera/image_raw" is the exact, timing-independent
criterion for "the camera does not render" (a real-time-factor threshold would depend on the machine).
Headless and OFFLINE like test_platform_tb3_world.py (turtlebot3_world: Ground Plane and Sun come from
the pre-warmed Fuel cache).
"""
import os
import statistics
import subprocess
import time

import pytest
from ament_index_python.packages import get_package_share_directory

from wsu_helpers import spin_until

pytestmark = [pytest.mark.sim, pytest.mark.timeout(600)]

SCALE = float(os.environ.get("WSU_TIMEOUT_SCALE", "1"))


def gz_subscribers(topic):
    """Number of gz-transport subscribers of `topic`; None while nobody publishes it yet."""
    out = subprocess.run(["gz", "topic", "-i", "-t", topic], capture_output=True, text=True,
                         timeout=60 * SCALE, env=os.environ.copy())
    text = out.stdout + out.stderr
    if "No publishers" in text or "Publishers" not in text:
        return None
    if "No subscribers" in text:
        return 0
    return sum(1 for line in text.split("Subscribers", 1)[1].splitlines() if "gz.msgs." in line)


def wait_until(predicate, timeout, interval=1.0):
    deadline = time.monotonic() + timeout * SCALE
    value = predicate()
    while not value and time.monotonic() < deadline:
        time.sleep(interval)
        value = predicate()
    return value


def scan_period(stamps):
    """Median distance (sim seconds) of consecutive scan stamps."""
    return statistics.median(b - a for a, b in zip(stamps, stamps[1:]))


def test_camera_renders_only_on_demand_and_scan_is_5hz(procs, rclpy_context, record_property):
    if not os.environ.get("DISPLAY"):
        pytest.skip("no DISPLAY: run through tests/run_all.sh (starts Xvfb)")
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, LaserScan

    share = get_package_share_directory("turtlebot3_gazebo")
    env = os.environ.copy()
    env["TURTLEBOT3_MODEL"] = "waffle"
    env["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(
        p for p in (env.get("GZ_SIM_RESOURCE_PATH", ""), os.path.join(share, "models")) if p)
    procs.start(["gz", "sim", "-s", "-r", "-v", "2",
                 os.path.join(share, "worlds", "turtlebot3_world.world")], "gzsim", env=env)
    procs.start(["ros2", "launch", "turtlebot3_gazebo", "spawn_turtlebot3.launch.py",
                 "x_pose:=-2.0", "y_pose:=-0.5"], "spawn", env=env)

    node = rclpy.create_node("wsu_camera_on_demand_probe", context=rclpy_context)
    scans, images, infos = [], [], []
    node.create_subscription(LaserScan, "/scan", scans.append, qos_profile_sensor_data)
    ex = SingleThreadedExecutor(context=rclpy_context)
    ex.add_node(node)

    def stamps(n):
        return [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in scans[-n:]]

    # ---- 1. the lidar is up and runs at 5 Hz in simulated time (exact, gz sim steps sensors in lock-step)
    assert spin_until(ex, lambda: len(scans) >= 12, 300 * SCALE), f"no /scan: {len(scans)} messages"
    assert scan_period(stamps(12)) == pytest.approx(0.2, abs=0.01), stamps(12)

    # ---- 2. nobody subscribed to the camera: no gz subscriber, so the camera sensor does not render
    topics = dict(node.get_topic_names_and_types())
    assert "sensor_msgs/msg/Image" in topics.get("/camera/image_raw", []), sorted(topics)
    assert "sensor_msgs/msg/CameraInfo" in topics.get("/camera/camera_info", []), sorted(topics)
    assert not [t for t in topics if t.startswith("/camera/image_raw/")], \
        f"image_transport sub-topics should be gone with image_bridge: {sorted(topics)}"
    assert wait_until(lambda: gz_subscribers("/camera/image_raw") is not None, 120), \
        "the camera never appeared in gz-transport"
    assert gz_subscribers("/camera/image_raw") == 0, "the bridge subscribes to the camera without a ROS subscriber"
    assert gz_subscribers("/camera/camera_info") == 0
    assert gz_subscribers("/scan") >= 1, "the scan bridge must stay always on"
    assert not images

    # ---- 3. a ROS subscriber on /camera/image_raw: the lazy bridge subscribes (<= ~1 s) and images arrive
    t0 = time.monotonic()
    image_sub = node.create_subscription(Image, "/camera/image_raw", images.append, 10)
    assert spin_until(ex, lambda: len(images) >= 1, 180 * SCALE), "no image after subscribing /camera/image_raw"
    record_property("seconds_to_first_image", round(time.monotonic() - t0, 1))
    image = images[-1]
    assert (image.width, image.height, image.encoding) == (640, 480, "rgb8")
    assert image.header.frame_id == "camera_rgb_frame"
    assert len(image.data) == 640 * 480 * 3
    assert gz_subscribers("/camera/image_raw") == 1
    assert gz_subscribers("/camera/camera_info") == 0, "an image subscriber must not pull camera_info"
    n = len(scans)
    assert spin_until(ex, lambda: len(scans) >= n + 12, 300 * SCALE)
    assert scan_period(stamps(12)) == pytest.approx(0.2, abs=0.01), "/scan rate changed while the camera renders"

    # ---- 4. subscriber gone: the bridge drops its gz subscription again (heartbeat 1 s)
    node.destroy_subscription(image_sub)
    assert wait_until(lambda: gz_subscribers("/camera/image_raw") == 0, 60), \
        "the camera keeps rendering after the last ROS subscriber left"

    # ---- 5. camera_info is lazy too, and a camera_info subscriber alone does not pull the image topic
    info_sub = node.create_subscription(CameraInfo, "/camera/camera_info", infos.append, 10)
    assert spin_until(ex, lambda: len(infos) >= 1, 120 * SCALE), "no camera_info after subscribing"
    assert (infos[-1].width, infos[-1].height) == (640, 480)
    assert gz_subscribers("/camera/camera_info") == 1
    assert gz_subscribers("/camera/image_raw") == 0
    node.destroy_subscription(info_sub)
    assert wait_until(lambda: gz_subscribers("/camera/camera_info") == 0, 60)
