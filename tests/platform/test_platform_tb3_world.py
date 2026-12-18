"""TurtleBot3 (waffle) in the stock turtlebot3_world, headless and OFFLINE.

Server-only `gz sim -s` + the TB3 spawn/bridge launch file + robot_state_publisher,
exactly what `ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py` does minus the
GUI client. Passes with `tests/run_in_docker.sh --network none` because Ground Plane and
Sun come from the pre-warmed Fuel cache. Also pins the Jazzy behaviour that /cmd_vel is
geometry_msgs/TwistStamped.
"""
import os
import time

import pytest
from ament_index_python.packages import get_package_share_directory

from wsu_helpers import spin_until

pytestmark = [pytest.mark.sim, pytest.mark.timeout(420)]


def test_tb3_waffle_world_publishes_sensors_and_drives(procs, rclpy_context):
    if not os.environ.get("DISPLAY"):
        pytest.skip("no DISPLAY: run through tests/run_all.sh (starts Xvfb)")
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Image, LaserScan

    share = get_package_share_directory("turtlebot3_gazebo")
    env = os.environ.copy()
    env["TURTLEBOT3_MODEL"] = "waffle"
    env["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(
        p for p in (env.get("GZ_SIM_RESOURCE_PATH", ""), os.path.join(share, "models")) if p)

    procs.start(["gz", "sim", "-s", "-r", "-v", "2",
                 os.path.join(share, "worlds", "turtlebot3_world.world")], "gzsim", env=env)
    procs.start(["ros2", "launch", "turtlebot3_gazebo", "spawn_turtlebot3.launch.py",
                 "x_pose:=-2.0", "y_pose:=-0.5"], "spawn", env=env)
    procs.start(["ros2", "launch", "turtlebot3_gazebo", "robot_state_publisher.launch.py",
                 "use_sim_time:=true"], "rsp", env=env)

    node = rclpy.create_node("wsu_tb3_probe", context=rclpy_context)
    got = {"scan": [], "odom": [], "image": [], "clock": []}
    node.create_subscription(LaserScan, "/scan", got["scan"].append, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom", got["odom"].append, 10)
    node.create_subscription(Image, "/camera/image_raw", got["image"].append, qos_profile_sensor_data)
    node.create_subscription(Clock, "/clock", got["clock"].append, 10)
    cmd = node.create_publisher(TwistStamped, "/cmd_vel", 10)
    ex = SingleThreadedExecutor(context=rclpy_context)
    ex.add_node(node)

    ok = spin_until(ex, lambda: all(got[k] for k in ("scan", "odom", "image")), 300)
    assert ok, {k: len(v) for k, v in got.items()}

    scan = got["scan"][-1]
    assert len(scan.ranges) == 360 and any(0.1 < r < 3.5 for r in scan.ranges)  # waffle sits among the pillars
    assert got["image"][-1].width > 0 and len(got["image"][-1].data) > 0

    x0 = got["odom"][-1].pose.pose.position.x
    t0, sim0 = time.monotonic(), got["clock"][-1].clock.sec + got["clock"][-1].clock.nanosec * 1e-9
    deadline = time.monotonic() + 60
    moved = False
    while time.monotonic() < deadline and not moved:
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x = 0.2
        cmd.publish(msg)
        ex.spin_once(timeout_sec=0.1)
        moved = abs(got["odom"][-1].pose.pose.position.x - x0) > 0.1
    assert moved, "robot did not move when /cmd_vel (TwistStamped) was published"

    sim1 = got["clock"][-1].clock.sec + got["clock"][-1].clock.nanosec * 1e-9
    print(f"TB3 waffle headless real-time factor ~ {(sim1 - sim0) / max(time.monotonic() - t0, 1e-3):.2f}")
