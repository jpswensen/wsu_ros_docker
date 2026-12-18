"""ROS 2 graph smoke tests: pub/sub in-process, C++ talker -> rclpy, rclpy -> Python listener."""
import os
import subprocess
import time

import pytest

from wsu_helpers import spin_until

pytestmark = pytest.mark.ros


def test_inprocess_publisher_subscriber(rclpy_context):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String

    pub_node = rclpy.create_node("wsu_pub", context=rclpy_context)
    sub_node = rclpy.create_node("wsu_sub", context=rclpy_context)
    got = []
    sub_node.create_subscription(String, "wsu_topic", lambda m: got.append(m.data), 10)
    pub = pub_node.create_publisher(String, "wsu_topic", 10)
    ex = SingleThreadedExecutor(context=rclpy_context)
    ex.add_node(pub_node)
    ex.add_node(sub_node)

    def publish_and_check():
        pub.publish(String(data="hello"))
        return "hello" in got

    deadline = time.monotonic() + 30
    while time.monotonic() < deadline and not publish_and_check():
        ex.spin_once(timeout_sec=0.2)
    assert "hello" in got


def test_cpp_talker_to_rclpy_listener(rclpy_context, procs):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String

    talker = procs.start(["ros2", "run", "demo_nodes_cpp", "talker"], "talker")
    node = rclpy.create_node("wsu_listener", context=rclpy_context)
    got = []
    node.create_subscription(String, "chatter", lambda m: got.append(m.data), 10)
    ex = SingleThreadedExecutor(context=rclpy_context)
    ex.add_node(node)
    ok = spin_until(ex, lambda: len(got) >= 3, 40)
    assert ok, f"no /chatter messages; talker log:\n{procs.log_tail(talker)}"
    assert got[0].startswith("Hello World")

    # the CLI sees the same graph (no daemon: nothing is left running after the test)
    out = subprocess.run(["ros2", "topic", "list", "--no-daemon", "--spin-time", "8"], capture_output=True, text=True,
                         timeout=60)
    assert "/chatter" in out.stdout.split(), out.stdout + out.stderr


def test_rclpy_publisher_to_python_listener(rclpy_context, procs):
    import rclpy
    from std_msgs.msg import String

    listener = procs.start(["ros2", "run", "demo_nodes_py", "listener"], "listener")
    node = rclpy.create_node("wsu_talker", context=rclpy_context)
    pub = node.create_publisher(String, "chatter", 10)
    log = procs._tmp / f"listener.0.log"
    deadline = time.monotonic() + 40
    heard = False
    while time.monotonic() < deadline and not heard:
        pub.publish(String(data="wsu-roundtrip"))
        time.sleep(0.3)
        heard = "wsu-roundtrip" in log.read_text(errors="replace")
    assert heard, f"python listener did not hear us:\n{procs.log_tail(listener)}"
