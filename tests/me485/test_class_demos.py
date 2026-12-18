"""HW5 / lecture demos (shared/class_demos): each script against a live turtlesim_node."""

import math
import time

import pytest

from me485_support import CLASS_DEMOS


@pytest.fixture
def turtlesim(stack, probe):
    """turtlesim_node (Qt, so under a virtual X server) with its pose already flowing."""
    from turtlesim.msg import Pose
    pose = probe.collect('/turtle1/pose', Pose)
    stack.start(['ros2', 'run', 'turtlesim', 'turtlesim_node'], name='turtlesim', xvfb=True)
    assert pose.wait(1, timeout=60), 'turtlesim never published /turtle1/pose'
    return pose


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


@pytest.mark.ros
def test_call_spawn_service_creates_a_turtle(stack, probe, turtlesim):
    rc, out = stack.run(['python3', CLASS_DEMOS / 'call_spawn_service.py'], timeout=60)
    assert rc == 0, out
    assert 'Successfully spawned turtle: turtle20' in out
    assert probe.wait_for_topic('/turtle20/pose', timeout=10)


@pytest.mark.ros
def test_publish_to_topic_moves_turtle1(stack, turtlesim):
    start = turtlesim.latest
    proc = stack.start(['python3', CLASS_DEMOS / 'publish_to_topic.py'], name='publish_to_topic')
    deadline = time.monotonic() + 30
    moved = 0.0
    while time.monotonic() < deadline and moved < 0.5:
        time.sleep(0.5)
        now = turtlesim.latest
        moved = math.hypot(now.x - start.x, now.y - start.y)
    assert proc.alive(), proc.tail()
    assert moved >= 0.5, f'turtle1 only moved {moved:.2f}'
    assert turtlesim.latest.linear_velocity > 0.5


@pytest.mark.ros
def test_rotate_absolute_action_succeeds(stack, turtlesim):
    rc, out = stack.run(['python3', CLASS_DEMOS / 'rotate_absolute_action.py'], timeout=60)
    assert rc == 0, out
    assert 'Goal accepted' in out
    assert 'Action completed successfully' in out
    # The script asks for 3*pi/2, which turtlesim reports as -pi/2.
    assert abs(angle_diff(turtlesim.latest.theta, 3 * math.pi / 2)) < 0.1


@pytest.mark.ros
def test_subscribe_to_pose_receives_pose(stack, turtlesim):
    proc = stack.start(['python3', CLASS_DEMOS / 'subscribe_to_pose.py'], name='subscribe_to_pose')
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline and proc.log().count('Received Pose: x=') < 5:
        time.sleep(0.5)
    assert proc.log().count('Received Pose: x=') >= 5, proc.tail()


@pytest.mark.ros
def test_pose_plotter_subscribes_to_pose(stack, probe, turtlesim):
    """example_node.py opens a Matplotlib (Tk) window; it must come up and listen to /turtle1/pose."""
    proc = stack.start(['python3', CLASS_DEMOS / 'example_node.py'], name='example_node', xvfb=True)
    deadline = time.monotonic() + 60
    subscribers = []
    while time.monotonic() < deadline and not subscribers:
        time.sleep(0.5)
        assert proc.alive(), proc.tail()
        subscribers = [i for i in probe.node.get_subscriptions_info_by_topic('/turtle1/pose')
                       if i.node_name == 'turtle_pose_plotter']
    assert subscribers, proc.tail()
