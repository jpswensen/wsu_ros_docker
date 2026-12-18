"""HW6: the TurtleBot3 simulator (gz sim) - /scan, /odom, /cmd_vel (TwistStamped on Jazzy) and add_object_gazebo.py.

A burger (lidar only) in the empty world is used for everything that does not need the camera: without a GPU
the Waffle's camera makes the simulation several times slower. The Waffle itself is covered in
test_hw6_waffle_house.py.
"""

import math
import time
from types import SimpleNamespace

import pytest

from me485_support import ME485, odom_xy, scaled, start_tb3_sim

ADD_OBJECT = ME485 / 'HW6' / 'add_object_gazebo.py'

# The first test also pays for starting the simulator (see start_tb3_sim).
pytestmark = pytest.mark.timeout(600)


@pytest.fixture(scope='module')
def burger(module_stack, module_probe):
    from geometry_msgs.msg import TwistStamped
    proc, topics = start_tb3_sim(module_stack, module_probe, world='empty_world', model='burger')
    return SimpleNamespace(
        stack=module_stack, probe=module_probe, proc=proc, scan=topics['scan'], odom=topics['odom'],
        cmd=module_probe.publisher('/cmd_vel', TwistStamped))


def yaw_of(odom_msg):
    q = odom_msg.pose.pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def drive(burger, linear, angular, seconds=None, until=None, timeout=180.0):
    """Publish TwistStamped at 20 Hz (wall clock) until `until()` is true / `seconds` passed; then stop."""
    from geometry_msgs.msg import TwistStamped
    clock = burger.probe.node.get_clock()
    deadline = time.monotonic() + (seconds if seconds is not None else timeout)
    while time.monotonic() < deadline:
        msg = TwistStamped()
        msg.header.stamp = clock.now().to_msg()
        msg.twist.linear.x = linear
        msg.twist.angular.z = angular
        burger.cmd.publish(msg)
        if until is not None and until():
            break
        time.sleep(0.05)
    stop = TwistStamped()
    burger.cmd.publish(stop)


@pytest.mark.sim
def test_scan_and_odom_are_published(burger):
    scan = burger.scan.latest
    assert len(scan.ranges) == 360
    assert scan.header.frame_id == 'base_scan'
    assert scan.range_max == pytest.approx(3.5)
    odom = burger.odom.latest
    assert odom.header.frame_id == 'odom'
    assert odom.child_frame_id == 'base_footprint'
    # The empty world has nothing in range of the lidar.
    assert not any(math.isfinite(r) for r in scan.ranges)


@pytest.mark.sim
@pytest.mark.slow
def test_add_object_gazebo_places_a_cone_the_lidar_sees(burger):
    odom = burger.odom.latest
    x, y = odom_xy(odom)
    yaw = yaw_of(odom)
    cone_x, cone_y = x + 0.8 * math.cos(yaw), y + 0.8 * math.sin(yaw)   # world == odom frame in the empty world

    rc, out = burger.stack.run(['python3', ADD_OBJECT, '--x', f'{cone_x:.3f}', '--y', f'{cone_y:.3f}'], timeout=180)
    assert rc == 0, out
    assert "Spawned 'traffic_cone'" in out

    rc, models = burger.stack.run(['gz', 'model', '--list'], timeout=30)
    assert 'traffic_cone' in models

    def cone_in_front(scan):
        window = [r for i, r in enumerate(scan.ranges)
                  if (i < 12 or i > 348) and math.isfinite(r)]    # +-12 degrees ahead of the robot
        return window and min(window) < 1.0

    deadline = time.monotonic() + 120
    seen = False
    while time.monotonic() < deadline and not seen:
        seen = bool(cone_in_front(burger.scan.latest))
        time.sleep(0.5)
    assert seen, 'the lidar never saw the cone'

    # Spawning the same name twice fails with a helpful message; --remove deletes the cone again.
    rc, out = burger.stack.run(['python3', ADD_OBJECT, '--x', '2', '--y', '2'], timeout=60)
    assert rc != 0 and 'traffic_cone' in out
    rc, out = burger.stack.run(['python3', ADD_OBJECT, '--remove', 'traffic_cone'], timeout=60)
    assert rc == 0, out
    rc, models = burger.stack.run(['gz', 'model', '--list'], timeout=30)
    assert 'traffic_cone' not in models


@pytest.mark.sim
@pytest.mark.slow
def test_add_object_gazebo_builds_a_wall_the_lidar_sees(burger):
    """Midterm Problem 1: rectangular obstacles (walls) placed with the same helper."""
    odom = burger.odom.latest
    x, y = odom_xy(odom)
    yaw = yaw_of(odom)
    wall_x, wall_y = x + 1.2 * math.cos(yaw), y + 1.2 * math.sin(yaw)
    rc, out = burger.stack.run(
        ['python3', ADD_OBJECT, '--box', '0.1', '1.5', '0.5', '--name', 'wall_1', '--x', f'{wall_x:.3f}',
         '--y', f'{wall_y:.3f}', '--yaw', f'{math.degrees(yaw):.1f}'], timeout=120)
    assert rc == 0, out

    def wall_range():
        window = [r for i, r in enumerate(burger.scan.latest.ranges) if (i < 5 or i > 355) and math.isfinite(r)]
        return min(window) if window else None

    assert wait_until_true(lambda: wall_range() is not None, 120), 'the lidar never saw the wall'
    assert wall_range() == pytest.approx(1.2 - 0.05, abs=0.1)       # front face of the 0.1 m thick wall
    rc, out = burger.stack.run(['python3', ADD_OBJECT, '--remove', 'wall_1'], timeout=60)
    assert rc == 0, out


def wait_until_true(predicate, timeout):
    deadline = time.monotonic() + scaled(timeout)
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.5)
    return bool(predicate())


@pytest.mark.sim
@pytest.mark.slow
def test_twist_stamped_cmd_vel_moves_the_robot(burger):
    start = burger.odom.latest
    x0, y0 = odom_xy(start)
    drive(burger, 0.15, 0.0, until=lambda: math.hypot(*(a - b for a, b in zip(odom_xy(burger.odom.latest), (x0, y0)))) > 0.15)
    time.sleep(1.0)
    x1, y1 = odom_xy(burger.odom.latest)
    assert math.hypot(x1 - x0, y1 - y0) > 0.1
    assert abs(burger.odom.latest.twist.twist.linear.x) < 0.05      # the zero command stopped it

    # Turning in place changes the heading and not the position.
    yaw0 = yaw_of(burger.odom.latest)
    drive(burger, 0.0, 0.8, until=lambda: abs(math.atan2(math.sin(yaw_of(burger.odom.latest) - yaw0),
                                                        math.cos(yaw_of(burger.odom.latest) - yaw0))) > 0.3)
    time.sleep(1.0)
    yaw1 = yaw_of(burger.odom.latest)
    assert abs(math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0))) > 0.25


@pytest.mark.sim
@pytest.mark.slow
def test_plain_twist_on_cmd_vel_does_not_move_the_robot(burger):
    """Jazzy: /cmd_vel is geometry_msgs/TwistStamped; code that still publishes Twist must be changed."""
    before = odom_xy(burger.odom.latest)
    publisher = burger.stack.start(
        ['ros2', 'topic', 'pub', '-r', '20', '/cmd_vel', 'geometry_msgs/msg/Twist', '{linear: {x: 0.2}}'],
        name='twist_pub')
    time.sleep(scaled(20))
    assert publisher.alive(), publisher.tail()
    publisher.stop()
    after = odom_xy(burger.odom.latest)
    assert math.hypot(after[0] - before[0], after[1] - before[1]) < 0.02


@pytest.mark.ros
def test_add_object_gazebo_without_simulator_explains_itself(stack):
    rc, out = stack.run(['python3', ADD_OBJECT], timeout=60)
    assert rc != 0
    assert 'No running Gazebo world found' in out
