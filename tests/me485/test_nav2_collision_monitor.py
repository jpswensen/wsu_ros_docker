"""Nav2's collision monitor must not stop the Waffle just because its lidar runs at 5 Hz.

docker/patch-tb3-sim.sh runs the Waffle's lidar at 5 Hz (one scan every 0.2 s). The TurtleBot3 Nav2 parameters
(turtlebot3_navigation2/param/waffle.yaml) have `collision_monitor.scan.source_timeout: 0.2`: any scan older than
that makes the monitor stop the robot ("Robot to stop due to invalid source"), and a scan is always a little
older than 0.2 s just before the next one arrives. With the stock 0.2 s about 22 % of the commanded velocities were
forced to zero in the SLAM+Nav2 launch (measured); the patched files use 0.5 s. The scan rate itself is checked in
tests/platform/test_platform_tb3_camera_on_demand.py and the value in test_platform_tb3_patch.py.

Drives the Waffle in place (a rotation, so it cannot approach a wall and trigger a legitimate stop) through the
collision monitor's input /cmd_vel_smoothed and counts the zero commands on its output /cmd_vel.
"""

import time

import pytest

from me485_support import ME485, scaled, start_tb3_sim

FIXUPS = ME485 / 'turtlebot3_fixups'

pytestmark = [pytest.mark.sim, pytest.mark.slow, pytest.mark.timeout(1800)]

COMMANDS = 250            # outputs counted (about 12 s of simulated time)
MAX_FORCED_STOPS = 0.02   # of them; the stock 0.2 s timeout gives about 0.22


def test_collision_monitor_does_not_stop_the_waffle_with_a_5hz_scan(stack, probe, record_property):
    from geometry_msgs.msg import TwistStamped
    from rclpy.parameter import Parameter

    outputs = probe.collect('/cmd_vel', TwistStamped, qos=10)
    start_tb3_sim(stack, probe, model='waffle', x=-2.0, y=1.25, timeout=900,
                  launch_file=FIXUPS / 'turtlebot3_house_slam_nav2.launch.py', extra_args=['gui:=false', 'rviz:=false'])

    deadline = time.monotonic() + scaled(600)
    while time.monotonic() < deadline:
        rc, out = stack.run(['ros2', 'lifecycle', 'get', '/collision_monitor'], timeout=30)
        if rc == 0 and out.startswith('active'):
            break
        time.sleep(2)
    else:
        pytest.fail('the collision monitor never became active')

    # The monitor compares the stamp of its input with the simulation clock: stamp with simulated time.
    probe.node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    command = probe.publisher('/cmd_vel_smoothed', TwistStamped)

    def is_zero(msg):
        return abs(msg.twist.linear.x) + abs(msg.twist.angular.z) < 1e-6

    # Count from the first forwarded command on (before the first scan arrived the monitor legitimately stops).
    first = None
    deadline = time.monotonic() + scaled(900)
    while time.monotonic() < deadline:
        msg = TwistStamped()
        msg.header.stamp = probe.node.get_clock().now().to_msg()
        msg.twist.angular.z = 0.3
        command.publish(msg)
        time.sleep(0.05)
        received = outputs.wait(0, timeout=0)         # snapshot of what arrived so far
        if first is None:
            first = next((i for i, m in enumerate(received) if not is_zero(m)), None)
        elif len(received) - first >= COMMANDS:
            counted = received[first:first + COMMANDS]
            break
    else:
        pytest.fail(f'only {0 if first is None else len(received) - first} commands came out of the collision monitor')
    command.publish(TwistStamped())

    stops = sum(1 for m in counted if is_zero(m))
    record_property('forced_stops', stops)
    record_property('commands', len(counted))
    assert stops <= MAX_FORCED_STOPS * len(counted), \
        f'the collision monitor zeroed {stops} of {len(counted)} commands (scan source_timeout too short for 5 Hz?)'
