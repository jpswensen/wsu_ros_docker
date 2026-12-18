"""ControllerTutorial: the go-to-waypoint controllers drive the simulated TurtleBot3 (TwistStamped /cmd_vel).

A burger in the empty world is used (the controllers only need /odom and /scan). The controllers drive the robot
around a 1.5 m square starting at the world origin.
"""

import math
import signal
import time

import pytest

from me485_support import ME485, odom_xy, scaled, start_tb3_sim

TUTORIAL = ME485 / 'ControllerTutorial'

pytestmark = pytest.mark.timeout(900)


@pytest.fixture(scope='module')
def sim(module_stack, module_probe):
    proc, topics = start_tb3_sim(module_stack, module_probe, world='empty_world', model='burger')
    return module_stack, module_probe, topics


def wait_until(predicate, timeout, period=1.0):
    deadline = time.monotonic() + scaled(timeout)
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(period)
    return predicate()


def distance_to(odom, point):
    x, y = odom_xy(odom.latest)
    return math.hypot(x - point[0], y - point[1])


@pytest.mark.sim
@pytest.mark.slow
def test_untuned_controller_reaches_the_first_waypoint_and_stops_cleanly(sim):
    stack, probe, topics = sim
    odom = topics['odom']
    proc = stack.start(['python3', TUTORIAL / 'controller_demo_notune.py'], name='controller_notune')

    # waypoints: (0,0) -> (1.5,0) -> (1.5,1.5) -> ...  The robot starts at (0,0), so (1.5,0) is the first goal.
    assert wait_until(lambda: distance_to(odom, (1.5, 0.0)) < 0.35 or not proc.alive(), 360, 2.0), \
        f'robot at {odom_xy(odom.latest)} after the timeout\n{proc.tail()}'
    assert proc.alive(), proc.tail()
    assert distance_to(odom, (1.5, 0.0)) < 0.35

    # Ctrl-C: the node stops the robot and exits without a traceback.
    proc.signal_group(signal.SIGINT)
    assert wait_until(lambda: not proc.alive(), 30, 0.5), 'controller did not exit on SIGINT'
    assert 'Traceback' not in proc.log(), proc.tail()
    time.sleep(scaled(3))
    assert abs(odom.latest.twist.twist.linear.x) < 0.05


@pytest.mark.sim
@pytest.mark.slow
def test_tuned_controller_makes_progress_toward_its_goal(sim):
    """controller_demo.py (with its autotuning laps) also drives the robot; from wherever the previous test left it,
    the first goal of a lap is the origin."""
    stack, probe, topics = sim
    odom = topics['odom']
    start_distance = distance_to(odom, (0.0, 0.0))
    proc = stack.start(['python3', TUTORIAL / 'controller_demo.py'], name='controller_tuned')

    assert wait_until(lambda: distance_to(odom, (0.0, 0.0)) < start_distance - 0.6 or not proc.alive(), 360, 2.0), \
        f'robot at {odom_xy(odom.latest)} after the timeout\n{proc.tail()}'
    assert proc.alive(), proc.tail()
    assert 'Autotune' in proc.log()
    proc.signal_group(signal.SIGINT)
    assert wait_until(lambda: not proc.alive(), 30, 0.5)
    assert 'Traceback' not in proc.log(), proc.tail()
