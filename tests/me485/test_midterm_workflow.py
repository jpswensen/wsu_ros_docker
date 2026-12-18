"""Midterm project workflow on the TurtleBot3 simulator.

* the closed Gazebo House (doorway block, shared/ME485/turtlebot3_fixups),
* SLAM (SLAM Toolbox through Nav2's bringup, and Cartographer) producing /map,
* saving the map (nav2_map_server map_saver_cli and the HelperCode scripts), map_query_python.py,
* Nav2 on a saved map accepting and completing NavigateToPose goals (nav2_tutorial.py, nav2_waypoint_demo.py).

A burger is used (a Waffle whose camera is subscribed makes the software-rendered simulation several times slower
and these tests do not need the camera); the Nav2 parameter file differs only in the robot radius. The Waffle in this
launch file is covered by test_nav2_collision_monitor.py.
"""

import math
import re
import time

import pytest

from me485_support import ME485, odom_xy, scaled, start_tb3_sim

FIXUPS = ME485 / 'turtlebot3_fixups'
HELPER = ME485 / 'MidtermProject' / 'HelperCode'
CONTROLLER = ME485 / 'ControllerTutorial'

pytestmark = [pytest.mark.sim, pytest.mark.slow, pytest.mark.timeout(2400)]


def wait_until(predicate, timeout, period=0.5):
    deadline = time.monotonic() + scaled(timeout)
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(period)
    return bool(predicate())


def map_collector(probe, maxlen=None):
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    return probe.collect('/map', OccupancyGrid, qos=qos, maxlen=maxlen)


def occupied_cells(grid, threshold=65):
    # SLAM Toolbox publishes 100 for walls, Cartographer a probability (0..100, free space about 48).
    return sum(1 for value in grid.data if value >= threshold)


class Driver:
    """Publishes TwistStamped on /cmd_vel."""

    def __init__(self, probe, odom):
        from geometry_msgs.msg import TwistStamped
        self.msg_type = TwistStamped
        self.probe = probe
        self.odom = odom
        self.pub = probe.publisher('/cmd_vel', TwistStamped)

    def drive_distance(self, meters, speed=0.2, timeout=300):
        x0, y0 = odom_xy(self.odom.latest)
        deadline = time.monotonic() + scaled(timeout)
        while time.monotonic() < deadline:
            x, y = odom_xy(self.odom.latest)
            if math.hypot(x - x0, y - y0) >= meters:
                break
            msg = self.msg_type()
            msg.header.stamp = self.probe.node.get_clock().now().to_msg()
            msg.twist.linear.x = speed
            self.pub.publish(msg)
            time.sleep(0.05)
        self.pub.publish(self.msg_type())
        x, y = odom_xy(self.odom.latest)
        return math.hypot(x - x0, y - y0)


def read_pgm(path):
    """(width, height, max_value, bytes) of a binary PGM (P5) file."""
    data = path.read_bytes()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos)
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[pos:end])
        pos = end
    assert tokens[0] == b'P5'
    width, height, maxval = (int(t) for t in tokens[1:])
    return width, height, maxval, data[pos + 1:]


def save_map_with_cli(stack, path, *extra, attempts=4):
    """`ros2 run nav2_map_server map_saver_cli -f <path> [extra]`. The tool only waits 2 s for a map message, which a
    busy (software-rendered) simulation sometimes misses, so it is retried like a student would."""
    log = ''
    for _ in range(attempts):
        rc, log = stack.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', path, *extra], timeout=60)
        if rc == 0:
            return log
    pytest.fail(f'map_saver_cli kept failing:\n{log}')


def assert_saved_map(yaml_path, image_suffix):
    text = yaml_path.read_text()
    image = re.search(r'^image:\s*(\S+)', text, re.MULTILINE).group(1)
    assert image.endswith(image_suffix), text
    assert float(re.search(r'^resolution:\s*([\d.]+)', text, re.MULTILINE).group(1)) == pytest.approx(0.05)
    image_path = yaml_path.parent / image
    assert image_path.exists(), f'{image_path} missing'
    return image_path


def assert_map_has_walls(pgm_path):
    """Trinary map: 0 = occupied (black), 254 = free (white), 205 = unknown (grey)."""
    width, height, maxval, pixels = read_pgm(pgm_path)
    assert len(pixels) >= width * height
    occupied = sum(1 for p in pixels[:width * height] if p < 50)
    free = sum(1 for p in pixels[:width * height] if p >= 250)
    assert free >= 200 and occupied >= 20, f'map {width}x{height}: {occupied} occupied, {free} free pixels'


# ---------------------------------------------------------------------------------------------------------
# The closed house
# ---------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize('closed', [False, True], ids=['stock_house', 'closed_house'])
def test_closed_house_blocks_the_doorway(stack, probe, closed):
    """Looking through the doorway (x=1.11 in the south wall at y=-0.17) the lidar sees open space in the stock
    house and the replacement wall in ME485's closed house."""
    kwargs = {'launch_file': FIXUPS / 'turtlebot3_house_closed.launch.py', 'extra_args': ['gui:=false']} if closed \
        else {'world': 'turtlebot3_house'}
    _, topics = start_tb3_sim(stack, probe, model='burger', x=1.11, y=-1.2, timeout=400, **kwargs)
    scan = topics['scan'].wait(1)[-1]
    left = [r for r in scan.ranges[85:96] if math.isfinite(r)]      # +y, i.e. towards the doorway
    if closed:
        assert left and 0.8 < min(left) < 1.1, left      # the new wall's face, about 0.95 m away
    else:
        assert not left or min(left) > 1.3, left


# ---------------------------------------------------------------------------------------------------------
# SLAM + Nav2: map, save, query, navigate
# ---------------------------------------------------------------------------------------------------------

def test_slam_nav2_map_saving_and_navigation(stack, probe, tmp_path):
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import NavigateToPose
    from nav2_msgs.srv import SaveMap
    from rclpy.action import ActionClient
    from std_srvs.srv import Trigger

    launch = FIXUPS / 'turtlebot3_house_slam_nav2.launch.py'
    maps = map_collector(probe)

    # ---- Phase 1: SLAM while exploring --------------------------------------------------------------------
    sim, topics = start_tb3_sim(stack, probe, model='burger', x=-2.0, y=1.25, timeout=400, launch_file=launch,
                                extra_args=['gui:=false', 'rviz:=false'])
    saver = probe.node.create_client(SaveMap, '/map_saver/save_map')
    assert saver.wait_for_service(timeout_sec=scaled(120)), 'no /map_saver/save_map service\n' + sim.tail()
    assert maps.wait(1, timeout=300), 'SLAM never published /map\n' + sim.tail()

    driver = Driver(probe, topics['odom'])
    assert driver.drive_distance(0.8) > 0.6
    first_count = maps.count
    assert wait_until(lambda: maps.count > first_count and occupied_cells(maps.latest) >= 20, 300), \
        'the map never showed the walls'

    # HelperCode/map_saver_python.py (SaveMap service)
    py_map = tmp_path / 'py_map'
    rc, out = stack.run(['python3', HELPER / 'map_saver_python.py', py_map], timeout=120)
    assert rc == 0 and 'Map saved' in out, out
    image = assert_saved_map(tmp_path / 'py_map.yaml', '.png')
    assert image.stat().st_size > 100

    # `ros2 run nav2_map_server map_saver_cli -f ...` (the command from CommonROSCommands)
    cli_map = tmp_path / 'cli_map'
    save_map_with_cli(stack, cli_map)
    assert_map_has_walls(assert_saved_map(tmp_path / 'cli_map.yaml', '.pgm'))

    # HelperCode/map_query_python.py saves ~/pymap.* whenever the map changes
    home = tmp_path / 'home'
    home.mkdir()
    query = stack.start(['python3', HELPER / 'map_query_python.py'], name='map_query', env={'HOME': str(home)})
    assert wait_until(lambda: (home / 'pymap.yaml').exists() and (home / 'pymap.pgm').exists(), 120), query.tail()
    query.stop()
    assert_map_has_walls(home / 'pymap.pgm')

    sim.stop()

    # ---- Phase 2: navigate on the saved map ---------------------------------------------------------------
    from me485_support import tb3_share
    params = (tb3_share('turtlebot3_navigation2') / 'param' / 'burger.yaml').read_text()
    assert 'set_initial_pose: false' in params
    params_file = tmp_path / 'burger_initial_pose.yaml'
    params_file.write_text(params.replace('set_initial_pose: false', 'set_initial_pose: true'))   # AMCL starts at (0, 0)

    sim, topics = start_tb3_sim(stack, probe, model='burger', x=-2.0, y=1.25, timeout=400, launch_file=launch,
                                extra_args=['gui:=false', 'rviz:=false', 'slam:=False',
                                            f'map:={cli_map}.yaml', f'params_file:={params_file}'])
    active = probe.node.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
    assert active.wait_for_service(timeout_sec=scaled(120)), sim.tail()

    def nav2_is_active():
        future = active.call_async(Trigger.Request())
        deadline = time.monotonic() + 5
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        return future.done() and future.result().success

    assert wait_until(nav2_is_active, 300, period=2.0), 'Nav2 never became active\n' + sim.tail()

    # The course scripts send their (fixed) goals; the actions are accepted.
    rc_proc = stack.start(['python3', HELPER / 'nav2_tutorial.py'], name='nav2_tutorial')
    assert wait_until(lambda: 'Goal accepted' in rc_proc.log() or 'rejected' in rc_proc.log(), 120), rc_proc.tail()
    assert 'Goal accepted' in rc_proc.log(), rc_proc.tail()
    rc_proc.stop()

    # A goal on the known free space in front of the start pose completes.
    client = ActionClient(probe.node, NavigateToPose, 'navigate_to_pose')
    assert client.wait_for_server(timeout_sec=scaled(60))
    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x = 0.5
    goal.pose.pose.orientation.w = 1.0
    future = client.send_goal_async(goal)
    assert wait_until(future.done, 60)
    handle = future.result()
    assert handle.accepted
    result = handle.get_result_async()
    assert wait_until(result.done, 600, period=1.0), 'navigation did not finish\n' + sim.tail(30)
    assert result.result().status == GoalStatus.STATUS_SUCCEEDED, sim.tail(30)
    x, y = odom_xy(topics['odom'].latest)
    assert math.hypot(x - 0.5, y) < 0.5        # odom starts at the spawn pose, which is the map origin

    wp = stack.start(['python3', CONTROLLER / 'nav2_waypoint_demo.py'], name='nav2_waypoint_demo')
    assert wait_until(lambda: 'Goal accepted' in wp.log() or 'rejected' in wp.log(), 120), wp.tail()
    assert 'Goal accepted' in wp.log(), wp.tail()


# ---------------------------------------------------------------------------------------------------------
# Cartographer
# ---------------------------------------------------------------------------------------------------------

def test_cartographer_slam_produces_a_map(stack, probe, tmp_path):
    maps = map_collector(probe)
    sim, topics = start_tb3_sim(stack, probe, model='burger', x=-2.0, y=1.25, timeout=400,
                                launch_file=FIXUPS / 'turtlebot3_house_closed.launch.py', extra_args=['gui:=false'])
    carto = stack.start(['ros2', 'launch', 'turtlebot3_cartographer', 'cartographer.launch.py',
                         'use_sim_time:=True', 'use_rviz:=false'], name='cartographer')
    driver = Driver(probe, topics['odom'])
    assert maps.wait(1, timeout=300), 'Cartographer never published /map\n' + carto.tail()
    assert driver.drive_distance(0.6) > 0.4
    assert wait_until(lambda: occupied_cells(maps.latest, 50) >= 20, 300), 'the Cartographer map never showed the walls'

    # Cartographer publishes probabilities that sit around 48 for free space and only reach 55..75 for walls
    # (SLAM Toolbox publishes 0 / 100), so map_saver's default thresholds (free < 0.25, occupied > 0.65) turn the whole
    # map into "unknown". Thresholds between 0.49 and 0.5 give free / occupied pixels.
    save_map_with_cli(stack, tmp_path / 'carto_map', '--occ', '0.5', '--free', '0.49')
    assert_map_has_walls(assert_saved_map(tmp_path / 'carto_map.yaml', '.pgm'))
