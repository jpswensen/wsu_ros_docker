"""End-to-end: the floating_camera simulator, launched headless, through FloatingCamClient.

One simulator with the launch defaults (12 spheres, 1920x1080 camera) serves every test of this
module. It runs in its own ROS domain and Gazebo partition, so the module is `own_domain` (the
function-scoped isolation of tests/conftest.py does not apply). The launch and teardown code is
copied from tests/camera/camera_helpers.py, not imported.
"""
import os
import re
import signal
import subprocess
import time
import zlib

import numpy as np
import pytest
import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

import ME583_Helpers_F25 as helper

# 420 s, not 300: the first test also pays for the simulator start-up (Gazebo + first frame).
pytestmark = [pytest.mark.sim, pytest.mark.slow, pytest.mark.own_domain,
              pytest.mark.timeout(420)]

SCALE = float(os.environ.get('WSU_TIMEOUT_SCALE', '1'))
NUM_SPHERES = 12              # launch default: `sphere_positions` in camera_world.launch.py
FIRST_IMAGE_S = 240 * SCALE   # 1080p frames take ~1 s each under software rendering
FRAME_S = 60 * SCALE          # wait for one fresh frame
DETECT_S = 90 * SCALE         # wait until the detector finds all spheres
POSE_S = 60 * SCALE           # wait for the camera to reach a commanded pose


def own_isolation(tag):
    """(env, ROS domain id) for the simulator: its own ROS domain and Gazebo partition."""
    domain = 1 + zlib.crc32(f'{os.getpid()}:{tag}'.encode()) % 100
    env = dict(os.environ)
    env.update(
        ROS_DOMAIN_ID=str(domain),
        ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        GZ_PARTITION=f'me583_{os.getpid()}_{domain}',
        GZ_IP='127.0.0.1',
    )
    return env, domain


def _group_members(pgid):
    """PIDs of live (non-zombie) processes in process group `pgid`."""
    members = []
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        try:
            with open(f'/proc/{entry}/stat') as f:
                stat = f.read()
        except OSError:
            continue
        fields = stat.rpartition(')')[2].split()
        if fields[0] != 'Z' and int(fields[2]) == pgid:
            members.append(int(entry))
    return members


def _stop_simulator(proc, log_path):
    """Ctrl-C the launch, then SIGTERM/SIGKILL the process group; fail if anything survives."""
    pgid = proc.pid
    # like a user: SIGINT to `ros2 launch` only, it stops its children itself
    steps = ((signal.SIGINT, False, 30.0), (signal.SIGTERM, True, 10.0),
             (signal.SIGKILL, True, 5.0))
    for sig, whole_group, grace in steps:
        if not _group_members(pgid):
            break
        try:
            if whole_group:
                os.killpg(pgid, sig)
            else:
                os.kill(pgid, sig)
        except ProcessLookupError:
            pass
        deadline = time.monotonic() + grace
        while _group_members(pgid) and time.monotonic() < deadline:
            time.sleep(0.2)
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
    survivors = _group_members(pgid)
    crashed = re.findall(r'\[ERROR\] \[\w+\.py-\d+\]: process has died.*', log_path.read_text())
    assert not survivors, f'processes survived teardown: {survivors}'
    assert not crashed, crashed


def _wait_first_image(client, proc, log_path):
    deadline = time.monotonic() + FIRST_IMAGE_S
    while client.try_get_image() is None:
        if proc.poll() is not None:
            pytest.fail(f'simulator exited with {proc.returncode}:\n{log_path.read_text()[-3000:]}')
        if time.monotonic() > deadline:
            pytest.fail(f'no camera image within {FIRST_IMAGE_S:.0f} s:\n'
                        f'{log_path.read_text()[-3000:]}')
        time.sleep(0.5)


@pytest.fixture(scope='module')
def sim(tmp_path_factory):
    try:
        get_package_share_directory('floating_camera')
    except PackageNotFoundError:
        pytest.fail('floating_camera is not installed: source shared/ros2_camera_ws/install first')
    env, domain = own_isolation('me583_sim')
    log_path = tmp_path_factory.mktemp('sim') / 'camera_world.log'
    # the default-context node in this process must join the simulator's domain
    with pytest.MonkeyPatch.context() as mp, open(log_path, 'w') as log:
        mp.setenv('ROS_DOMAIN_ID', str(domain))
        mp.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
        rclpy.init()
        proc = subprocess.Popen(
            ['ros2', 'launch', 'floating_camera', 'camera_world.launch.py', 'headless:=true'],
            env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        client = None
        try:
            client = helper.FloatingCamClient()
            client.start()
            _wait_first_image(client, proc, log_path)
            yield client
        finally:
            if client is not None:
                client.stop()
                client.destroy_node()
            rclpy.shutdown()
            _stop_simulator(proc, log_path)


def _detect_spheres(client, count, timeout=DETECT_S):
    """Sphere centres from fresh frames, until `count` are found or `timeout` seconds pass."""
    deadline = time.monotonic() + timeout
    while True:
        centers = helper.find_sphere_centers(client.wait_for_image(timeout=FRAME_S))
        if len(centers) == count or time.monotonic() > deadline:
            return centers


def _wait_for_pose(client, target, timeout=POSE_S):
    deadline = time.monotonic() + timeout
    while True:
        pose = client.get_pose()
        if pose is not None and np.linalg.norm(np.asarray(pose.p) - target) < 1e-2:
            return
        if time.monotonic() > deadline:
            pytest.fail(f'camera did not reach {target.tolist()} within {timeout:.0f} s; '
                        f'last pose {None if pose is None else np.asarray(pose.p).tolist()}')
        time.sleep(0.05)


def test_default_view_shows_all_spheres(sim):
    centers = _detect_spheres(sim, NUM_SPHERES)
    assert len(centers) == NUM_SPHERES, f'detected {len(centers)} spheres, expected {NUM_SPHERES}'


def test_set_pose_moves_the_view(sim):
    before = _detect_spheres(sim, NUM_SPHERES)
    target = np.array([0.5, 2.0, -7.0])
    sim.publish_pose_rpy(tuple(target), (0.0, 0.0, 0.0))
    _wait_for_pose(sim, target)
    # a frame rendered before the camera reached the target may still arrive first; the frame
    # after it was rendered after the camera was already at the target
    sim.wait_for_image(timeout=FRAME_S)
    after = helper.find_sphere_centers(sim.wait_for_image(timeout=FRAME_S))
    assert len(before) > 0 and len(after) > 0, (len(before), len(after))
    shift = np.abs(after.mean(axis=0) - before.mean(axis=0)).max()
    assert shift > 5.0, f'view did not change after moving the camera (mean shift {shift:.2f} px)'
