"""floating_camera on a headless gz sim: image, camera_info, spheres, set_pose, cmd_vel.

One simulator (default launch arguments, 1920x1080 camera) is shared by the tests of this
module (hence `own_domain`: the simulator sets up its own ROS domain / Gazebo partition).
The launch-argument tests are in test_floating_camera_launch_args.py.
"""
import math
import time

import numpy as np
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, Image

from camera_helpers import (
    DEFAULT_CAMERA_K, detect_color_blobs, hue_distance, image_to_array, me583_blob_count,
    pose_tuple, quat_from_axis_angle, view_blobs, wait_for_view)

pytestmark = [pytest.mark.sim, pytest.mark.own_domain, pytest.mark.timeout(420)]

IMAGE_TOPIC = "/floating_camera/floating_camera/image_raw"
INFO_TOPIC = "/floating_camera/floating_camera/camera_info"
FIRST_IMAGE_TIMEOUT = 180.0   # 1080p frames take ~1 s each under software rendering

# launch default: 12 spheres from launch/camera_world.launch.py (`sphere_positions`)
DEFAULT_SPHERES = [
    (-3.89273, 0.24558, 10), (-2.74558, -1.39273, 10), (-2.25442, 1.39273, 10),
    (-1.10727, -0.24558, 10), (-1.28171, -0.59767, 12), (0.59767, -1.28171, 12),
    (1.28171, 0.59767, 12), (-0.59767, 1.28171, 12), (2.63398, 0.36603, 16),
    (3.63397, -1.36603, 16), (5.36602, -0.36603, 16), (4.36603, 1.36603, 16)]
SPHERE_RADIUS = 0.05
IDENTITY = (0.0, 0.0, 0.0, 1.0)
# what the default view must show: Classic's flat 0.4 * colour spheres
VIEW = dict(spheres=DEFAULT_SPHERES, k=DEFAULT_CAMERA_K, radius=SPHERE_RADIUS, rgb_tol=6.0)


@pytest.fixture(scope="module")
def sim(module_sims):
    sim = module_sims.launch("floating_camera", "camera_world.launch.py", "floating_default")
    client = module_sims.client(sim)
    client.subscribe("image", Image, IMAGE_TOPIC, depth=1)     # ME583 uses depth 1, reliable
    client.subscribe("info", CameraInfo, INFO_TOPIC)
    client.subscribe("pose", PoseStamped, "/floating_camera/pose", depth=10, history=1)
    try:
        client.wait_for("image", FIRST_IMAGE_TIMEOUT, what="first camera image")
    except BaseException:
        sim.assert_alive()
        raise
    return sim, client


def test_image_raw_has_intrinsics_resolution_and_encoding(sim):
    _, client = sim
    msg = client.wait_for("image", 60)
    assert (msg.width, msg.height) == (1920, 1080)
    assert msg.encoding == "rgb8"
    assert msg.step == 1920 * 3
    assert len(msg.data) == 1920 * 1080 * 3
    assert msg.header.frame_id == "floating_camera_optical_frame"


def test_camera_info_matches_intrinsics_yaml(sim):
    _, client = sim
    with open(get_package_share_directory("floating_camera")
              + "/config/camera_intrinsics.yaml") as f:
        intr = yaml.safe_load(f)
    info = client.wait_for("info", 60)
    assert (info.width, info.height) == (intr["image_width"], intr["image_height"])
    assert info.distortion_model == intr["distortion_model"]
    np.testing.assert_allclose(info.k, intr["camera_matrix"]["data"], atol=0.05)
    np.testing.assert_allclose(info.p, intr["projection_matrix"]["data"], atol=0.05)
    np.testing.assert_allclose(info.r, intr["rectification_matrix"]["data"], atol=1e-6)
    np.testing.assert_allclose(info.d, intr["distortion_coefficients"]["data"], atol=1e-9)


def test_default_view_shows_the_coloured_spheres(sim):
    _, client = sim
    client.set_pose((0.0, 0.0, 0.0), IDENTITY)
    msg = wait_for_view(client, "image", position=(0.0, 0.0, 0.0), quaternion=IDENTITY, **VIEW)
    rgb = image_to_array(msg)
    blobs = view_blobs(rgb, position=(0.0, 0.0, 0.0), quaternion=IDENTITY, **VIEW)
    assert len(blobs) == 12        # the launch default: 12 spheres, all inside the image
    # twelve distinct hues, spread over the colour wheel
    hues = sorted(b["hue"] for b in blobs)
    assert min(hue_distance(a, b) for a, b in zip(hues, hues[1:])) > 20.0
    # the neutral grey background of the Classic scene (0.7 * 255) and the ME583 detector
    assert np.abs(rgb[5, 5].astype(int) - 179).max() <= 3
    assert me583_blob_count(rgb) == 12


def test_set_pose_moves_the_camera_and_the_image(sim):
    _, client = sim
    client.set_pose((0.0, 0.0, 0.0), IDENTITY)
    before = image_to_array(wait_for_view(
        client, "image", position=(0.0, 0.0, 0.0), quaternion=IDENTITY, **VIEW))

    position = (0.7, -0.3, -2.0)
    quaternion = quat_from_axis_angle((0.2, 1.0, 0.1), 0.15)   # optical-frame orientation
    client.set_pose(position, quaternion)

    def reached(msg):
        p, q = pose_tuple(msg)
        return np.allclose(p, position, atol=1e-6) and np.allclose(q, quaternion, atol=1e-6)

    pose = client.wait_for("pose", 10, reached, what="/floating_camera/pose to follow set_pose")
    assert pose.header.frame_id == "world"

    after = image_to_array(wait_for_view(
        client, "image", position=position, quaternion=quaternion, **VIEW))
    assert np.abs(after.astype(int) - before.astype(int)).mean() > 0.2


def _stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def _while_changing(stamps, values):
    """(stamps, values) restricted to the stretch in which `values` keeps changing."""
    stamps, values = np.asarray(stamps), np.asarray(values)
    changed = np.nonzero(np.abs(np.diff(values)) > 1e-9)[0]
    assert len(changed), "the pose never changed"
    return stamps[changed[0]: changed[-1] + 2], values[changed[0]: changed[-1] + 2]


def test_cmd_vel_integrates_linear_and_angular_velocity(sim):
    _, client = sim
    start = (0.0, 0.0, -5.0)
    client.set_pose(start, IDENTITY)
    client.wait_for("pose", 10, lambda m: np.allclose(pose_tuple(m)[0], start), what="start pose")
    time.sleep(0.5)

    # 0.5 m/s along the optical axis for 4 s
    first = len(client.history("pose"))
    client.cmd_vel(linear=(0.0, 0.0, 0.5))
    time.sleep(4.0)
    client.cmd_vel()
    time.sleep(0.5)
    samples = client.history("pose")[first:]
    stopped_at = pose_tuple(samples[-1])[0]
    t, z = _while_changing([_stamp(m) for m in samples],
                           [pose_tuple(m)[0][2] for m in samples])
    assert t[-1] - t[0] > 3.0, "camera did not keep moving"
    assert np.polyfit(t, z, 1)[0] == pytest.approx(0.5, rel=0.03)
    assert stopped_at[2] - start[2] == pytest.approx(0.5 * (t[-1] - t[0]), abs=0.05)
    np.testing.assert_allclose(stopped_at[:2], start[:2], atol=1e-6)
    assert 1.8 < stopped_at[2] - start[2] < 3.0

    # the simulator camera followed: it now looks from the final pose
    wait_for_view(client, "image", position=stopped_at, quaternion=IDENTITY, **VIEW)

    # 0.4 rad/s about the optical Y axis for 3 s
    client.set_pose(start, IDENTITY)
    client.wait_for("pose", 10, lambda m: np.allclose(pose_tuple(m)[0], start), what="start pose")
    time.sleep(0.5)
    first = len(client.history("pose"))
    client.cmd_vel(angular=(0.0, 0.4, 0.0))
    time.sleep(3.0)
    client.cmd_vel()
    time.sleep(0.5)
    samples = client.history("pose")[first:]
    quats = [pose_tuple(m)[1] for m in samples]
    t, angle = _while_changing([_stamp(m) for m in samples],
                               [2.0 * math.atan2(q[1], q[3]) for q in quats])
    assert t[-1] - t[0] > 2.0
    assert np.polyfit(t, angle, 1)[0] == pytest.approx(0.4, rel=0.03)
    final = quats[-1]
    assert abs(final[0]) < 1e-6 and abs(final[2]) < 1e-6        # stayed a pure Y rotation
    np.testing.assert_allclose(pose_tuple(samples[-1])[0], start, atol=1e-6)


def test_cmd_vel_is_expressed_in_the_optical_frame(sim):
    _, client = sim
    # camera looks along world +X: optical Z (forward) -> world X
    look_x = quat_from_axis_angle((0, 1, 0), math.pi / 2)
    client.set_pose((0.0, 0.0, 0.0), look_x)
    client.wait_for("pose", 10, lambda m: np.allclose(pose_tuple(m)[1], look_x, atol=1e-6),
                    what="rotated pose")
    first = len(client.history("pose"))
    client.cmd_vel(linear=(0.0, 0.0, 1.0))
    time.sleep(2.0)
    client.cmd_vel()
    time.sleep(0.5)
    samples = client.history("pose")[first:]
    end = pose_tuple(samples[-1])[0]
    assert end[0] > 1.0, f"forward motion should go along world +X, got {end}"
    assert abs(end[1]) < 1e-6 and abs(end[2]) < 1e-6


def test_set_pose_stops_the_motion(sim):
    _, client = sim
    client.cmd_vel(linear=(0.0, 0.0, 0.5))
    time.sleep(1.0)
    target = (1.0, 2.0, -3.0)
    client.set_pose(target, IDENTITY)
    client.wait_for("pose", 10, lambda m: np.allclose(pose_tuple(m)[0], target, atol=1e-6),
                    what="set_pose to take effect")
    time.sleep(1.0)
    np.testing.assert_allclose(pose_tuple(client.wait_for("pose", 5))[0], target, atol=1e-6)
    client.set_pose((0.0, 0.0, 0.0), IDENTITY)
