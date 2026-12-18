"""floating_camera launch arguments on small headless simulators (640x480, 960x540), one per test."""
import numpy as np
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, Image

from camera_helpers import (
    detect_color_blobs, image_to_array, pose_tuple, quat_from_axis_angle, wait_for_view)

pytestmark = [pytest.mark.sim, pytest.mark.timeout(300)]

IMAGE_TOPIC = "/floating_camera/floating_camera/image_raw"
SPHERE_RADIUS = 0.05
IDENTITY = (0.0, 0.0, 0.0, 1.0)
# the launch default spheres (see test_floating_camera_sim.py)
DEFAULT_SPHERES = [
    (-3.89273, 0.24558, 10), (-2.74558, -1.39273, 10), (-2.25442, 1.39273, 10),
    (-1.10727, -0.24558, 10), (-1.28171, -0.59767, 12), (0.59767, -1.28171, 12),
    (1.28171, 0.59767, 12), (-0.59767, 1.28171, 12), (2.63398, 0.36603, 16),
    (3.63397, -1.36603, 16), (5.36602, -0.36603, 16), (4.36603, 1.36603, 16)]


def test_custom_launch_arguments(sims, small_intrinsics):
    intrinsics_path, k = small_intrinsics
    spheres = [(0.0, 0.0, 5.0), (1.0, 0.0, 5.0), (-1.0, 0.0, 5.0), (0.0, 1.0, 5.0)]
    # axis-angle initial pose [x, y, z, angle, ax, ay, az]
    start = (0.2, -0.1, 1.0)
    quaternion = quat_from_axis_angle((0, 1, 0), 0.1)
    sim = sims.launch(
        "floating_camera", "camera_world.launch.py", "floating_custom",
        sphere_positions="[[0,0,5],[1,0,5],[-1,0,5],[0,1,5]]",
        sphere_radius="0.1", intrinsics_file=intrinsics_path,
        camera_initial_pose="[0.2, -0.1, 1.0, 0.1, 0.0, 1.0, 0.0]")
    client = sims.client(sim)
    client.subscribe("image", Image, IMAGE_TOPIC)
    client.subscribe("pose", PoseStamped, "/floating_camera/pose", depth=10)
    try:
        client.wait_for("image", 120, what="first camera image")
    except BaseException:
        sim.assert_alive()
        raise
    msg = client.wait_for("image", 60)
    assert (msg.width, msg.height) == (640, 480)
    pose = client.wait_for("pose", 10)
    np.testing.assert_allclose(pose_tuple(pose)[0], start, atol=1e-6)
    np.testing.assert_allclose(pose_tuple(pose)[1], quaternion, atol=1e-6)
    wait_for_view(client, "image", spheres=spheres, position=start, quaternion=quaternion, k=k,
                  radius=0.1, rgb_tol=6.0)
    # exactly the four requested spheres
    assert len(detect_color_blobs(image_to_array(client.wait_for("image", 30)))) == 4


def test_random_sphere_layout_launch_arguments(sims, small_intrinsics):
    from floating_camera import world_builder

    intrinsics_path, k = small_intrinsics
    sim = sims.launch(
        "floating_camera", "camera_world.launch.py", "floating_random",
        random_spheres="True", num_spheres="9", sphere_distance="4.0",
        intrinsics_file=intrinsics_path, camera_initial_pose="[0, 0, 0, 0, 0, 0, 1]")
    client = sims.client(sim)
    client.subscribe("image", Image, IMAGE_TOPIC)
    try:
        client.wait_for("image", 120, what="first camera image")
    except BaseException:
        sim.assert_alive()
        raise
    intrinsics = world_builder.Intrinsics(640, 480, 600.0)
    spheres = world_builder.random_grid_positions(9, 4.0, [0, 0, 0, 0, 0, 0, 1], intrinsics)
    assert len(spheres) == 9
    wait_for_view(client, "image", spheres=spheres, position=(0, 0, 0), quaternion=IDENTITY, k=k,
                  radius=SPHERE_RADIUS, rgb_tol=6.0)


def test_half_resolution_option_keeps_the_field_of_view(sims):
    """`resolution:=half` -> 960x540 images whose camera_info is config/..._960x540.yaml."""
    with open(get_package_share_directory("floating_camera")
              + "/config/camera_intrinsics_960x540.yaml") as f:
        intr = yaml.safe_load(f)
    assert (intr["image_width"], intr["image_height"]) == (960, 540)
    assert intr["camera_matrix"]["data"][0] == 1050.0       # f/2: the 1080p field of view
    sim = sims.launch("floating_camera", "camera_world.launch.py", "floating_half",
                      resolution="half")
    client = sims.client(sim)
    client.subscribe("image", Image, IMAGE_TOPIC)
    client.subscribe("info", CameraInfo, "/floating_camera/floating_camera/camera_info")
    try:
        client.wait_for("image", 120, what="first camera image")
    except BaseException:
        sim.assert_alive()
        raise
    msg = client.wait_for("image", 60)
    assert (msg.width, msg.height, msg.encoding) == (960, 540, "rgb8")
    info = client.wait_for("info", 30)
    assert (info.width, info.height) == (960, 540)
    np.testing.assert_allclose(info.k, intr["camera_matrix"]["data"], atol=0.05)
    np.testing.assert_allclose(info.p, intr["projection_matrix"]["data"], atol=0.05)
    # same scene as at 1080p: the default spheres sit at half the 1080p pixel coordinates
    k = dict(width=960, height=540, fx=1050.0, fy=1050.0, cx=480.0, cy=270.0)
    wait_for_view(client, "image", spheres=DEFAULT_SPHERES, position=(0, 0, 0),
                  quaternion=IDENTITY, k=k, radius=SPHERE_RADIUS, rgb_tol=6.0)
