"""floating_rgbd_camera on a headless gz sim: colour, depth, point cloud, camera_info, set_pose."""
import math

import numpy as np
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

from camera_helpers import (
    image_to_array, pose_tuple, project, quat_from_axis_angle, view_blobs, wait_for_view)

pytestmark = [pytest.mark.sim, pytest.mark.own_domain, pytest.mark.timeout(420)]

NS = "/floating_rgbd_camera"
K = dict(width=640, height=480, fx=615.0, fy=615.0, cx=320.0, cy=240.0)
RADIUS = 0.05

# launch default sphere positions (launch/rgbd_camera_world.launch.py); they lie along world +X
DEFAULT_SPHERES = [
    (1.5, -0.3, 0.0), (1.8, 0.3, 0.2), (2.0, 0.0, -0.2), (3.0, -0.5, 0.0), (3.5, 0.5, 0.3),
    (4.0, 0.0, -0.3), (3.2, -0.2, 0.4), (5.0, -0.8, 0.0), (6.0, 0.8, 0.5), (7.0, 0.0, -0.5),
    (5.5, 0.4, 0.2), (6.5, -0.6, -0.2)]
# optical frame rotated so that its Z axis (viewing direction) is world +X
LOOK_ALONG_X = quat_from_axis_angle((0, 1, 0), math.pi / 2)
ORIGIN = (0.0, 0.0, 0.0)
# colours are lit by the sun here, so only position and hue are checked
VIEW = dict(spheres=DEFAULT_SPHERES, position=ORIGIN, quaternion=LOOK_ALONG_X, k=K,
            radius=RADIUS, hue_tol=12.0)


@pytest.fixture(scope="module")
def sim(module_sims):
    sim = module_sims.launch("floating_rgbd_camera", "rgbd_camera_world.launch.py", "rgbd_default")
    client = module_sims.client(sim, NS)
    client.subscribe("color", Image, f"{NS}/color/image_raw")
    client.subscribe("color_info", CameraInfo, f"{NS}/color/camera_info")
    client.subscribe("depth", Image, f"{NS}/depth/image_raw")
    client.subscribe("depth_info", CameraInfo, f"{NS}/depth/camera_info")
    client.subscribe("points", PointCloud2, f"{NS}/depth/points")
    client.subscribe("pose", PoseStamped, f"{NS}/pose", depth=10)
    try:
        for key in ("color", "depth", "points"):
            client.wait_for(key, 180, what=f"first {key} message")
    except BaseException:
        sim.assert_alive()
        raise
    # the default spheres are along +X while the camera starts looking along +Z: turn it
    client.set_pose(ORIGIN, LOOK_ALONG_X)
    return sim, client


def _looking_along_x(client):
    """Wait for a colour image rendered after the pose change; returns it."""
    return wait_for_view(client, "color", timeout=120, **VIEW)


def _cloud_xyz(cloud):
    raw = np.frombuffer(cloud.data, dtype=np.uint8).reshape(-1, cloud.point_step)
    return np.ascontiguousarray(raw[:, :12]).view(np.float32).reshape(cloud.height, cloud.width, 3)


def _has_points(cloud):
    """True once a point cloud of the +X view (not of an earlier, empty frame) arrived."""
    return np.isfinite(_cloud_xyz(cloud)).all(axis=2).sum() > 300


def _has_depth(msg):
    return np.isfinite(np.frombuffer(msg.data, dtype=np.float32)).sum() > 300


def _isolated_spheres():
    """Indices of the default spheres that no other sphere overlaps in the +X view (by depth)."""
    uv, z = project(DEFAULT_SPHERES, ORIGIN, LOOK_ALONG_X, K)
    r_px = K["fx"] * RADIUS / z
    clear = [i for i in range(12) if all(
        j == i or math.hypot(*(uv[i] - uv[j])) > r_px[i] + r_px[j] + 3 for j in range(12))]
    clear.sort(key=lambda i: z[i])
    return [clear[0], clear[len(clear) // 2], clear[-1]]          # near, middle, far


def test_color_image_and_camera_info(sim):
    _, client = sim
    color = client.wait_for("color", 60)
    assert (color.width, color.height, color.encoding) == (640, 480, "rgb8")
    assert color.header.frame_id == "floating_rgbd_camera_optical_frame"
    with open(get_package_share_directory("floating_rgbd_camera")
              + "/config/rgbd_camera_intrinsics.yaml") as f:
        intr = yaml.safe_load(f)
    for key in ("color_info", "depth_info"):
        info = client.wait_for(key, 30)
        assert (info.width, info.height) == (640, 480)
        np.testing.assert_allclose(info.k, intr["camera_matrix"]["data"], atol=0.05)
        np.testing.assert_allclose(info.p, intr["projection_matrix"]["data"], atol=0.05)


def test_default_spheres_are_visible_when_looking_along_x(sim):
    _, client = sim
    rgb = image_to_array(_looking_along_x(client))
    view_blobs(rgb, **VIEW)       # several default spheres hide behind nearer ones from here


def test_depth_image_measures_the_distance_to_a_sphere(sim):
    _, client = sim
    _looking_along_x(client)
    depth_msg = client.wait_for("depth", 60, _has_depth, what="depth image of the +X view")
    assert depth_msg.encoding == "32FC1"
    assert (depth_msg.width, depth_msg.height) == (640, 480)
    assert depth_msg.header.frame_id == "floating_rgbd_camera_optical_frame"
    depth = np.frombuffer(depth_msg.data, dtype=np.float32).reshape(480, 640)

    uv, z_centre = project(DEFAULT_SPHERES, ORIGIN, LOOK_ALONG_X, K)
    for i in _isolated_spheres():
        u, v = int(round(uv[i, 0])), int(round(uv[i, 1]))
        # z-depth of the front of the sphere along the ray through its centre
        ray = np.array([(u - K["cx"]) / K["fx"], (v - K["cy"]) / K["fy"], 1.0])
        centre_dist = z_centre[i] * np.linalg.norm(ray)
        want = (centre_dist - RADIUS) / np.linalg.norm(ray)
        assert depth[v, u] == pytest.approx(want, abs=0.02), f"sphere {i}"
    assert not np.isfinite(depth[0, 0]), "background beyond the clip range must be inf/nan"
    assert np.isfinite(depth).sum() < 8000


def test_point_cloud_is_in_the_optical_frame(sim):
    _, client = sim
    _looking_along_x(client)
    cloud = client.wait_for("points", 60, _has_points, what="point cloud of the +X view")
    assert cloud.header.frame_id == "floating_rgbd_camera_optical_frame"
    assert (cloud.width, cloud.height) == (640, 480)
    assert not cloud.is_dense
    assert {"x", "y", "z"} <= {f.name for f in cloud.fields}
    assert all(f.datatype == 7 for f in cloud.fields if f.name in "xyz")     # FLOAT32
    xyz = _cloud_xyz(cloud)

    uv, z_centre = project(DEFAULT_SPHERES, ORIGIN, LOOK_ALONG_X, K)
    finite = np.isfinite(xyz).all(axis=2)
    assert 300 < finite.sum() < 8000
    assert np.isnan(xyz[~finite]).all(), "invalid points must be NaN"
    # optical axes: x right, y down, z forward; pixel (u, v) back-projects to its own ray
    for i in _isolated_spheres():
        u, v = int(round(uv[i, 0])), int(round(uv[i, 1]))
        x, y, z = xyz[v, u]
        assert z == pytest.approx(z_centre[i] - RADIUS, abs=0.03)
        assert x == pytest.approx((u - K["cx"]) / K["fx"] * z, abs=0.015)
        assert y == pytest.approx((v - K["cy"]) / K["fy"] * z, abs=0.015)


def test_set_pose_and_cmd_vel_still_drive_the_rgbd_camera(sim):
    _, client = sim
    client.set_pose((0.5, 0.0, 0.0), LOOK_ALONG_X)
    pose = client.wait_for("pose", 10, lambda m: abs(m.pose.position.x - 0.5) < 1e-6)
    np.testing.assert_allclose(pose_tuple(pose)[1], LOOK_ALONG_X, atol=1e-6)
    client.cmd_vel(linear=(0.0, 0.0, 0.5))                     # forward = world +X here
    client.wait_for("pose", 10, lambda m: m.pose.position.x > 1.0, what="forward motion")
    client.cmd_vel()
    client.set_pose(ORIGIN, LOOK_ALONG_X)
