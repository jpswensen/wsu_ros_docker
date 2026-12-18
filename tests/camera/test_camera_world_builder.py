"""World generation of the camera packages (pure Python: no simulator, no ROS graph)."""
import math
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest

from floating_camera import world_builder as fc
from floating_rgbd_camera import world_builder as rgbd

pytestmark = pytest.mark.unit

LAUNCH_DEFAULT_POSITIONS = (
    "[[-3.89273,0.24558,10],[-2.74558,-1.39273,10],[-2.25442,1.39273,10],"
    "[-1.10727,-0.24558,10],[-1.28171,-0.59767,12],[0.59767,-1.28171,12],"
    "[1.28171,0.59767,12],[-0.59767,1.28171,12],[2.63398,0.36603,16],"
    "[3.63397,-1.36603,16],[5.36602,-0.36603,16],[4.36603,1.36603,16]]")


def _intrinsics_file(tmp_path, width=1920, height=1080, fx=2100.0, extra=""):
    path = tmp_path / "intrinsics.yaml"
    path.write_text(f"image_width: {width}\nimage_height: {height}\n"
                    f"camera_matrix:\n  data: [{fx}, 0.0, {width / 2}, 0.0, {fx}, "
                    f"{height / 2}, 0.0, 0.0, 1.0]\n{extra}")
    return str(path)


def _world(tmp_path, **kw):
    kw.setdefault("sphere_positions", LAUNCH_DEFAULT_POSITIONS)
    kw.setdefault("intrinsics_file", _intrinsics_file(tmp_path))
    return ET.fromstring(fc.build_world(**kw))


def _models(world):
    return {m.get("name"): m for m in world.iter("model")}


def test_default_world_has_the_camera_and_twelve_coloured_spheres(tmp_path):
    root = _world(tmp_path)
    models = _models(root)
    spheres = sorted(n for n in models if n.startswith("sphere_"))
    assert spheres == [f"sphere_{i:02d}" for i in range(12)]
    assert "floating_camera" in models
    # hue i/12 at full saturation: red, ..., green, cyan, blue, ...
    colour = lambda n: models[n].find(".//material/diffuse").text      # noqa: E731
    assert colour("sphere_00") == "1.0000 0.0000 0.0000 1"
    assert colour("sphere_04") == "0.0000 1.0000 0.0000 1"
    assert colour("sphere_06") == "0.0000 1.0000 1.0000 1"
    assert colour("sphere_08") == "0.0000 0.0000 1.0000 1"
    assert models["sphere_01"].find(".//material/ambient").text == colour("sphere_01")
    # sphere_01 is (1, 0.5, 0): the middle channel is darkened like the sRGB-encoded output
    assert float(colour("sphere_01").split()[1]) == pytest.approx(0.249, abs=0.005)
    # positions (quantised to 1 mm) and radius of the launch arguments
    assert models["sphere_07"].find("pose").text.split()[:3] == ["-0.598", "1.282", "12.0"]
    assert models["sphere_00"].find(".//sphere/radius").text == "0.05"
    assert models["sphere_00"].find("static").text == "true"


def test_scene_background_is_the_gazebo_classic_grey(tmp_path):
    scene = _world(tmp_path).find(".//scene")
    # Harmonic sRGB-encodes the background: this linear value is 0.7 (179/255) on screen
    linear = float(scene.find("background").text.split()[0])
    srgb = 1.055 * linear ** (1 / 2.4) - 0.055
    assert srgb == pytest.approx(0.7, abs=1e-3)


def test_camera_follows_the_intrinsics_and_initial_pose(tmp_path):
    root = _world(tmp_path, camera_initial_pose="[1.0, 2.0, 3.0, 1.5707963268, 0, 0, 1]",
                  camera_update_rate=15.0)
    camera = _models(root)["floating_camera"]
    pose = camera.find("pose")
    assert pose.get("rotation_format") == "quat_xyzw"
    x, y, z, qx, qy, qz, qw = (float(v) for v in pose.text.split())
    assert (x, y, z) == (1.0, 2.0, 3.0)
    assert (qx, qy, qz, qw) == pytest.approx((0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)))
    sensor = camera.find(".//sensor")
    assert sensor.get("type") == "camera"
    assert float(sensor.find("update_rate").text) == 15.0
    assert sensor.find("topic").text == "/floating_camera/floating_camera/image_raw"
    cam = sensor.find("camera")
    assert (cam.find("image/width").text, cam.find("image/height").text) == ("1920", "1080")
    assert cam.find("image/format").text == "R8G8B8"
    assert float(cam.find("horizontal_fov").text) == pytest.approx(2 * math.atan(960 / 2100))
    # the sensor looks along its +X axis: the fixed rotation maps it onto the optical Z axis
    roll, pitch, yaw = (float(v) for v in sensor.find("pose").text.split()[3:])
    assert (roll, pitch, yaw) == pytest.approx((math.pi / 2, -math.pi / 2, 0.0))


@pytest.mark.parametrize("bad", ["[1, 2, 3]", "oops", ""])
def test_malformed_initial_pose_falls_back_to_the_humble_default(tmp_path, bad):
    camera = _models(_world(tmp_path, camera_initial_pose=bad))["floating_camera"]
    assert camera.find("pose").text.split()[:3] == ["0.0", "0.0", "2.0"]


def test_random_layout_is_the_gazebo_classic_layout(tmp_path):
    """Golden values produced by the Humble spawn_camera.py (seed 42, quantised)."""
    intr = fc.Intrinsics(1920, 1080, 2100.0)
    got = fc.random_grid_positions(16, 4.0, [0, 0, 0, 0, 0, 0, 1], intr)
    assert got == [
        (1.1, 0.6, 5.3), (0.4, 0.6, 4.1), (-0.4, 0.6, 4.6), (-1.1, 0.6, 4.4),
        (1.1, 0.2, 5.5), (0.4, 0.2, 5.4), (-0.4, 0.2, 5.8), (-1.1, 0.2, 4.2),
        (1.1, -0.2, 4.8), (0.4, -0.2, 4.1), (-0.4, -0.2, 4.4), (-1.1, -0.2, 5.0),
        (1.1, -0.6, 4.1), (0.4, -0.6, 4.4), (-0.4, -0.6, 5.3), (-1.1, -0.6, 5.1)]
    rotated = fc.random_grid_positions(5, 4.0, [0, 0, 2, 1.5707963, 0, 1, 0], intr)
    assert rotated == [(5.3, 0.6, 0.9), (4.1, 0.6, 2.0), (4.6, 0.6, 3.1),
                       (4.4, -0.6, 0.9), (5.5, -0.6, 2.0)]
    root = _world(tmp_path, random_spheres=True, num_spheres=16, sphere_distance=4.0,
                  camera_initial_pose="[0, 0, 0, 0, 0, 0, 1]")
    assert len([n for n in _models(root) if n.startswith("sphere_")]) == 16


def test_albedo_compensates_the_srgb_output_encoding():
    assert fc.classic_albedo(0.0) == 0.0
    assert fc.classic_albedo(1.0) == pytest.approx(1.0)
    assert fc.classic_albedo(0.5) == pytest.approx(0.249, abs=0.005)
    values = [fc.classic_albedo(i / 10) for i in range(11)]
    assert values == sorted(values)
    assert rgbd.classic_albedo(0.5) == fc.classic_albedo(0.5)


def test_no_positions_and_no_random_layout_means_no_spheres(tmp_path):
    root = _world(tmp_path, sphere_positions="")
    assert [n for n in _models(root) if n.startswith("sphere_")] == []


def test_unreadable_intrinsics_fall_back_to_vga_and_sixty_degrees():
    intr = fc.load_intrinsics("/nonexistent/intrinsics.yaml")
    assert (intr.width, intr.height) == (640, 480)
    assert intr.h_fov == pytest.approx(1.047)


@pytest.mark.parametrize("value,display,want", [
    ("true", "", True), ("False", "", False), ("auto", "", True), ("auto", ":0", False),
    ("auto", None, True), ("false", ":0", False), ("1", ":0", True)])
def test_headless_argument(value, display, want):
    env = {} if display is None else {"DISPLAY": display}
    assert fc.resolve_headless(value, env) is want


def test_rgbd_world_has_ground_sun_and_depth_range(tmp_path):
    path = _intrinsics_file(tmp_path, 640, 480, 615.0,
                            "depth:\n  min_range: 0.3\n  max_range: 8.0\n")
    base = dict(sphere_positions="[[1,0,0]]", intrinsics_file=path)
    root = ET.fromstring(rgbd.build_world(**base))
    assert {"ground_plane", "floating_rgbd_camera", "sphere_00"} <= set(_models(root))
    assert root.find(".//light").get("type") == "directional"
    cam = root.find(".//sensor[@type='rgbd_camera']/camera")
    # arguments left at their defaults take the range of the intrinsics file ...
    assert (cam.find("clip/near").text, cam.find("clip/far").text) == ("0.3", "8.0")
    assert (cam.find("depth_camera/clip/near").text, cam.find("depth_camera/clip/far").text) \
        == ("0.3", "8.0")
    assert float(cam.find("horizontal_fov").text) == pytest.approx(2 * math.atan(320 / 615))
    # ... and explicit arguments win
    root = ET.fromstring(rgbd.build_world(depth_min_range=0.5, depth_max_range=4.0, **base))
    cam = root.find(".//sensor[@type='rgbd_camera']/camera")
    assert (cam.find("clip/near").text, cam.find("clip/far").text) == ("0.5", "4.0")


@pytest.mark.skipif(shutil.which("gz") is None, reason="gz CLI not installed")
@pytest.mark.parametrize("module", [fc, rgbd], ids=["floating_camera", "floating_rgbd_camera"])
def test_generated_world_is_valid_sdf(tmp_path, module):
    path = tmp_path / "world.sdf"
    path.write_text(module.build_world(
        sphere_positions="[[0,0,5]]", intrinsics_file=_intrinsics_file(tmp_path)))
    result = subprocess.run(["gz", "sdf", "-k", str(path)], capture_output=True, text=True,
                            timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "Valid" in result.stdout + result.stderr
