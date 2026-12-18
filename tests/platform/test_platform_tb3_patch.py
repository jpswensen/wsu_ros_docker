"""The image patches the installed TurtleBot3 simulation for software rendering
(docker/patch-tb3-sim.sh): Waffle camera 640x480 @ 15 Hz, 4 ms physics step in every stock world,
5 Hz lidar, the camera on demand (no image_bridge, lazy parameter_bridge entries) and a collision monitor
timeout that tolerates the 5 Hz scan.
The behaviour of the on-demand camera in a running simulation is tested in
test_platform_tb3_camera_on_demand.py."""
import ast
import glob
import os
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

pytestmark = pytest.mark.unit

SHARE = get_package_share_directory("turtlebot3_gazebo")
WORLDS = sorted(glob.glob(os.path.join(SHARE, "worlds", "*.world")))
LAUNCH_FILES = sorted(glob.glob(os.path.join(SHARE, "launch", "*.launch.py")))
NAV2_PARAMS = os.path.join(get_package_share_directory("turtlebot3_navigation2"), "param")
NAV2_PARAM_FILES = sorted(glob.glob(os.path.join(NAV2_PARAMS, "*.yaml")))
COURSE_WAFFLE_PARAMS = Path(__file__).resolve().parents[2] / "shared" / "ME485" / "other" / "nav2_params.orig"


def sensors_of(model, sensor_type):
    root = ET.parse(os.path.join(SHARE, "models", f"turtlebot3_{model}", "model.sdf")).getroot()
    return [s for s in root.iter("sensor") if s.get("type") == sensor_type]


def camera_sensor(model):
    sensors = sensors_of(model, "camera")
    assert len(sensors) == 1, f"{model}: expected exactly one camera sensor"
    return sensors[0]


def bridge_entries(model):
    with open(os.path.join(SHARE, "params", f"turtlebot3_{model}_bridge.yaml")) as fh:
        return {entry["ros_topic_name"]: entry for entry in yaml.safe_load(fh)}


def test_waffle_camera_is_640x480_at_15hz():
    sensor = camera_sensor("waffle")
    assert float(sensor.findtext("update_rate")) == 15
    assert sensor.findtext("topic") == "camera/image_raw"          # topic / frame unchanged
    assert sensor.findtext("gz_frame_id") == "camera_rgb_frame"
    image = sensor.find("camera/image")
    assert (int(image.findtext("width")), int(image.findtext("height"))) == (640, 480)
    assert image.findtext("format") == "R8G8B8"
    assert float(sensor.findtext("camera/horizontal_fov")) == pytest.approx(1.02974)   # FOV unchanged


def test_waffle_pi_camera_unchanged():
    image = camera_sensor("waffle_pi").find("camera/image")
    assert (int(image.findtext("width")), int(image.findtext("height"))) == (640, 480)


@pytest.mark.parametrize("model", ["burger", "burger_cam", "waffle", "waffle_pi"])
def test_lidar_runs_at_5hz(model):
    """waffle/waffle_pi were 10 Hz (a rendered gpu_lidar scan costs about as much as a camera frame); the
    burgers already had 5 Hz. Everything else about the scan is unchanged."""
    (lidar,) = sensors_of(model, "gpu_lidar")
    assert lidar.get("name") == "hls_lfcd_lds"
    assert float(lidar.findtext("update_rate")) == 5
    assert lidar.findtext("topic") == "scan"
    assert lidar.findtext("gz_frame_id") == "base_scan"
    # (the stock waffle_pi spells the scan description <ray>, the other models <lidar>)
    scan = lidar.find("lidar") if lidar.find("lidar") is not None else lidar.find("ray")
    assert int(scan.findtext("scan/horizontal/samples")) == 360
    assert float(scan.findtext("range/min")) == pytest.approx(0.12)
    assert float(scan.findtext("range/max")) == pytest.approx(3.5)


def test_stock_worlds_found():
    names = {os.path.basename(w) for w in WORLDS}
    assert {"empty_world.world", "turtlebot3_world.world", "turtlebot3_house.world"} <= names


@pytest.mark.parametrize("world", WORLDS, ids=os.path.basename)
def test_world_physics_step_is_4ms_at_250hz(world):
    physics = ET.parse(world).getroot().find("world/physics")
    assert float(physics.findtext("max_step_size")) == pytest.approx(0.004)
    assert float(physics.findtext("real_time_update_rate")) == pytest.approx(250.0)
    assert float(physics.findtext("real_time_factor")) == pytest.approx(1.0)   # target RTF still 1.0


@pytest.mark.parametrize("launch_file", LAUNCH_FILES, ids=os.path.basename)
def test_no_launch_file_starts_image_bridge(launch_file):
    """ros_gz_image's image_bridge subscribes to the gz camera topic unconditionally, which keeps the camera
    rendering although nobody uses the images. (Looked up in the AST: the patch leaves a comment that names it.)"""
    with open(launch_file) as fh:
        strings = {n.value for n in ast.walk(ast.parse(fh.read())) if isinstance(n, ast.Constant) and isinstance(n.value, str)}
    assert not strings & {"image_bridge", "ros_gz_image"}, launch_file


def test_spawn_launch_still_starts_the_parameter_bridge_and_the_spawner():
    with open(os.path.join(SHARE, "launch", "spawn_turtlebot3.launch.py")) as fh:
        strings = {n.value for n in ast.walk(ast.parse(fh.read())) if isinstance(n, ast.Constant) and isinstance(n.value, str)}
    assert {"parameter_bridge", "create"} <= strings


@pytest.mark.parametrize("model", ["waffle", "waffle_pi", "burger_cam"])
def test_camera_topics_are_bridged_lazily(model):
    entries = bridge_entries(model)
    image = entries["camera/image_raw"]
    assert (image["gz_topic_name"], image["ros_type_name"], image["gz_type_name"], image["direction"]) == \
        ("camera/image_raw", "sensor_msgs/msg/Image", "gz.msgs.Image", "GZ_TO_ROS")
    info = entries["camera/camera_info"]
    assert (info["gz_topic_name"], info["ros_type_name"], info["gz_type_name"], info["direction"]) == \
        ("camera/camera_info", "sensor_msgs/msg/CameraInfo", "gz.msgs.CameraInfo", "GZ_TO_ROS")
    assert image.get("lazy") is True and info.get("lazy") is True


@pytest.mark.parametrize("model", ["waffle", "waffle_pi", "burger_cam", "burger"])
def test_everything_but_the_camera_stays_always_on(model):
    entries = bridge_entries(model)
    for name in ("clock", "odom", "tf", "scan", "imu", "joint_states", "cmd_vel"):
        assert not entries[name].get("lazy", False), f"{model}: {name} must not be lazy"


def test_burger_has_no_camera_bridge():
    assert not {"camera/image_raw", "camera/camera_info"} & set(bridge_entries("burger"))


def nav2_params(model):
    with open(os.path.join(NAV2_PARAMS, f"{model}.yaml")) as fh:
        return yaml.safe_load(fh)


def test_all_four_turtlebot3_nav2_parameter_files_are_there():
    assert {os.path.basename(p) for p in NAV2_PARAM_FILES} == {"burger.yaml", "burger_cam.yaml", "waffle.yaml", "waffle_pi.yaml"}


@pytest.mark.parametrize("param_file", NAV2_PARAM_FILES, ids=os.path.basename)
def test_collision_monitor_tolerates_the_5hz_scan(param_file):
    """Nav2's collision monitor stops the robot when the newest scan is older than source_timeout. The stock 0.2 s
    is one 5 Hz scan period: with the patched 5 Hz Waffle lidar it stopped the Waffle for ~22 % of the commands
    (measured, tests/me485/test_nav2_collision_monitor.py); the burger has the same arithmetic. 0.5 s = 2.5 scan
    periods, in every TurtleBot3 parameter file."""
    with open(param_file) as fh:
        source = yaml.safe_load(fh)["collision_monitor"]["ros__parameters"]["scan"]
    assert source["topic"] == "/scan"
    assert source["source_timeout"] == pytest.approx(0.5)
    assert source["source_timeout"] >= 2 * (1 / 5)


def test_course_copy_of_the_waffle_nav2_params_is_the_installed_file():
    """shared/ME485/other/nav2_params.orig is what students copy and edit: it must carry the same values."""
    with open(COURSE_WAFFLE_PARAMS) as fh:
        assert yaml.safe_load(fh) == nav2_params("waffle")


def test_patch_script_is_installed_and_a_no_op_on_the_patched_image():
    """`sudo wsu-patch-tb3-sim` re-applies the patch after an `apt upgrade`; on the patched image it must change
    nothing and succeed."""
    script = "/usr/local/bin/wsu-patch-tb3-sim"
    assert os.access(script, os.X_OK), script
    out = subprocess.run([script], capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stdout + out.stderr
    changed = [line for line in out.stdout.splitlines() if line.startswith("patched ")]
    assert not changed, changed
