"""Image sanity: architecture, OS, ROS distro, packages, Python modules, tools."""
import importlib
import os
import platform
import re
import shutil
import subprocess

import pytest

pytestmark = pytest.mark.unit

ARCH_MAP = {"amd64": "x86_64", "arm64": "aarch64"}


def run(argv, **kw):
    kw.setdefault("timeout", 120)
    return subprocess.run(argv, capture_output=True, text=True, **kw)


def test_arch_matches_uname():
    dpkg_arch = run(["dpkg", "--print-architecture"]).stdout.strip()
    assert dpkg_arch in ARCH_MAP, dpkg_arch
    assert platform.machine() == ARCH_MAP[dpkg_arch], (
        f"image packages are {dpkg_arch} but the kernel/emulator reports {platform.machine()}")
    expected = os.environ.get("WSU_EXPECT_ARCH")
    if expected:
        assert dpkg_arch == expected, f"asked for {expected}, got an {dpkg_arch} image"


def test_ubuntu_noble():
    info = dict(line.rstrip().split("=", 1) for line in open("/etc/os-release") if "=" in line)
    assert info["VERSION_ID"].strip('"') == "24.04"


def test_ros_distro_is_jazzy():
    assert os.environ.get("ROS_DISTRO") == "jazzy"
    assert "/opt/ros/jazzy" in os.environ.get("AMENT_PREFIX_PATH", "")
    assert os.environ.get("ROS_VERSION") == "2"


PACKAGES = [
    "ros-jazzy-desktop", "ros-jazzy-turtlebot3", "ros-jazzy-turtlebot3-msgs",
    "ros-jazzy-turtlebot3-simulations", "ros-jazzy-turtlebot3-gazebo",
    "ros-jazzy-ros-gz", "ros-jazzy-ros-gz-sim", "ros-jazzy-ros-gz-bridge",
    "ros-jazzy-ros-gz-image", "ros-jazzy-gz-sim-vendor",
    "ros-jazzy-navigation2", "ros-jazzy-nav2-bringup",
    "ros-jazzy-cartographer", "ros-jazzy-cartographer-ros", "ros-jazzy-slam-toolbox",
    "ros-jazzy-cv-bridge", "ros-jazzy-image-transport", "ros-jazzy-tf-transformations",
    "ros-jazzy-turtlesim", "ros-jazzy-gazebo-msgs",
    "ros-jazzy-launch-testing", "ros-jazzy-launch-testing-ros", "python3-werkzeug", "python3-pip",
    "python3-colcon-common-extensions", "python3-opencv", "python3-numpy", "python3-scipy",
    "python3-sklearn", "python3-matplotlib", "python3-pytest", "python3-pytest-timeout",
    "python3-transforms3d", "python3-venv", "xvfb", "mesa-utils", "code", "openssh-server",
    "x11vnc",
]


@pytest.mark.parametrize("pkg", PACKAGES)
def test_package_installed(pkg):
    out = run(["dpkg-query", "-W", "-f=${Status}", pkg])
    assert out.returncode == 0 and "install ok installed" in out.stdout, out.stderr


@pytest.mark.parametrize("pkg", [
    "turtlebot3_gazebo", "turtlebot3_description", "turtlebot3_bringup", "turtlebot3_teleop",
    "turtlebot3_navigation2", "turtlebot3_cartographer", "turtlebot3_msgs", "nav2_bringup",
    "ros_gz_sim", "ros_gz_bridge", "cartographer_ros", "slam_toolbox", "turtlesim",
    "cv_bridge", "tf_transformations", "image_transport", "gazebo_msgs",
])
def test_ros_package_discoverable(pkg):
    from ament_index_python.packages import get_package_prefix
    assert os.path.isdir(get_package_prefix(pkg))


@pytest.mark.parametrize("module", [
    "rclpy", "cv2", "cv_bridge", "numpy", "scipy", "sklearn", "matplotlib", "yaml",
    "transforms3d", "transform3d", "tf_transformations", "tkinter", "pytest_timeout",
    "launch", "launch_ros", "launch_testing", "launch_testing_ros", "launch_testing.actions",
])
def test_python_import(module):
    importlib.import_module(module)


def test_numpy_is_the_ros_compatible_1x():
    import numpy
    assert numpy.__version__.startswith("1."), "cv_bridge is built against numpy 1.x"


def test_transform3d_is_the_pypi_transform3d():
    """`from transform3d import Transform` (PyPI 'transform3d'), not apt's transforms3d."""
    import numpy as np
    from transform3d import Transform
    t = Transform(p=(1, 2, 3)) @ Transform(p=(0, 0, 1))
    assert np.allclose(t.p, (1, 2, 4))


def test_sklearn_hdbscan_clusters():
    """Course code uses sklearn.cluster.HDBSCAN (noble's scikit-learn 1.4); no PyPI hdbscan."""
    import numpy as np
    from sklearn.cluster import HDBSCAN
    rng = np.random.default_rng(0)
    pts = np.vstack([rng.normal(0, .1, (60, 2)), rng.normal(5, .1, (60, 2))])
    labels = HDBSCAN(min_cluster_size=10).fit_predict(pts)
    assert len(set(labels) - {-1}) == 2


def test_cv_bridge_roundtrip():
    import numpy as np
    from cv_bridge import CvBridge
    img = (np.arange(48, dtype=np.uint8).reshape(4, 4, 3))
    bridge = CvBridge()
    back = bridge.imgmsg_to_cv2(bridge.cv2_to_imgmsg(img, "rgb8"), "rgb8")
    assert (back == img).all()


def test_tf_transformations_quaternion():
    from tf_transformations import quaternion_from_euler
    x, y, z, w = quaternion_from_euler(0, 0, 3.141592653589793 / 2)
    assert abs(z - 0.7071) < 1e-3 and abs(w - 0.7071) < 1e-3


def test_matplotlib_tkagg_backend_works(procs):
    """class_demos plots with TkAgg: needs python3-tk and a display (Xvfb from run_all.sh)."""
    if not os.environ.get("DISPLAY"):
        pytest.skip("no DISPLAY: run through tests/run_all.sh (starts Xvfb)")
    import matplotlib
    matplotlib.use("TkAgg")
    import matplotlib.pyplot as plt
    fig = plt.figure()
    plt.plot([0, 1], [0, 1])
    fig.canvas.draw()
    assert matplotlib.get_backend() == "TkAgg"
    plt.close(fig)


def test_matplotlib_agg_renders(tmp_path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.plot([0, 1], [0, 1])
    plt.savefig(tmp_path / "p.png")
    assert (tmp_path / "p.png").stat().st_size > 0


def test_vscode_present():
    assert shutil.which("code")
    out = run(["code", "--version"])
    assert out.returncode == 0, out.stderr
    assert re.match(r"\d+\.\d+\.\d+", out.stdout.strip()), out.stdout


def test_firefox_present():
    assert shutil.which("firefox")
    out = run(["firefox", "--version"])
    assert out.returncode == 0, out.stderr
    assert re.search(r"Mozilla Firefox \d+", out.stdout), out.stdout


def test_gz_cli_present():
    out = run(["gz", "sim", "--versions"])
    assert out.returncode == 0, out.stderr
    assert out.stdout.strip().startswith("8."), f"expected Gazebo Harmonic (gz-sim 8): {out.stdout!r}"


def test_apt_sources_are_live_not_snapshots():
    ubuntu = open("/etc/apt/sources.list").read()
    assert "snapshot.ubuntu.com" not in ubuntu
    ros = open("/etc/apt/sources.list.d/ros2.sources").read()
    assert "packages.ros.org/ros2/ubuntu" in ros and "snapshots.ros.org" not in ros
    assert os.path.exists("/usr/share/keyrings/ros-archive-keyring.gpg")
    assert not os.path.exists("/etc/apt/sources.list.d/ros2-snapshot.sources")


@pytest.mark.parametrize("model,version", [("ground plane", "5"), ("sun", "3"),
                                           ("construction cone", "3"), ("fire hydrant", "3")])
def test_fuel_cache_is_prewarmed(model, version):
    base = os.path.expanduser("~/.gz/fuel/fuel.gazebosim.org/openrobotics/models")
    path = os.path.join(base, model, version)
    assert os.path.isfile(os.path.join(path, "model.config")), os.listdir(base) if os.path.isdir(base) else base


@pytest.mark.parametrize("flags", [["-lc"], ["-ic"]])
def test_user_shells_get_ros_environment(flags):
    """Login shells (ssh) and interactive shells (desktop terminal) both get the ROS env."""
    clean = {"PATH": "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin",
             "HOME": os.path.expanduser("~"), "USER": "me485", "TERM": "dumb"}
    out = run(["bash", *flags, 'echo "$ROS_DISTRO|$TURTLEBOT3_MODEL|$ROS_DOMAIN_ID|$(command -v ros2)"'],
              env=clean)
    distro, model, domain, ros2 = out.stdout.strip().splitlines()[-1].split("|")
    assert (distro, model, domain) == ("jazzy", "waffle", "30"), out.stdout + out.stderr
    assert ros2 == "/opt/ros/jazzy/bin/ros2"
