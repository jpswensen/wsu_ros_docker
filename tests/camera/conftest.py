"""Fixtures for the floating camera tests (floating_camera, floating_rgbd_camera).

Assumes the camera workspace (shared/ros2_camera_ws) has been built and its
install/setup.bash sourced, as tests/run_all.sh does.  Helpers live in
camera_helpers.py.
"""
import os

import pytest

from camera_helpers import PACKAGES, SimManager, own_isolation


# --------------------------------------------------------------------------------------
# fixtures
# --------------------------------------------------------------------------------------
@pytest.fixture(scope="session", autouse=True)
def _camera_workspace_is_sourced():
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

    for name in PACKAGES:
        try:
            get_package_share_directory(name)
        except PackageNotFoundError:
            pytest.fail(f"{name} is not installed: build shared/ros2_camera_ws and source "
                        "its install/setup.bash (tests/run_all.sh does both)")


@pytest.fixture
def small_intrinsics(tmp_path):
    """A 640x480 intrinsics file (fx=fy=600) that renders much faster than the 1080p default."""
    path = tmp_path / "intrinsics_640x480.yaml"
    path.write_text(
        "image_width: 640\nimage_height: 480\ncamera_name: floating_camera\n"
        "camera_matrix:\n  rows: 3\n  cols: 3\n"
        "  data: [600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0]\n"
        "distortion_model: plumb_bob\n"
        "distortion_coefficients:\n  rows: 1\n  cols: 5\n  data: [0.0, 0.0, 0.0, 0.0, 0.0]\n")
    return path, dict(width=640, height=480, fx=600.0, fy=600.0, cx=320.0, cy=240.0)


@pytest.fixture
def sims(tmp_path, ros_domain_id):
    """Per-test simulation manager: `sims.launch(package, file, tag, **launch_args)`.

    Uses the ROS domain / Gazebo partition the isolation fixture of tests/conftest.py gave
    this test (the launched processes inherit them).
    """
    manager = SimManager(tmp_path, dict(os.environ), ros_domain_id)
    yield manager
    manager.close()


@pytest.fixture(scope="module")
def module_sims(request, tmp_path_factory):
    """Like `sims`, but shared by all tests of a module (one simulator start-up).

    The tests of such a module are marked `own_domain`: the domain/partition come from
    camera_helpers.own_isolation instead of the (function-scoped) isolation fixture.
    """
    env, domain = own_isolation(request.module.__name__)
    manager = SimManager(tmp_path_factory.mktemp("sim_logs"), env, domain)
    yield manager
    manager.close()
