"""colcon-test style linters (ament_flake8, ament_pep257, ament_copyright) of both packages."""
import os
import subprocess
import sys

import pytest

from camera_helpers import PACKAGES, SRC

pytestmark = [pytest.mark.ros, pytest.mark.timeout(240)]


@pytest.mark.parametrize("package", PACKAGES)
def test_package_linters_pass(package):
    """Runs the package's own test/ directory (what `colcon test` runs)."""
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    result = subprocess.run(
        [sys.executable, "-m", "pytest", "test", "-q", "-p", "no:cacheprovider",
         "-o", "addopts=", "-o", "cache_dir=/tmp/pytest_cache_lint", "-o", "timeout=0"],
        cwd=SRC / package, env=env, capture_output=True, text=True, timeout=200)
    assert result.returncode == 0, result.stdout[-4000:] + result.stderr[-2000:]
    assert "3 passed" in result.stdout or "2 passed, 1 skipped" in result.stdout, result.stdout


@pytest.mark.parametrize("package", PACKAGES)
def test_package_has_no_gazebo_classic_references(package):
    banned = ("gazebo_ros", "gazebo_msgs", "libgazebo", "spawn_entity", "GAZEBO_MODEL_PATH",
              "gz camera", "set_entity_state", "SetEntityState", "libgazebo_ros")
    hits = []
    for path in (SRC / package).rglob("*"):
        if not path.is_file() or path.suffix in (".pyc", ".png") or "__pycache__" in path.parts:
            continue
        if "test" in path.parts and path.name.startswith("test_"):
            continue
        text = path.read_text(errors="ignore")
        hits += [f"{path.relative_to(SRC)}: {word}" for word in banned if word in text]
    assert not hits, hits
