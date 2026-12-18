"""Top-level pytest configuration shared by every test directory.

Deliberately small: markers, a per-test ROS/Gazebo isolation fixture and the
timeout scaling hook. Package-specific fixtures belong in the conftest.py of
tests/camera, tests/me485, tests/me583, ... See tests/README_TESTS.md.
"""
import os
import zlib

import pytest

MARKERS = {
    "unit": "pure Python, no ROS graph and no simulator",
    "ros": "needs the ROS 2 environment (nodes/topics/services) but no simulator",
    "sim": "needs Gazebo (gz sim) running headless with software rendering",
    "slow": "takes longer than 60 s (SLAM, Nav2, long simulations)",
    "own_domain": "test manages ROS_DOMAIN_ID/GZ_PARTITION itself (disables the isolation fixture)",
}


def pytest_configure(config):
    for name, text in MARKERS.items():
        config.addinivalue_line("markers", f"{name}: {text}")


def _domain_for(nodeid: str) -> int:
    # ROS 2 domain ids 1..100 are safe for every RMW; derive one from the test id so
    # two different tests (even from different workers) rarely share a domain.
    return 1 + zlib.crc32(nodeid.encode()) % 100


@pytest.fixture(autouse=True)
def _wsu_isolation(request, monkeypatch):
    """Give every test its own ROS domain and its own Gazebo transport partition.

    * ROS_DOMAIN_ID               unique per test (1..100)
    * ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST (never talk to other containers/hosts)
    * GZ_PARTITION                unique per test, so two `gz sim` instances never see
                                  each other's topics
    * GZ_IP=127.0.0.1             gz-transport discovery on loopback only
    Subprocesses (ros2 launch, gz sim, ...) inherit these through os.environ.
    Opt out with @pytest.mark.own_domain.
    """
    if request.node.get_closest_marker("own_domain"):
        yield
        return
    domain = _domain_for(request.node.nodeid)
    monkeypatch.setenv("ROS_DOMAIN_ID", str(domain))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("GZ_PARTITION", f"wsu_{os.getpid()}_{domain}")
    monkeypatch.setenv("GZ_IP", "127.0.0.1")
    yield


@pytest.fixture
def ros_domain_id() -> int:
    """The ROS_DOMAIN_ID assigned to the current test by the isolation fixture."""
    return int(os.environ["ROS_DOMAIN_ID"])


def pytest_collection_modifyitems(config, items):
    """Scale every timeout by $WSU_TIMEOUT_SCALE (e.g. 4 under QEMU emulation)."""
    try:
        scale = float(os.environ.get("WSU_TIMEOUT_SCALE", "1"))
    except ValueError:
        scale = 1.0
    if scale == 1.0 or not config.pluginmanager.hasplugin("timeout"):
        return
    try:
        default = float(config.getini("timeout") or 0)
    except (ValueError, KeyError):
        default = 0.0
    for item in items:
        marker = item.get_closest_marker("timeout")
        base = float(marker.args[0]) if marker and marker.args else default
        if base > 0:
            item.add_marker(pytest.mark.timeout(base * scale), append=False)
