"""Fixtures for the ME485 course-workflow tests (support code is in me485_support.py).

Run inside the ROS 2 Jazzy image, with ROS sourced:

    pytest tests/me485 -m "not slow"        # quick subset
    pytest tests/me485                      # everything
"""

import os
import shutil
import zlib

import pytest

from me485_support import Probe, Stack


def pytest_configure(config):
    for marker, text in (
            ('unit', 'pure Python, no ROS graph needed'),
            ('ros', 'needs a ROS 2 graph (no simulator)'),
            ('sim', 'needs the Gazebo (gz sim) simulator'),
            ('slow', 'takes more than about a minute')):
        config.addinivalue_line('markers', f'{marker}: {text}')


@pytest.fixture(autouse=True)
def _require_ros(request):
    if request.node.get_closest_marker('unit'):
        return
    if shutil.which('ros2') is None or os.environ.get('ROS_DISTRO') is None:
        pytest.skip('ROS 2 is not sourced (source /opt/ros/jazzy/setup.bash)')


@pytest.fixture
def stack(tmp_path, ros_domain_id):
    """Per-test environment on the domain / Gazebo partition that tests/conftest.py assigned to this test;
    kills and checks its processes on teardown."""
    s = Stack(tmp_path, ros_domain_id, os.environ['GZ_PARTITION'])
    yield s
    s.shutdown()


@pytest.fixture(scope='module')
def module_stack(request, tmp_path_factory):
    """Like `stack`, shared by all tests of a module (for a simulation that is expensive to start). The domain is
    derived from the module name the same way tests/conftest.py derives one from a test id."""
    name = f'me485-module::{request.module.__name__}'
    domain = 1 + zlib.crc32(name.encode()) % 100
    s = Stack(tmp_path_factory.mktemp('module'), domain, f'wsu_{os.getpid()}_{domain}_{request.module.__name__}')
    yield s
    s.shutdown()


@pytest.fixture
def probe(stack):
    p = Probe(stack)
    yield p
    p.close()


@pytest.fixture(scope='module')
def module_probe(module_stack):
    p = Probe(module_stack)
    yield p
    p.close()
