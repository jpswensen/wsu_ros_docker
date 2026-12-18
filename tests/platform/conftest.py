"""Fixtures for the platform (image sanity / headless rendering) tests."""
import pytest

from wsu_helpers import ProcessGroup


@pytest.fixture
def procs(tmp_path):
    """Start subprocesses in their own process group; always killed on teardown."""
    group = ProcessGroup(tmp_path)
    yield group
    group.stop_all()


@pytest.fixture
def rclpy_context(ros_domain_id):
    """A private rclpy context on this test's ROS_DOMAIN_ID, shut down afterwards."""
    import rclpy

    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=ros_domain_id)
    yield ctx
    rclpy.shutdown(context=ctx)
