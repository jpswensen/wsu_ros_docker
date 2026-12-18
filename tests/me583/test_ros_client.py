"""FloatingCamClient against an in-process fake of the camera topics (no simulator)."""
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Twist
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image

import ME583_Helpers_F25 as helper

pytestmark = pytest.mark.ros

IMAGE_TOPIC = '/floating_camera/floating_camera/image_raw'
SET_POSE_TOPIC = '/floating_camera/set_pose'
POSE_TOPIC = '/floating_camera/pose'
CMD_VEL_TOPIC = '/floating_camera/cmd_vel'


def _spin_until(node, cond, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if cond():
            return True
        rclpy.spin_once(node, timeout_sec=0.02)
    return cond()


@pytest.fixture(scope='module', autouse=True)
def _rclpy_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def rig():
    fake = rclpy.create_node('me583_fake_floating_camera')
    received = SimpleNamespace(poses=[], twists=[])
    fake.create_subscription(Pose, SET_POSE_TOPIC, received.poses.append, 10)
    fake.create_subscription(Twist, CMD_VEL_TOPIC, received.twists.append, 10)
    image_pub = fake.create_publisher(Image, IMAGE_TOPIC, 10)
    pose_pub = fake.create_publisher(PoseStamped, POSE_TOPIC, 10)
    client = helper.FloatingCamClient()
    client.start()
    yield SimpleNamespace(fake=fake, received=received, image_pub=image_pub, pose_pub=pose_pub, client=client)
    client.stop()
    client.destroy_node()
    fake.destroy_node()


def test_rgb_camera_frames_arrive_as_bgr(rig):
    rgb = np.array([[[10, 20, 30], [40, 50, 60]]], np.uint8)
    msg = Image(height=1, width=2, encoding='rgb8', step=6, data=rgb.tobytes())

    def arrived():
        rig.image_pub.publish(msg)
        return rig.client.try_get_image() is not None

    assert _spin_until(rig.fake, arrived)
    np.testing.assert_array_equal(rig.client.try_get_image(), rgb[..., ::-1])


def test_publish_pose_rpy_sends_the_commanded_rotation(rig):
    rpy = (0.1, -0.4, 2.0)
    rig.client.publish_pose_rpy((1.0, 2.0, 3.0), rpy)
    assert _spin_until(rig.fake, lambda: len(rig.received.poses) > 0)
    pose = rig.received.poses[-1]
    assert (pose.position.x, pose.position.y, pose.position.z) == (1.0, 2.0, 3.0)
    q = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
    np.testing.assert_allclose(Rotation.from_quat(q).as_matrix(), Rotation.from_euler('xyz', rpy).as_matrix(), atol=1e-12)


def test_publish_pose_quat_passes_quaternion_through(rig):
    quat = (0.0, 0.6, 0.0, 0.8)
    rig.client.publish_pose_quat((0.5, 0.0, -1.0), quat)
    assert _spin_until(rig.fake, lambda: len(rig.received.poses) > 0)
    o = rig.received.poses[-1].orientation
    assert (o.x, o.y, o.z, o.w) == pytest.approx(quat)


def test_set_camera_velocity_publishes_linear_then_angular(rig):
    rig.client.set_camera_velocity((0.1, 0.2, 0.3), (0.4, 0.5, 0.6))
    assert _spin_until(rig.fake, lambda: len(rig.received.twists) > 0)
    t = rig.received.twists[-1]
    assert (t.linear.x, t.linear.y, t.linear.z) == pytest.approx((0.1, 0.2, 0.3))
    assert (t.angular.x, t.angular.y, t.angular.z) == pytest.approx((0.4, 0.5, 0.6))


def test_get_pose_reads_the_published_orientation(rig):
    rpy = (0.3, -0.7, 1.9)
    pose = PoseStamped()
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = 1.0, -2.0, 0.5
    pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = \
        helper.quaternion_from_rpy(*rpy)

    def has_pose():
        rig.pose_pub.publish(pose)
        return rig.client.get_pose() is not None

    assert _spin_until(rig.fake, has_pose)
    T = rig.client.get_pose()
    np.testing.assert_allclose(T.R, Rotation.from_euler('xyz', rpy).as_matrix(), atol=1e-12)
    np.testing.assert_allclose(T.p, [1.0, -2.0, 0.5], atol=1e-12)


def test_wait_for_image_returns_a_frame_published_after_the_call(rig):
    def frame(value, sec):
        msg = Image(height=1, width=1, encoding='rgb8', step=3, data=bytes([value] * 3))
        msg.header.stamp.sec = sec
        return msg

    rig.image_pub.publish(frame(10, 1))
    assert _spin_until(rig.fake, lambda: rig.client.try_get_image() is not None)
    # the frame already seen must not satisfy the call; the one published during the wait must
    threading.Timer(0.3, rig.image_pub.publish, args=(frame(20, 2),)).start()
    img = rig.client.wait_for_image(timeout=10.0)
    assert img[0, 0, 0] == 20


def test_camera_demo_builds_and_draws_nothing_without_a_display(rig, monkeypatch):
    import cv2
    import camera_demo

    monkeypatch.delenv('DISPLAY', raising=False)
    monkeypatch.delenv('WAYLAND_DISPLAY', raising=False)

    def no_gui(*args, **kwargs):
        raise AssertionError('OpenCV GUI call made without a display')

    for name in ('namedWindow', 'resizeWindow', 'imshow', 'waitKey', 'destroyAllWindows'):
        monkeypatch.setattr(cv2, name, no_gui)

    node = camera_demo.CameraDemo()
    try:
        assert node.show_window is False
        node.current_image = np.zeros((48, 64, 3), np.uint8)
        node.display_callback()
    finally:
        node.destroy_node()
