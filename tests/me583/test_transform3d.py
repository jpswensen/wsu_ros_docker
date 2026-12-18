"""pose_to_transform: geometry_msgs/Pose (quaternion x, y, z, w) -> transform3d.Transform."""
import numpy as np
import pytest
from geometry_msgs.msg import Pose
from scipy.spatial.transform import Rotation
from ME583_Helpers_F25 import pose_to_transform, quaternion_from_rpy

pytestmark = pytest.mark.unit

RPY = (0.3, -0.7, 1.9)
POS = (1.0, -2.0, 0.5)


def _pose(position, rpy):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = position
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quaternion_from_rpy(*rpy)
    return pose


def test_rotation_and_translation_match_pose():
    T = pose_to_transform(_pose(POS, RPY))
    np.testing.assert_allclose(T.R, Rotation.from_euler('xyz', RPY).as_matrix(), atol=1e-12)
    np.testing.assert_allclose(T.p, POS, atol=1e-12)


def test_applying_transform_to_point_is_rotate_then_translate():
    T = pose_to_transform(_pose(POS, RPY))
    v = np.array([0.2, -0.4, 1.1])
    expected = Rotation.from_euler('xyz', RPY).as_matrix() @ v + np.asarray(POS)
    np.testing.assert_allclose(T @ v, expected, atol=1e-12)


def test_inverse_undoes_the_pose():
    T = pose_to_transform(_pose(POS, RPY))
    R = Rotation.from_euler('xyz', RPY).as_matrix()
    np.testing.assert_allclose(T.inv.R, R.T, atol=1e-12)
    np.testing.assert_allclose(T.inv.p, -R.T @ np.asarray(POS), atol=1e-12)
