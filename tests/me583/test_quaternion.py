"""quaternion_from_rpy must equal the tf_transformations convention (sxyz, returned as x, y, z, w)."""
import math

import numpy as np
import pytest
import tf_transformations as tf
from transforms3d import euler
from ME583_Helpers_F25 import quaternion_from_rpy

pytestmark = pytest.mark.unit

ANGLES = np.linspace(-np.pi, np.pi, 9)
GRID = [(r, p, y) for r in ANGLES for p in ANGLES for y in ANGLES]


def _hamilton(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def _reference_xyzw(roll, pitch, yaw):
    """R = Rz(yaw) Ry(pitch) Rx(roll), built as a Hamilton product of half-angle quaternions."""
    qx = np.array([math.cos(roll / 2), math.sin(roll / 2), 0.0, 0.0])
    qy = np.array([math.cos(pitch / 2), 0.0, math.sin(pitch / 2), 0.0])
    qz = np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])
    w, x, y, z = _hamilton(qz, _hamilton(qy, qx))
    return np.array([x, y, z, w])


def test_matches_closed_form_product_over_full_angle_range():
    for rpy in GRID:
        np.testing.assert_allclose(quaternion_from_rpy(*rpy), _reference_xyzw(*rpy), atol=1e-12, err_msg=str(rpy))


def test_matches_tf_transformations_exactly():
    for rpy in GRID:
        np.testing.assert_allclose(quaternion_from_rpy(*rpy), tf.quaternion_from_euler(*rpy), atol=1e-12, err_msg=str(rpy))


def test_matches_transforms3d_sxyz_after_reordering_to_xyzw():
    for rpy in GRID:
        w, x, y, z = euler.euler2quat(*rpy, axes='sxyz')
        np.testing.assert_allclose(quaternion_from_rpy(*rpy), [x, y, z, w], atol=1e-12, err_msg=str(rpy))


def test_output_is_unit_length():
    for rpy in GRID:
        assert np.linalg.norm(quaternion_from_rpy(*rpy)) == pytest.approx(1.0, abs=1e-12)
