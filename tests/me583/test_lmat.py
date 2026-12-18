"""Lmat is the point-feature interaction matrix: its columns act on a camera twist (v, w)."""
import numpy as np
import pytest
from ME583_Helpers_F25 import Lmat

pytestmark = pytest.mark.unit


def test_shape_is_two_rows_per_point_and_six_columns():
    rng = np.random.default_rng(0)
    X = np.vstack([rng.uniform(-1, 1, (2, 5)), rng.uniform(2, 5, (1, 5))])
    assert Lmat(X).shape == (10, 6)


def test_point_on_optical_axis_has_known_rows():
    L = Lmat(np.array([[0.0], [0.0], [2.0]]))
    np.testing.assert_allclose(L, [[-0.5, 0.0, 0.0, 0.0, -1.0, 0.0],
                                   [0.0, -0.5, 0.0, 1.0, 0.0, 0.0]], atol=1e-12)


def test_predicts_feature_motion_under_camera_twist():
    # Rigid-body model: a camera moving with (v, w) sees each point move as Xdot = -(v + w x X).
    rng = np.random.default_rng(1)
    n = 6
    X = np.vstack([rng.uniform(-1, 1, (2, n)), rng.uniform(2, 5, (1, n))])
    v = rng.uniform(-1, 1, 3)
    w = rng.uniform(-1, 1, 3)
    dt = 1e-6
    Xp = X - dt * (v[:, None] + np.cross(w, X.T).T)
    feat_rate = (Xp[:2] / Xp[2] - X[:2] / X[2]) / dt
    predicted = (Lmat(X) @ np.concatenate([v, w])).reshape(n, 2)
    np.testing.assert_allclose(predicted, feat_rate.T, rtol=1e-4, atol=1e-6)
