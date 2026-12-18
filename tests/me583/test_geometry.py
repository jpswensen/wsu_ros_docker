"""Two-view geometry on synthetic points with known pose.

Convention (triangulate_points): X1 = R12 @ X2 + T12, so T12 is camera 2's origin in camera 1's frame.
"""
import itertools

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from ME583_Helpers_F25 import essential_from_RT, motion_from_E, triangulate_points, triangulate_points_algebraic

pytestmark = pytest.mark.unit


def _scene(seed, n=12):
    rng = np.random.default_rng(seed)
    R12 = Rotation.from_rotvec([0.02, -0.15, 0.08]).as_matrix()
    T12 = np.array([0.4, -0.05, 0.1])
    X1 = np.vstack([rng.uniform(-1, 1, (2, n)), rng.uniform(3, 6, (1, n))])
    X2 = R12.T @ (X1 - T12[:, None])
    return R12, T12, X1, X2, X1 / X1[2], X2 / X2[2]


def test_triangulate_recovers_points_in_both_camera_frames():
    R12, T12, X1, X2, x1m, x2m = _scene(0)
    X1e, X2e = triangulate_points(x1m, x2m, R12, T12)
    np.testing.assert_allclose(X1e, X1, atol=1e-3)
    np.testing.assert_allclose(X2e, X2, atol=1e-3)


def _svd_with_signs(monkeypatch, signs):
    """Patch np.linalg.svd so 3x3 inputs come back as another valid SVD: U -> U D, Vt -> D Vt, D = diag(signs).
    S = diag(s, s, 0) commutes with D, so U S Vt is unchanged; only the sign choice LAPACK made differs.
    """
    real_svd = np.linalg.svd
    d = np.asarray(signs, dtype=float)

    def svd(a, *args, **kwargs):
        U, S, Vt = real_svd(a, *args, **kwargs)
        if np.shape(a) == (3, 3):
            U = U * d
            Vt = d[:, None] * Vt
        return U, S, Vt

    monkeypatch.setattr(np.linalg, 'svd', svd)


SIGN_PATTERNS = list(itertools.product([1.0, -1.0], repeat=3))


@pytest.mark.parametrize('signs', SIGN_PATTERNS, ids=lambda d: ''.join('+' if v > 0 else '-' for v in d))
@pytest.mark.parametrize('scale', [1.0, -1.0], ids=['E', 'neg_E'])
def test_motion_from_E_recovers_R12_and_T12_direction(monkeypatch, signs, scale):
    R12, T12, X1, X2, x1m, x2m = _scene(2)
    # motion_from_E takes E with x1^T E x2 = 0, i.e. E = [T12]x R12 for X1 = R12 X2 + T12.
    # -E satisfies the same constraint, so the translation sign must come from cheirality.
    E = scale * essential_from_RT(R12, T12)
    _svd_with_signs(monkeypatch, signs)
    R_out, t_out = motion_from_E(E, x1m, x2m)
    np.testing.assert_allclose(R_out, R12, atol=1e-6)
    np.testing.assert_allclose(t_out / np.linalg.norm(t_out), T12 / np.linalg.norm(T12), atol=1e-6)


def test_triangulate_points_algebraic_matches_truth_noise_free():
    R12, T12, X1, X2, x1m, x2m = _scene(3)
    X1e, X2e = triangulate_points_algebraic(x1m, x2m, R12, T12)
    np.testing.assert_allclose(X1e, X1, atol=1e-9)
    np.testing.assert_allclose(X2e, X2, atol=1e-9)
