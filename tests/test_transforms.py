import numpy as np
import pytest

from rmc.transforms import (
    dh_transform,
    euler_zxz_to_matrix,
    homogeneous,
    invert_transform,
    is_rotation_matrix,
    matrix_to_euler_zxz,
    rot_x,
    rot_z,
    skew,
    wrap_to_pi,
)


def test_dh_equals_elementary_composition(rng):
    for _ in range(50):
        th, d, a, al = rng.uniform(-3, 3, 4)
        Tz = homogeneous(rot_z(th), [0, 0, d])
        Tx = homogeneous(rot_x(al), [a, 0, 0])
        np.testing.assert_allclose(dh_transform(th, d, a, al), Tz @ Tx, atol=1e-15)


def test_rotations_are_proper(rng):
    for ang in rng.uniform(-10, 10, 20):
        assert is_rotation_matrix(rot_x(ang))
        assert is_rotation_matrix(rot_z(ang))
    assert not is_rotation_matrix(np.diag([1.0, 1.0, -1.0]))


def test_invert_transform(rng):
    T = dh_transform(*rng.uniform(-2, 2, 4))
    np.testing.assert_allclose(invert_transform(T) @ T, np.eye(4), atol=1e-14)


def test_skew_matches_cross(rng):
    a, b = rng.normal(size=(2, 3))
    np.testing.assert_allclose(skew(a) @ b, np.cross(a, b), atol=1e-15)


def test_wrap_to_pi():
    np.testing.assert_allclose(wrap_to_pi([0.0, 3 * np.pi, -np.pi, np.pi, 7.0]),
                               [0.0, np.pi, np.pi, np.pi, 7.0 - 2 * np.pi], atol=1e-12)


def test_euler_zxz_roundtrip_generic(rng):
    for _ in range(200):
        phi, psi = rng.uniform(-np.pi, np.pi, 2)
        theta = rng.uniform(1e-3, np.pi - 1e-3)
        R = euler_zxz_to_matrix(phi, theta, psi)
        ang, lock = matrix_to_euler_zxz(R)
        assert not lock
        np.testing.assert_allclose(ang, [phi, theta, psi], atol=1e-9)


@pytest.mark.parametrize("theta", [0.0, np.pi])
def test_euler_zxz_gimbal_lock_is_finite_and_exact(theta):
    R = euler_zxz_to_matrix(0.4, theta, -1.1)
    ang, lock = matrix_to_euler_zxz(R)
    assert lock
    assert np.all(np.isfinite(ang))
    assert ang[2] == 0.0
    np.testing.assert_allclose(euler_zxz_to_matrix(*ang), R, atol=1e-12)
