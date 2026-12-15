import numpy as np
import pytest

from rmc.kinematics import WorkspaceError
from rmc.trajectory import (
    CartesianPath,
    CartesianReference,
    JointQuintic,
    QuinticTimeScaling,
    cartesian_increment_goal,
    ik_along_path,
)


def test_quintic_boundary_conditions_and_peaks():
    T = 2.0
    s, sd, sdd = QuinticTimeScaling(T)(np.array([0.0, T, T / 2]))
    np.testing.assert_allclose(s, [0, 1, 0.5], atol=1e-15)
    np.testing.assert_allclose(sd[:2], 0, atol=1e-15)
    np.testing.assert_allclose(sdd, 0, atol=1e-12)
    assert sd[2] == pytest.approx(1.875 / T)
    t = np.linspace(0, T, 100001)
    assert np.abs(QuinticTimeScaling(T)(t)[2]).max() == pytest.approx(10 / np.sqrt(3) / T**2,
                                                                       rel=1e-6)


def test_quintic_derivatives_consistent():
    ts = QuinticTimeScaling(1.3)
    t = np.linspace(0.05, 1.25, 50)
    h = 1e-6
    np.testing.assert_allclose((ts(t + h)[0] - ts(t - h)[0]) / (2 * h), ts(t)[1], atol=1e-8)
    np.testing.assert_allclose((ts(t + h)[1] - ts(t - h)[1]) / (2 * h), ts(t)[2], atol=1e-6)


def test_quintic_rejects_bad_duration():
    with pytest.raises(ValueError):
        QuinticTimeScaling(0.0)


def test_joint_quintic_holds_goal():
    ref = JointQuintic([0, 0, 0], [1, -1, 0.5], 1.0)
    q, qd, qdd = ref.sample(5.0)
    np.testing.assert_allclose(q, [1, -1, 0.5])
    np.testing.assert_allclose(qd, 0)
    np.testing.assert_allclose(qdd, 0)


def test_circle_path_derivatives():
    path = CartesianPath.circle_xy([-1.5, -1.5, 2.0], 0.5)
    u = np.linspace(0, 1, 37)
    p = path.position(u)
    np.testing.assert_allclose(np.linalg.norm(p[:, :2] - [-1.5, -1.5], axis=1), 0.5)
    np.testing.assert_allclose(p[:, 2], 2.0)
    h = 1e-6
    np.testing.assert_allclose((path.position(u + h) - path.position(u - h)) / (2 * h),
                               path.first(u), atol=1e-7)
    np.testing.assert_allclose((path.first(u + h) - path.first(u - h)) / (2 * h),
                               path.second(u), atol=1e-5)


def test_ik_along_path_is_continuous_and_exact(kin):
    path = CartesianPath.circle_xy([-1.5, -1.5, 2.0], 0.5)
    pts = path.position(np.linspace(0, 1, 361))
    q = ik_along_path(kin, pts, [0, 0, 0])
    np.testing.assert_allclose(kin.position(q), pts, atol=1e-12)
    assert np.abs(np.diff(q, axis=0)).max() < 0.1


def test_ik_along_path_rejects_unreachable(kin):
    with pytest.raises(WorkspaceError):
        ik_along_path(kin, [[-1, -1, 2], [0.0, 0.0, 1.0]], [0, 0, 0])


def test_cartesian_reference_consistency(kin):
    """q(t) reaches p(t); J q̇ = ṗ; q̈ equals the time derivative of q̇."""
    path = CartesianPath.line([-1.0, -1.0, 2.0], [-1.15, -1.15, 2.15])
    ref = CartesianReference(kin, path, 1.5, [0, 0, 0])
    ts = QuinticTimeScaling(1.5)
    h = 1e-5
    for t in np.linspace(0.1, 1.4, 9):
        q, qd, qdd = ref.sample(t)
        u, ud, _ = ts(t)
        np.testing.assert_allclose(kin.position(q), path.position(u), atol=1e-12)
        np.testing.assert_allclose(kin.jacobian(q) @ qd, path.first(u) * ud, atol=1e-10)
        qd_fd = (ref.sample(t + h)[1] - ref.sample(t - h)[1]) / (2 * h)
        np.testing.assert_allclose(qdd, qd_fd, atol=1e-5)


def test_d4_goal_is_exact_increment(kin):
    qf = cartesian_increment_goal(kin, [0, 0, 0], [-0.15, -0.15, 0.15])
    np.testing.assert_allclose(kin.position(qf) - kin.position([0, 0, 0]), [-0.15, -0.15, 0.15],
                               atol=1e-12)
    assert np.linalg.norm(qf) < 1.0  # nearest branch, not a flipped configuration
