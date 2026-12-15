import numpy as np
import pytest

import legacy_matlab as legacy
from rmc.kinematics import (
    ArmKinematics,
    SingularConfigurationError,
    WorkspaceError,
    full_chain,
    sample_configurations,
)
from rmc.transforms import euler_zxz_to_matrix


# ---------------------------------------------------------------- forward
def test_home_position_matches_robot_figure(kin):
    # HOME: column L0 up, L1 along -y, L2 up, L3A along -x, L3B along -y
    np.testing.assert_allclose(kin.position([0, 0, 0]), [-1.0, -1.0, 2.0], atol=1e-15)


def test_closed_form_equals_dh_chain(kin, rng):
    for q in sample_configurations(200, rng):
        np.testing.assert_allclose(kin.position(q), kin.chain.end_transform(q)[:3, 3], atol=1e-13)


def test_position_is_vectorised(kin, rng):
    q = sample_configurations(50, rng)
    np.testing.assert_allclose(kin.position(q), np.array([kin.position(qi) for qi in q]))


def test_matches_legacy_closed_form(kin, rng):
    for q in sample_configurations(100, rng):
        np.testing.assert_allclose(kin.position(q), legacy.fk(q)[0], atol=1e-13)


def test_euler_angles_reproduce_rotation_and_legacy(kin, rng):
    for q in sample_configurations(100, rng):
        pose = kin.forward(q)
        np.testing.assert_allclose(euler_zxz_to_matrix(*pose.euler_zxz), pose.rotation, atol=1e-12)
        if not pose.gimbal_lock:
            np.testing.assert_allclose(pose.euler_zxz, legacy.fk(q)[1], atol=1e-9)


def test_euler_gimbal_lock_is_handled(kin):
    """cos(q1) sin(q2) = ±1 gives theta = 0 or pi; angles must stay finite and exact."""
    q = [0.0, np.pi / 2, 0.3]
    pose = kin.forward(q)
    assert pose.gimbal_lock and np.all(np.isfinite(pose.euler_zxz))
    np.testing.assert_allclose(euler_zxz_to_matrix(*pose.euler_zxz), pose.rotation, atol=1e-12)


def test_six_dof_chain_matches_legacy_matrices(params):
    """6-DOF DH table reproduces legacy matricesTH.m (T34, T45, T56) for random q."""
    d = params.dimensions
    chain = full_chain(d)
    rng = np.random.default_rng(1)
    for q in rng.uniform(-1, 1, (20, 6)):
        q4, q5, q6 = q[3:]
        T34 = np.array([[-1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, d.L4 + q4], [0, 0, 0, 1]])
        T45 = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, d.L5 + q5], [0, 0, 0, 1]])
        c, s = np.cos(q6), np.sin(q6)
        T56 = np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, d.L6], [0, 0, 0, 1]])
        np.testing.assert_allclose(chain.joints[3].transform(q4), T34, atol=1e-15)
        np.testing.assert_allclose(chain.joints[4].transform(q5), T45, atol=1e-15)
        np.testing.assert_allclose(chain.joints[5].transform(q6), T56, atol=1e-15)
    # first three joints place joint 4 where the 3-DOF arm puts frame 3
    arm = ArmKinematics(d)
    for q in rng.uniform(-1, 1, (20, 6)):
        np.testing.assert_allclose(chain.frames(q)[3][:3, 3], arm.position(q[:3]), atol=1e-13)


# ---------------------------------------------------------------- inverse
def test_ik_generic_has_four_exact_solutions(kin, rng):
    for q in sample_configurations(300, rng):
        p = kin.position(q)
        sols = kin.inverse(p)
        assert sols.shape == (4, 3)
        np.testing.assert_allclose(kin.position(sols), np.broadcast_to(p, (4, 3)), atol=1e-11)
        # the generating configuration is among the solutions
        dist = np.abs(np.angle(np.exp(1j * (sols[:, :2] - q[:2])))).sum(1) + np.abs(sols[:, 2] - q[2])
        assert dist.min() < 1e-9


def test_ik_outside_workspace_returns_no_solution(kin):
    # on the joint-1 axis: y^2 + (z-L0)^2 = 0 < A^2
    assert kin.inverse([0.3, 0.0, 1.0]).shape == (0, 3)
    with pytest.raises(WorkspaceError):
        kin.inverse_nearest([0.3, 0.0, 1.0], [0, 0, 0])


def test_ik_on_inner_boundary_merges_branches(kin):
    """w = 0: target on the cylinder of radius A around joint-1 axis -> 2 solutions."""
    A = kin.dim.lateral_offset
    p = [1.5, A * np.cos(0.4), kin.dim.L0 + A * np.sin(0.4)]
    sols = kin.inverse(p)
    assert sols.shape == (2, 3)
    np.testing.assert_allclose(kin.position(sols), np.broadcast_to(p, (2, 3)), atol=1e-9)


def test_ik_at_prismatic_singularity(kin):
    q = np.array([0.3, 0.2, -kin.dim.L3A])  # d = 0
    sols = kin.inverse(kin.position(q))
    assert sols.shape[0] == 2  # d-branches coincide
    np.testing.assert_allclose(kin.position(sols), np.broadcast_to(kin.position(q), (2, 3)),
                               atol=1e-9)


@pytest.mark.parametrize("p", [
    [-1.2, -1.5, 1.0],  # z = L0: legacy divided by (z - L0)
    [-1.0, -1.0, 2.0],  # HOME
])
def test_regression_legacy_ik_failures_fixed(kin, p):
    sols = kin.inverse(p)
    assert sols.shape[0] == 4
    np.testing.assert_allclose(kin.position(sols), np.broadcast_to(p, sols.shape), atol=1e-12)


def test_legacy_ik_failure_documented():
    """The legacy IK returns NaN for every solution when z = L0."""
    assert np.isnan(legacy.ik([-1.2, -1.5, 1.0])[0]).all()


def test_ik_near_cos_q2_zero(kin):
    """Legacy q3 = (...)/cos(q2) was singular at q2 = ±pi/2 (not a real singularity)."""
    q = np.array([0.4, np.pi / 2, 0.25])
    assert not kin.singularity(q)
    sols = kin.inverse(kin.position(q))
    assert sols.shape == (4, 3)
    assert np.min(np.linalg.norm(sols - q, axis=1)) < 1e-9


def test_inverse_nearest_selects_branch_and_unwraps(kin):
    q = np.array([3.0, -3.0, 0.2])
    q_ref = q + np.array([2 * np.pi, 0.0, 0.0]) + 0.01
    np.testing.assert_allclose(kin.inverse_nearest(kin.position(q), q_ref),
                               q + [2 * np.pi, 0, 0], atol=1e-9)


@pytest.mark.parametrize("bad", [[np.nan, 0, 0], [0, 0], [np.inf, 1, 1]])
def test_input_validation(kin, bad):
    with pytest.raises(ValueError):
        kin.inverse(bad)
    with pytest.raises(ValueError):
        kin.jacobian(bad)


# ---------------------------------------------------------------- differential
def test_jacobian_matches_finite_differences(kin, rng):
    h = 1e-6
    for q in sample_configurations(100, rng):
        J_fd = np.column_stack([(kin.position(q + h * e) - kin.position(q - h * e)) / (2 * h)
                                for e in np.eye(3)])
        np.testing.assert_allclose(kin.jacobian(q), J_fd, atol=1e-8)


def test_jacobian_matches_geometric_jacobian(kin, rng):
    for q in sample_configurations(100, rng):
        np.testing.assert_allclose(kin.jacobian(q), kin.chain.geometric_jacobian(q)[:3], atol=1e-12)


def test_jacobian_determinant_closed_form(kin, rng):
    for q in sample_configurations(200, rng):
        assert kin.jacobian_determinant(q) == pytest.approx(np.linalg.det(kin.jacobian(q)),
                                                             abs=1e-12)


def test_singularities_classified(kin):
    d = kin.dim
    assert kin.singularity([0.1, 0.2, -d.L3A]) == ["prismatic-retracted"]
    q2 = 0.3
    dext = d.L2 / np.tan(q2)  # w = L2 cos q2 - d sin q2 = 0
    q = [0.1, q2, dext - d.L3A]
    assert kin.singularity(q) == ["boundary"]
    assert abs(kin.jacobian_determinant(q)) < 1e-12
    with pytest.raises(SingularConfigurationError):
        kin.inverse_jacobian(q)
    assert kin.singularity([0, 0, 0]) == []


def test_inverse_jacobian(kin, rng):
    for q in sample_configurations(50, rng):
        if abs(kin.jacobian_determinant(q)) > 1e-3:
            np.testing.assert_allclose(kin.inverse_jacobian(q) @ kin.jacobian(q), np.eye(3),
                                       atol=1e-9)
