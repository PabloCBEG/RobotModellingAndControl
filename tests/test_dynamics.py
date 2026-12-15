import dataclasses

import numpy as np
import pytest

import legacy_matlab as legacy
from rmc.dynamics import ArmDynamics
from rmc.kinematics import sample_configurations
from rmc.parameters import Drive, RobotParameters
from rmc.simulation import IntegratorSettings, simulate_open_loop


@pytest.fixture(scope="module")
def lagrange(params):
    sympy = pytest.importorskip("sympy")  # noqa: F841
    from rmc.symbolic import lagrange_model

    return lagrange_model(params)


def test_mass_matrix_symmetric_positive_definite(dyn, rng):
    for q in sample_configurations(100, rng, q3_range=(-3, 3)):
        M = dyn.mass_matrix(q)
        np.testing.assert_allclose(M, M.T, atol=1e-12)
        assert np.linalg.eigvalsh(M).min() > 0


def test_rnea_matches_independent_lagrange_derivation(dyn, lagrange, rng):
    """Newton-Euler (numeric, base frame) vs Euler-Lagrange (symbolic, energy-based)."""
    for q in sample_configurations(30, rng):
        qd = rng.uniform(-2, 2, 3)
        np.testing.assert_allclose(dyn.mass_matrix(q), lagrange.mass_matrix(q), atol=1e-9)
        np.testing.assert_allclose(dyn.gravity_torque(q), lagrange.gravity(q), atol=1e-9)
        np.testing.assert_allclose(dyn.coriolis_torque(q, qd), lagrange.coriolis(q, qd) @ qd,
                                   atol=1e-9)


def test_coriolis_matrix_christoffel_and_skew_property(dyn, lagrange, rng):
    for q in sample_configurations(10, rng):
        qd = rng.uniform(-2, 2, 3)
        C = dyn.coriolis_matrix(q, qd)
        np.testing.assert_allclose(C, lagrange.coriolis(q, qd), atol=1e-6)
        h = 1e-6
        Mdot = (dyn.mass_matrix(q + h * qd) - dyn.mass_matrix(q - h * qd)) / (2 * h)
        S = Mdot - 2 * C
        np.testing.assert_allclose(S, -S.T, atol=1e-6)


def test_gravity_is_potential_gradient(dyn, rng):
    h = 1e-6
    for q in sample_configurations(30, rng):
        grad = [(dyn.potential_energy(q + h * e) - dyn.potential_energy(q - h * e)) / (2 * h)
                for e in np.eye(3)]
        np.testing.assert_allclose(dyn.gravity_torque(q), grad, atol=1e-5)


def test_inverse_forward_dynamics_consistency(dyn, rng):
    for q in sample_configurations(50, rng):
        qd, qdd = rng.uniform(-2, 2, (2, 3))
        tau = dyn.inverse_dynamics(q, qd, qdd)
        np.testing.assert_allclose(dyn.forward_dynamics(q, qd, tau), qdd, atol=1e-9)


def test_static_equilibrium(dyn, rng):
    for q in sample_configurations(20, rng):
        np.testing.assert_allclose(dyn.forward_dynamics(q, np.zeros(3), dyn.gravity_torque(q)),
                                   np.zeros(3), atol=1e-10)


def test_hand_checkable_gravity_reference_case(dyn, params):
    """HOME configuration, gravity torques computed by hand from CoM positions.

    For a revolute joint with unit axis u through point a, dz_i/dq = (u x (c_i - a))_z,
    and g_j = dV/dq_j = sum_i m_i g dz_i/dq_j.

    * joint 1: u = +x_B through (0, 0, L0)  -> dz/dq1 = y_i
    * joint 2: u = -y_B through (0, -L1, L0) -> dz/dq2 = x_i
    * joint 3 slides along -x_B at HOME     -> no gravity component.
    """
    d = params.dimensions
    m1, m2, m3 = dyn.masses
    com = dyn.com_positions([0, 0, 0])
    np.testing.assert_allclose(com[0], [0, -d.L1 / 2, d.L0], atol=1e-15)
    np.testing.assert_allclose(com[1], [0, -d.L1, d.L0 + d.L2 / 2], atol=1e-15)
    np.testing.assert_allclose(com[2], [-2 / 3, -d.L1 - 1 / 12, d.L0 + d.L2], atol=1e-15)
    g = params.gravity
    tau = dyn.gravity_torque([0, 0, 0])
    assert tau[0] == pytest.approx(g * (m1 * com[0][1] + m2 * com[1][1] + m3 * com[2][1]), rel=1e-12)
    assert tau[1] == pytest.approx(g * m3 * com[2][0], rel=1e-12)
    assert tau[2] == pytest.approx(0.0, abs=1e-9)


def test_regression_gravity_loads_joint_one(dyn, rng):
    """Legacy model had g1 = 0 identically (gravity applied along x_B)."""
    for q in sample_configurations(20, rng):
        assert abs(dyn.gravity_torque(q)[0]) > 1.0 or abs(np.cos(q[0])) < 0.2


def test_legacy_inertia_and_coriolis_terms_reproduced(dyn, rng):
    """Legacy Ma and Va (5 significant digits) agree; only gravity differed."""
    Ma, Va, Ga = legacy.dynamic_model()
    for q in sample_configurations(20, rng):
        qd = rng.uniform(-1, 1, 3)
        np.testing.assert_allclose(Ma(q), dyn.actuated_mass_matrix(q), rtol=2e-4, atol=1e-2)
        np.testing.assert_allclose(Va(q, qd), dyn.coriolis_torque(q, qd) + dyn.friction_torque(qd),
                                   rtol=1e-4, atol=1e-3)


def test_regression_legacy_gravity_root_cause(dyn, rng):
    """Legacy Ga equals the gravity load for gravity along -x_B (frame-0 z axis).

    The legacy Newton-Euler script set the base acceleration to [0 0 g] in
    frame 0, whose z axis is the horizontal x_B; hence g1 = 0 identically.
    """
    _, _, Ga = legacy.dynamic_model()
    for q in sample_configurations(10, rng):
        np.testing.assert_allclose(_gravity_along(dyn, q, np.array([0.0, 0.0, -9.81])),
                                   dyn.gravity_torque(q), rtol=1e-6, atol=1e-6)
        np.testing.assert_allclose(Ga(q), _gravity_along(dyn, q, np.array([-9.81, 0.0, 0.0])),
                                   rtol=1e-6, atol=1e-5)
        assert not np.allclose(Ga(q), dyn.gravity_torque(q), atol=1.0)


def _gravity_along(dyn, q, gvec):
    """Generalised gravity force for an arbitrary gravity vector: -J_c^T m g."""
    h = 1e-7
    tau = np.zeros(3)
    for j, e in enumerate(np.eye(3)):  # tau_j = dV/dq_j, V = -sum m g.c
        dc = (dyn.com_positions(q + h * e) - dyn.com_positions(q - h * e)) / (2 * h)
        tau[j] = -sum(m * gvec @ dci for m, dci in zip(dyn.masses, dc, strict=True))
    return tau


def test_energy_conserved_without_friction(params):
    """Free motion (tau = 0, no friction): total energy must stay constant."""
    drives = tuple(Drive(d.rotor_inertia, 0.0, d.gear_ratio) for d in params.drives)
    plant = ArmDynamics(dataclasses.replace(params, drives=drives))
    q0, qd0 = np.array([0.4, -0.3, 0.2]), np.array([0.5, -0.8, 0.3])
    res = simulate_open_loop(plant, lambda t, q, qd: np.zeros(3), q0, qd0, 2.0, n_samples=201,
                             settings=IntegratorSettings(rtol=1e-11, atol=1e-12))
    E = np.array([plant.kinetic_energy(q, qd) + plant.potential_energy(q)
                  for q, qd in zip(res.q, res.qd, strict=True)])
    assert np.ptp(E) / np.abs(E).max() < 1e-8
    assert np.ptp(res.q[:, 0]) > 0.1  # the arm really moved


def test_friction_dissipates_energy(dyn):
    res = simulate_open_loop(dyn, lambda t, q, qd: np.zeros(3), [0.4, -0.3, 0.2], [0.5, -0.8, 0.3],
                             1.0, n_samples=101)
    E = np.array([dyn.kinetic_energy(q, qd) + dyn.potential_energy(q)
                  for q, qd in zip(res.q, res.qd, strict=True)])
    assert np.all(np.diff(E) <= 1e-6 * np.abs(E).max())


def test_input_validation(dyn):
    with pytest.raises(ValueError):
        dyn.rnea([0, 0], [0, 0, 0], [0, 0, 0])
    with pytest.raises(ValueError):
        dyn.forward_dynamics([0, 0, 0], [0, np.nan, 0], [0, 0, 0])
    with pytest.raises(ValueError):
        RobotParameters(gravity=-1)
