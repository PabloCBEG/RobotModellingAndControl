import dataclasses

import numpy as np
import pytest

from rmc.control import (
    ComputedTorqueController,
    PDController,
    PIDController,
    computed_torque_gains,
    effective_inertia,
    pd_gains,
    pid_gains,
)
from rmc.dynamics import ArmDynamics
from rmc.simulation import simulate_closed_loop
from rmc.trajectory import JointQuintic, cartesian_increment_goal

Q0 = np.zeros(3)


@pytest.fixture(scope="module")
def goal(kin):
    return cartesian_increment_goal(kin, Q0, [-0.15, -0.15, 0.15])


def test_gain_formulas(dyn):
    J = effective_inertia(dyn, Q0)
    g = pd_gains(dyn, Q0, wn=10, zeta=0.7)
    np.testing.assert_allclose(g.Kp, J * 100)
    np.testing.assert_allclose(g.Kd, 2 * 0.7 * 10 * J)
    gi = pid_gains(dyn, Q0, wn=10)
    # J s^3 + Kd s^2 + Kp s + Ki = J (s + wn)^3
    np.testing.assert_allclose(np.c_[gi.Kd / J, gi.Kp / J, gi.Ki / J], [[30, 300, 1000]] * 3)
    for j in range(3):
        roots = np.roots([J[j], gi.Kd[j], gi.Kp[j], gi.Ki[j]])
        np.testing.assert_allclose(roots, -10, atol=1e-3)
    with pytest.raises(ValueError):
        pd_gains(dyn, Q0, wn=10, zeta=0)
    with pytest.raises(ValueError):
        PDController([-1, 1, 1], [1, 1, 1])


def test_computed_torque_matches_analytic_error_dynamics(dyn, goal):
    """Perfect model: ë + 2 wn ė + wn² e = 0 for each joint, solution e0 (1 + wn t) e^{-wn t}."""
    wn = 8.0
    kp, kd = computed_torque_gains(wn, zeta=1.0)
    ref = JointQuintic(goal, goal, 1.0)  # constant reference
    e0 = np.array([0.05, -0.03, 0.02])
    res = simulate_closed_loop(dyn, ComputedTorqueController(dyn, kp, kd), ref, 1.5,
                               q0=goal - e0, qd0=np.zeros(3), n_samples=151)
    expected = np.outer((1 + wn * res.t) * np.exp(-wn * res.t), e0)
    np.testing.assert_allclose(res.error, expected, atol=1e-8)


def test_computed_torque_tracks_trajectory(dyn, goal):
    kp, kd = computed_torque_gains(10)
    res = simulate_closed_loop(dyn, ComputedTorqueController(dyn, kp, kd),
                               JointQuintic(Q0, goal, 1.0), 2.0, n_samples=201)
    assert np.abs(res.error).max() < 1e-7


def test_pd_steady_state_error_matches_prediction(dyn, goal):
    """Without gravity compensation, Kp (q_ref - q_ss) = g(q_ss) at equilibrium."""
    g = pd_gains(dyn, Q0, 10)
    res = simulate_closed_loop(dyn, PDController(g.Kp, g.Kd), JointQuintic(Q0, goal, 1.0), 6.0,
                               n_samples=301)
    q_ss = res.q[-1]
    np.testing.assert_allclose(g.Kp * (goal - q_ss), dyn.gravity_torque(q_ss), rtol=1e-4, atol=1e-3)
    assert np.abs(res.error[-1, :2]).min() > 1e-2  # the error is real and significant
    assert np.abs(res.qd[-1]).max() < 1e-4


def test_pd_gravity_compensation_and_pid_remove_offset(dyn, goal):
    g = pd_gains(dyn, Q0, 10)
    gi = pid_gains(dyn, Q0, 10)
    ref = JointQuintic(Q0, goal, 1.0)
    for ctrl in (PDController(g.Kp, g.Kd, gravity_model=dyn), PIDController(gi.Kp, gi.Ki, gi.Kd)):
        res = simulate_closed_loop(dyn, ctrl, ref, 6.0, n_samples=301)
        assert np.abs(res.error[-1]).max() < 1e-5, ctrl.name


def test_computed_torque_robust_to_model_error(params, goal):
    """10 % heavier links in the plant: tracking degrades gracefully but stays bounded."""
    heavy = dataclasses.replace(params, material=dataclasses.replace(params.material,
                                                                       density=5800 * 1.1))
    plant, model = ArmDynamics(heavy), ArmDynamics(params)
    kp, kd = computed_torque_gains(10)
    res = simulate_closed_loop(plant, ComputedTorqueController(model, kp, kd),
                               JointQuintic(Q0, goal, 1.0), 4.0, n_samples=201)
    assert 1e-4 < np.abs(res.error).max() < 0.05


def test_torque_limit_respected(dyn, goal):
    g = pd_gains(dyn, Q0, 10)
    limit = np.array([1500.0, 1000.0, 300.0])
    res = simulate_closed_loop(dyn, PDController(g.Kp, g.Kd, gravity_model=dyn),
                               JointQuintic(Q0, goal, 0.5), 1.5, torque_limit=limit, n_samples=151)
    assert np.all(np.abs(res.tau) <= limit + 1e-9)


def test_pid_integral_clamp():
    c = PIDController([1, 1, 1], [1, 1, 1], [0, 0, 0], integral_limit=[0.1, 0.1, 0.1])
    z = np.array([0.1, -0.1, 0.05])
    zdot = c.state_derivative(np.zeros(3), np.zeros(3), np.ones(3), np.zeros(3), z)
    np.testing.assert_allclose(zdot, [0.0, 1.0, 1.0])
