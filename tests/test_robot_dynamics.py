"""Generic recursive Newton-Euler against independent references."""

from __future__ import annotations

import numpy as np
import pytest
from robot_helpers import random_robot  # noqa: I001

from rmc import ArmDynamics
from rmc.robot import Dynamics, Inertial, dynamics_availability, make_template, ops, rrp_reference


def test_rrp_matches_the_repository_dynamics_exactly():
    robot, ref = rrp_reference(), ArmDynamics()
    dyn = Dynamics(robot)
    rng = np.random.default_rng(1)
    for _ in range(40):
        q, qd, qdd = rng.uniform(-1.5, 1.5, 3), rng.uniform(-2, 2, 3), rng.uniform(-3, 3, 3)
        assert np.allclose(dyn.inverse(q, qd, qdd), ref.rnea(q, qd, qdd), atol=1e-8, rtol=1e-10)
        assert np.allclose(dyn.mass_matrix(q), ref.mass_matrix(q), atol=1e-9)
        assert np.allclose(dyn.gravity_torque(q), ref.gravity_torque(q), atol=1e-8)
        assert np.allclose(dyn.bias(q, qd), ref.coriolis_torque(q, qd), atol=1e-8)


def test_single_pendulum_closed_form():
    r = ops.add_joint(make_template("empty"), "R", axis=(0, 1, 0), jid="hinge")
    m, L, I = 2.0, 0.5, 0.03  # point-ish rod: CoM at distance L along x, inertia about CoM I
    r.links[1].inertial = Inertial(mass=m, com=[L, 0, 0], inertia=[0.01, I, 0.02, 0, 0, 0])
    dyn = Dynamics(r)
    q = 0.7
    # rotation about +y by q: x-axis points to (cos q, 0, -sin q). Height of CoM = -L sin q.
    g = 9.81
    tau_g = dyn.gravity_torque([q])[0]
    assert tau_g == pytest.approx(-m * g * L * np.cos(q), rel=1e-9)
    assert dyn.mass_matrix([q])[0, 0] == pytest.approx(I + m * L**2, rel=1e-12)
    assert dyn.inverse([q], [0.0], [2.0])[0] == pytest.approx(
        (I + m * L**2) * 2.0 + tau_g, rel=1e-9
    )


def test_prismatic_vertical_mass():
    r = ops.add_joint(make_template("empty"), "P", axis=(0, 0, 1))
    r.links[1].inertial = Inertial(mass=3.0, com=[0.1, 0, 0], inertia=[0.01, 0.01, 0.01, 0, 0, 0])
    dyn = Dynamics(r)
    assert dyn.gravity_torque([0.2])[0] == pytest.approx(3.0 * 9.81)
    assert dyn.inverse([0.2], [0.0], [1.5])[0] == pytest.approx(3.0 * (9.81 + 1.5))


@pytest.mark.parametrize("seed", range(8))
def test_random_robots_dynamic_identities(seed):
    robot = random_robot(seed, n=5, dynamic=True)
    dyn = Dynamics(robot)
    rng = np.random.default_rng(seed)
    n = dyn.chain.n
    q, qd = rng.uniform(-1, 1, n), rng.uniform(-1, 1, n)
    M = dyn.mass_matrix(q)
    assert np.allclose(M, M.T) and np.all(np.linalg.eigvalsh(M) > 0)
    # gravity torque = dU/dq (finite differences)
    h = 1e-6
    grad = np.array(
        [
            (dyn.potential_energy(q + h * e) - dyn.potential_energy(q - h * e)) / (2 * h)
            for e in np.eye(n)
        ]
    )
    assert np.allclose(grad, dyn.gravity_torque(q), atol=1e-5)
    # forward ∘ inverse = identity
    qdd = rng.uniform(-1, 1, n)
    assert np.allclose(dyn.forward(q, qd, dyn.inverse(q, qd, qdd)), qdd, atol=1e-7)
    # Ṁ − 2C is skew-symmetric  ⇔  q̇ᵀ(Ṁ − 2C)q̇ = 0 ; checked through energy balance
    # d/dt(½ q̇ᵀ M q̇) = q̇ᵀ(τ − g)  for τ = inverse(q,q̇,q̈)  (power balance)
    dt = 1e-6
    q2, qd2 = q + qd * dt + 0.5 * qdd * dt**2, qd + qdd * dt
    q0, qd0 = q - qd * dt + 0.5 * qdd * dt**2, qd - qdd * dt
    T = lambda qq, vv: 0.5 * vv @ dyn.mass_matrix(qq) @ vv  # noqa: E731
    dT = (T(q2, qd2) - T(q0, qd0)) / (2 * dt)
    tau = dyn.inverse(q, qd, qdd)
    assert dT == pytest.approx(qd @ (tau - dyn.gravity_torque(q)), rel=1e-5, abs=1e-6)


def test_availability_refuses_to_invent_data():
    r = make_template("scara")
    av = dynamics_availability(r)
    assert (
        not av["dynamics"]
        and av["status"] == "no_disponible"
        and any("masa" in m for m in av["missing"])
    )
    with pytest.raises(ValueError, match="no disponible"):
        Dynamics(r)
    # partial data: still refused, and says exactly what is missing
    r.links[1].inertial.mass = 1.0
    assert any("centro de masas" in m for m in dynamics_availability(r)["missing"])


def test_estimated_data_is_labelled_estimated_not_calculated():
    r = make_template("planar2r")
    for lk in r.links[1:3]:
        lk.inertial = ops.estimate_inertial(r, lk.id, 2700.0, "aluminio")
    av = dynamics_availability(r)
    assert av["dynamics"] and av["status"] == "estimado" and av["estimated"]
    assert "massless" not in str(av) and any("herramienta" in h for h in av["hypotheses"])


def test_estimate_inertial_matches_closed_forms():
    r = make_template("empty")
    r = ops.add_joint(r, "R")
    from rmc.robot import Visual

    r.links[1].visual = [Visual("box", [0.2, 0.1, 0.05])]
    e = ops.estimate_inertial(r, r.links[1].id, 1000.0)
    m = 1000.0 * 0.2 * 0.1 * 0.05
    assert e.mass == pytest.approx(m) and e.source == "estimated" and e.assumptions
    assert e.inertia[0] == pytest.approx(m * (0.1**2 + 0.05**2) / 12)
    r.links[1].visual = [
        Visual(
            "cylinder",
            [0.4, 0.05],
        ),
        Visual("sphere", [0.05]),
    ]
    e2 = ops.estimate_inertial(r, r.links[1].id, 2000.0)
    assert e2.mass > 0
    with pytest.raises(Exception, match="geometría"):
        r.links[1].visual = None
        ops.estimate_inertial(r, r.links[1].id, 1000.0)
