"""Coarse performance guards (bounds are ~10x above measured values on a laptop core)."""

import time

import numpy as np
import pytest

from rmc.control import ComputedTorqueController, computed_torque_gains
from rmc.simulation import simulate_closed_loop
from rmc.trajectory import JointQuintic

pytestmark = pytest.mark.performance


def _per_call(f, n=500):
    f()
    t = time.perf_counter()
    for _ in range(n):
        f()
    return (time.perf_counter() - t) / n


def test_forward_dynamics_speed(dyn):
    q, qd, tau = np.array([0.1, 0.2, 0.3]), np.array([0.3, 0.2, 0.1]), np.ones(3)
    assert _per_call(lambda: dyn.forward_dynamics(q, qd, tau)) < 3e-3


def test_ik_speed(kin):
    p = kin.position([0.2, -0.3, 0.1])
    assert _per_call(lambda: kin.inverse(p)) < 1e-3


def test_closed_loop_simulation_speed(dyn):
    kp, kd = computed_torque_gains(10)
    ref = JointQuintic([0, 0, 0], [0.1, -0.2, 0.4], 1.0)
    t = time.perf_counter()
    simulate_closed_loop(dyn, ComputedTorqueController(dyn, kp, kd), ref, 3.0, n_samples=301)
    assert time.perf_counter() - t < 10.0
