"""Planning, hardware abstraction and the link with the original rmc code."""

from __future__ import annotations

import numpy as np
import pytest

from rmc import ArmDynamics, ArmKinematics
from rmc.trajectory import JointQuintic
from rmcsim.config import SimConfig
from rmcsim.hal import Arm, JointLimitError, VirtualDriver
from rmcsim.motion import MotionPlanner
from rmcsim.targets import LIMITS, SINGULAR, UNREACHABLE, TargetError


@pytest.fixture(scope="module")
def parts():
    return ArmKinematics(), ArmDynamics(), SimConfig()


def test_joint_move_is_the_repository_quintic(parts):
    kin, dyn, cfg = parts
    pl = MotionPlanner(kin, dyn, cfg)
    q0, q1 = np.zeros(3), np.array([0.5, -0.4, 0.3])
    tl = pl.joint_move(q0, q1)
    ref = JointQuintic(q0, q1, tl.duration)
    for t, q, qd, qdd in zip(tl.t[::7], tl.q[::7], tl.qd[::7], tl.qdd[::7], strict=True):
        rq, rqd, rqdd = ref.sample(float(t))
        assert np.allclose([q, qd, qdd], [rq, rqd, rqdd], atol=1e-12)
    assert np.allclose(tl.q[0], q0) and np.allclose(tl.q[-1], q1)
    assert np.allclose(tl.qd[0], 0) and np.allclose(tl.qd[-1], 0, atol=1e-12)


def test_speed_limits_are_respected_and_one_joint_saturates(parts):
    kin, dyn, cfg = parts
    pl = MotionPlanner(kin, dyn, cfg)
    tl = pl.joint_move(np.zeros(3), [0.8, 0.5, 0.2], speed=1.0)
    ratio = np.max(np.abs(tl.qd), axis=0) / np.array(cfg.vmax)
    assert ratio.max() == pytest.approx(1.0, rel=2e-3) and (ratio <= 1 + 1e-9).all()
    slow = pl.joint_move(np.zeros(3), [0.8, 0.5, 0.2], speed=0.25)
    assert slow.duration == pytest.approx(4 * tl.duration, rel=1e-9)


def test_timeline_positions_are_forward_kinematics_of_q(parts):
    kin, dyn, cfg = parts
    tl = MotionPlanner(kin, dyn, cfg).joint_move(np.zeros(3), [0.3, 0.9, -0.5])
    assert np.allclose(tl.p, kin.position(tl.q), atol=1e-14)


def test_linear_move_is_straight_and_ends_on_target(parts):
    kin, dyn, cfg = parts
    q0 = np.array([0.2, 0.1, 0.1])
    p0, p1 = kin.position(q0), kin.position(q0) + [0.15, -0.1, 0.1]
    tl = MotionPlanner(kin, dyn, cfg).linear_move(q0, p1)
    assert np.allclose(tl.p[0], p0) and np.allclose(tl.p[-1], p1, atol=1e-12)
    d = (p1 - p0) / np.linalg.norm(p1 - p0)
    dev = [np.linalg.norm((x - p0) - ((x - p0) @ d) * d) for x in tl.p]
    assert max(dev) < 1e-9
    assert (np.max(np.abs(tl.qd), axis=0) <= np.array(cfg.vmax) * (1 + 1e-6)).all()
    # joint speeds consistent with q̇ = J⁻¹ ṗ  (J q̇ must be tangent to the line)
    mid = len(tl.t) // 2
    v = kin.jacobian(tl.q[mid]) @ tl.qd[mid]
    assert abs(abs(v @ d) - np.linalg.norm(v)) < 1e-6


def test_joint_interpolation_is_not_a_straight_line_in_cartesian_space(parts):
    kin, dyn, cfg = parts
    tl = MotionPlanner(kin, dyn, cfg).joint_move(np.zeros(3), [1.2, -1.0, 0.0])
    p0, p1 = tl.p[0], tl.p[-1]
    d = (p1 - p0) / np.linalg.norm(p1 - p0)
    assert max(np.linalg.norm((x - p0) - ((x - p0) @ d) * d) for x in tl.p) > 0.05


def test_targets_outside_limits_are_refused_not_clamped(parts):
    kin, dyn, cfg = parts
    pl = MotionPlanner(kin, dyn, cfg)
    with pytest.raises(TargetError) as e:
        pl.joint_move(np.zeros(3), [0, 0, 1.5])
    assert e.value.category == LIMITS and e.value.info["violations"][0]["joint"] == "q3"


def test_unreachable_and_singular_lines_are_diagnosed(parts):
    kin, dyn, cfg = parts
    pl = MotionPlanner(kin, dyn, cfg)
    with pytest.raises(TargetError) as e:
        pl.linear_move(np.zeros(3), [0.0, -0.2, 1.0])  # inside the forbidden cylinder
    assert e.value.category == UNREACHABLE
    # a line that leaves the workspace half-way: both ends reachable, middle inside the cylinder
    a, b = kin.position([0.0, 0.0, 0.0]), kin.position([np.pi, 0.0, 0.0])
    with pytest.raises(TargetError) as e2:
        pl.linear_move(np.zeros(3), b)
    assert e2.value.category in (UNREACHABLE, SINGULAR, LIMITS)
    assert a is not None


def test_plan_violating_limits_midway_is_rejected(parts):
    kin, dyn, _ = parts
    cfg = SimConfig().updated({"joints": [{"lower": -0.2, "upper": 0.2}, {}, {}]})
    pl = MotionPlanner(kin, dyn, cfg)
    q0 = np.zeros(3)
    p1 = kin.position([0.0, 0.0, 0.0]) + [0.0, -0.6, 0.0]
    with pytest.raises(TargetError) as e:
        pl.linear_move(q0, p1)
    assert e.value.category == LIMITS


def test_dynamic_mode_follows_the_kinematic_reference_and_reports_torques(parts):
    kin, dyn, cfg = parts
    pl = MotionPlanner(kin, dyn, cfg)
    kinematic = pl.joint_move(np.zeros(3), [0.6, -0.4, 0.3])
    dynamic = pl.joint_move(np.zeros(3), [0.6, -0.4, 0.3], mode="dynamic")
    assert np.allclose(dynamic.q, kinematic.q, atol=1e-6)  # computed torque, perfect model
    sample = len(dynamic.t) // 3
    expected = dyn.inverse_dynamics(
        kinematic.q[sample], kinematic.qd[sample], kinematic.qdd[sample]
    )
    assert np.allclose(dynamic.tau[sample], expected, rtol=1e-3, atol=1e-2)


def test_arm_executes_timelines_through_the_driver(parts):
    kin, dyn, cfg = parts
    arm = Arm(kin, dyn, cfg, VirtualDriver(cfg))
    arm.move_joints([0.3, 0.2, 0.1])
    p = arm.kin.position(arm.q) + [0.05, 0.0, 0.05]
    arm.move_linear(p)
    assert np.allclose(kin.position(arm.q), p, atol=1e-9)
    assert np.allclose(arm.driver.read_velocities(), 0, atol=1e-9)


def test_virtual_driver_enforces_limits(parts):
    _, _, cfg = parts
    d = VirtualDriver(cfg)
    with pytest.raises(JointLimitError):
        d.write_setpoint(np.array([0, 0, 5.0]), np.zeros(3), 0.0)


def test_config_validation_and_override():
    cfg = SimConfig().updated({"joints": [{"lower": -1.0, "upper": 1.0, "vmax": 2.0}]})
    assert cfg.lower[0] == -1.0 and cfg.vmax[0] == 2.0 and cfg.joints[0].provisional
    with pytest.raises(ValueError):
        SimConfig().updated({"joints": [{"lower": 1.0, "upper": -1.0}]})
    with pytest.raises(ValueError):
        SimConfig().updated({"joints": [{"lower": 0.5, "upper": 1.0}]})  # HOME must stay inside
