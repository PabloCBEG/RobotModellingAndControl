"""Generic planner and generic programs: straight lines, honest errors, demo speeds."""

from __future__ import annotations

import numpy as np
import pytest
from robot_helpers import random_robot

from rmc.robot import Chain
from rmc.robot.motion import MotionError, RobotPlanner
from rmc.robot.templates import make_template, rrp_reference
from rmcsim.robotprogram import generic_examples, run_robot_program


def _scara():
    return make_template("scara")


def test_joint_move_reaches_target_with_zero_end_velocity():
    chain = Chain(_scara())
    pl = RobotPlanner(chain)
    q1 = np.array([0.3, 0.3, 0.1, 0.3][: chain.n])
    tl = pl.joint_move(np.zeros(chain.n), q1)
    assert np.allclose(tl.q[-1], q1, atol=1e-9)
    assert np.allclose(tl.qd[0], 0) and np.allclose(tl.qd[-1], 0, atol=1e-9)
    assert tl.meta["speed_basis"] in ("demo", "vmax", "mixed")


def test_linear_move_is_a_straight_line():
    chain = Chain(_scara())
    pl = RobotPlanner(chain)
    q0 = np.array([0.4, 0.8, 0.0, 0.0][: chain.n])
    p0 = chain.forward(q0)[:3, 3]
    tgt = p0 + np.array([0.05, -0.04, 0.0])
    tl = pl.linear_move(q0, tgt)
    d = tgt - p0
    rel = tl.p - p0
    t = rel @ d / (d @ d)
    perp = rel - np.outer(t, d)
    assert np.max(np.linalg.norm(perp, axis=1)) < 1e-6
    assert np.allclose(tl.p[-1], tgt, atol=1e-6)


def test_unreachable_target_is_rejected_not_clamped():
    chain = Chain(rrp_reference())
    with pytest.raises(MotionError) as e:
        RobotPlanner(chain).joint_move_to_point(np.zeros(chain.n), [50.0, 0.0, 0.0])
    assert e.value.category in ("limits", "no_convergence", "request")


def test_joint_target_outside_limits_is_rejected():
    robot = random_robot(3, 3, "R")
    chain = Chain(robot)
    with pytest.raises(MotionError) as e:
        RobotPlanner(chain).joint_move(np.zeros(chain.n), np.full(chain.n, 10.0))
    assert e.value.category == "limits"


def test_torque_only_with_complete_physical_data():
    chain = Chain(random_robot(5, 3, "R"))
    tl = RobotPlanner(chain).joint_move(np.zeros(3), np.full(3, 0.2), dynamics=True)
    assert tl.tau is None and tl.meta["tau_status"] == "no_disponible"
    dyn = Chain(random_robot(5, 3, "R", dynamic=True))
    tl2 = RobotPlanner(dyn).joint_move(np.zeros(3), np.full(3, 0.2), dynamics=True)
    assert tl2.tau is not None and np.isfinite(tl2.tau).all()


@pytest.mark.parametrize("key", ["rrp", "scara", "articulated", "cylindrical"])
def test_generic_examples_run_on_several_templates(key):
    robot = rrp_reference() if key == "rrp" else make_template(key)
    for ex in generic_examples():
        res = run_robot_program(ex["code"], robot, None)
        assert res["events"], ex["id"]
        assert res["events"][-1]["type"] == "end", (ex["id"], res["events"][-1])


def test_program_errors_are_reported_with_category():
    res = run_robot_program("arm.move_j([99.0] * arm.dof)", random_robot(3, 3, "R"), None)
    err = [e for e in res["events"] if e["type"] == "error"]
    assert err and err[0]["category"] == "limits"


def test_program_sandbox_blocks_imports_and_runaway_loops():
    res = run_robot_program("import os", rrp_reference(), None)
    assert any(e["type"] == "error" for e in res["events"])
    res = run_robot_program("while True:\n    pass", rrp_reference(), None)
    assert any(e["type"] == "error" for e in res["events"])


def test_dyn_is_an_honest_stub_without_physical_data():
    res = run_robot_program("dyn.gravity(arm.q)", make_template("scara"), None)
    assert any(e["type"] == "error" for e in res["events"])
