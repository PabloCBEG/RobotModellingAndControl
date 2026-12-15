"""Student-program runner: API, tracing, error categories, resource limits, examples."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from rmc import ArmDynamics, ArmKinematics
from rmcsim.config import SimConfig
from rmcsim.program import run_program

kin, dyn, cfg = ArmKinematics(), ArmDynamics(), SimConfig()
EXAMPLES = sorted((Path(__file__).parents[1] / "src" / "rmcsim" / "examples").glob("*.py"))


def run(code, q0=None):
    return run_program(code, kin, dyn, cfg, q0)


def kinds(res, t):
    return [e for e in res["events"] if e["type"] == t]


@pytest.mark.parametrize("path", EXAMPLES, ids=lambda p: p.stem)
def test_all_shipped_examples_run_without_errors(path):
    res = run(path.read_text(encoding="utf-8"))
    assert res["ok"], kinds(res, "error")
    assert path.read_text().splitlines()[0].startswith("# ")  # title line used by the UI


def test_motion_events_are_forward_kinematics_of_their_joint_samples():
    res = run(
        "arm.move_j([0.4, -0.3, 0.2])\narm.move_l(arm.position() + np.array([0.1, 0.0, -0.05]))"
    )
    motions = kinds(res, "motion")
    assert len(motions) == 2
    for m in motions:
        assert np.allclose(kin.position(np.array(m["q"])), m["p"], atol=2e-5)  # 5-decimal rounding
    assert np.allclose(res["final_q"], motions[-1]["q"][-1], atol=1e-5)
    # motions are contiguous: each starts where the previous one ended
    assert np.allclose(motions[1]["q"][0], motions[0]["q"][-1], atol=1e-5)


def test_line_events_carry_line_numbers_and_variables():
    res = run("a = 1\nb = a + 1\narm.move_j([0.1, 0, 0])\nc = b * 3\n")
    lines = kinds(res, "line")
    assert [e["line"] for e in lines] == [1, 2, 3, 4]
    assert lines[2]["vars"] == {"a": 1, "b": 2}
    assert kinds(res, "end")[0]["vars"]["c"] == 6
    motion = kinds(res, "motion")[0]
    assert motion["line"] == 3  # the motion is attributed to the instruction that caused it


def test_error_categories_and_lines():
    r = run("arm.move_j([0, 0, 0.1])\narm.move_to([0.0, -0.2, 1.0])\n")
    e = kinds(r, "error")[0]
    assert (e["category"], e["line"]) == ("unreachable", 2) and not r["ok"]
    r = run("arm.move_j([0, 0, 1.5])")
    e = kinds(r, "error")[0]
    assert e["category"] == "limits" and e["violations"][0]["joint"] == "q3"
    r = run("arm.move_to([5, 5, 5])")
    assert kinds(r, "error")[0]["category"] == "limits"
    r = run("x = 1 / 0")
    assert kinds(r, "error")[0]["category"] == "python"
    r = run("def f(:\n  pass")
    e = kinds(r, "error")[0]
    assert e["category"] == "syntax" and e["line"] == 1


def test_student_can_catch_target_errors():
    r = run(
        "try:\n    arm.move_to([0.0, -0.2, 1.0])\nexcept TargetError as e:\n    print(e.category)\n"
    )
    assert r["ok"] and kinds(r, "print")[0]["text"] == "unreachable"


def test_state_is_not_changed_by_a_failed_move():
    r = run(
        "arm.move_j([0.3, 0.2, 0.1])\ntry:\n    arm.move_j([0, 0, 9])\nexcept TargetError:\n    pass\nprint(arm.q)"
    )
    assert np.allclose(r["final_q"], [0.3, 0.2, 0.1])


def test_resource_limits_stop_runaway_programs():
    r = run("x = 0\nwhile True:\n    x += 1\n")
    e = kinds(r, "error")[0]
    assert e["category"] == "limit" and not r["ok"]


def test_imports_are_restricted():
    assert run("import math\nfrom rmc import ArmKinematics\nk = ArmKinematics()")["ok"]
    for bad in (
        "import os",
        "import subprocess",
        "from sys import exit",
        "__import__('os')",
        "open('/etc/passwd')",
    ):
        r = run(bad)
        assert not r["ok"], bad


def test_program_uses_the_original_rmc_objects():
    r = run(
        "sols = kin.inverse(np.array([-1.15, -1.15, 2.15]))\nprint(len(sols))\nprint(round(float(kin.jacobian_determinant([0,0,0])), 6))"
    )
    assert [e["text"] for e in kinds(r, "print")] == [
        "4",
        str(round(float(kin.jacobian_determinant([0, 0, 0])), 6)),
    ]


def test_marks_and_checks():
    r = run(
        "arm.move_j([0.3, 0, 0])\narm.mark('A')\nprint(arm.check([5, 5, 5]), arm.check([-1, -1, 2]))"
    )
    m = kinds(r, "mark")[0]
    assert m["label"] == "A" and np.allclose(m["p"], kin.position([0.3, 0, 0]), atol=1e-6)
    assert kinds(r, "print")[0]["text"] == "limits reachable"


def test_set_speed_and_dynamic_mode():
    fast = run("arm.set_speed(1.0)\narm.move_j([0.6, 0, 0])")
    slow = run("arm.set_speed(0.5)\narm.move_j([0.6, 0, 0])")
    assert slow["total_time"] == pytest.approx(2 * fast["total_time"], rel=1e-9)
    dyn_run = run("arm.set_mode('dynamic')\narm.move_j([0.6, 0, 0])")
    assert "tau" in kinds(dyn_run, "motion")[0]
