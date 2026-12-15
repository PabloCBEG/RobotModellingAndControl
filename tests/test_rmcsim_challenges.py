"""Every challenge is solvable, rejects empty attempts and never reveals its solution."""

from __future__ import annotations

import json

import numpy as np

from rmc import ArmDynamics, ArmKinematics
from rmcsim import challenges as ch
from rmcsim.config import SimConfig
from rmcsim.program import run_program

kin, cfg = ArmKinematics(), SimConfig()
HOME = kin.position(np.zeros(3))


def trace_of(code):
    res = run_program(code, kin, ArmDynamics(), cfg)
    assert res["ok"], res["events"][-2:]
    p = [pt for e in res["events"] if e["type"] == "motion" for pt in e["p"]]
    marks = [{"label": e["label"], "p": e["p"]} for e in res["events"] if e["type"] == "mark"]
    return {"q": res["final_q"], "trace": p, "marks": marks}


def test_catalog_has_ten_challenges_with_progressive_hints_and_no_solutions():
    cat = ch.public_catalog(kin)
    assert [c["id"] for c in cat] == list(range(1, 11))
    for c in cat:
        for key in ("title", "goal", "instructions", "success", "hints", "level"):
            assert c[key]
        assert len(c["hints"]) == 3
    text = json.dumps(cat)
    for q in (
        ch.Q_HIDDEN_PLACE,
        *ch.WAYPOINTS_SEQ.values(),
    ):  # (the q of challenge 4 is part of its statement)
        assert str(list(q)) not in text  # hidden joint vectors never leave the server
    assert (
        str(kin.position(ch.Q_HIDDEN_FKIK).round(4).tolist()) not in text
    )  # nor the FK answer of 4


def test_empty_state_fails_everything():
    for cid in range(1, 11):
        r = ch.check_challenge(
            cid, {"q": [0, 0, 0], "q_min": [0, 0, 0], "q_max": [0, 0, 0]}, kin, cfg
        )
        assert not r["passed"], cid


def test_challenges_1_to_4_solvable():
    q_end = [0.9, 0.7, 0.4]
    st = {"q": q_end, "q_min": [0, 0, 0], "q_max": q_end, "answers": {"types": ["R", "R", "P"]}}
    assert ch.check_challenge(1, st, kin, cfg)["passed"]
    st["answers"]["types"] = ["R", "P", "R"]
    assert not ch.check_challenge(1, st, kin, cfg)["passed"]
    assert ch.check_challenge(
        2, {"q": q_end, "q_min": [-0.1, -0.1, -0.1], "q_max": [0.6, 0.6, 0.3]}, kin, cfg
    )["passed"]
    assert ch.check_challenge(3, {"q": list(ch.Q_HIDDEN_PLACE)}, kin, cfg)["passed"]
    assert not ch.check_challenge(3, {"q": [0, 0, 0]}, kin, cfg)["passed"]
    p = kin.position(ch.Q_HIDDEN_FKIK).tolist()
    n = int(kin.inverse(p).shape[0])
    assert ch.check_challenge(4, {"answers": {"position": p, "n_solutions": n}}, kin, cfg)["passed"]
    assert not ch.check_challenge(4, {"answers": {"position": p, "n_solutions": n + 1}}, kin, cfg)[
        "passed"
    ]


def test_programming_challenges_solvable_by_real_programs():
    st = trace_of(
        "h = arm.position()\narm.move_to(h + np.array([0.2, 0.0, -0.1]))\narm.mark('A')\n"
        "arm.move_to(h + np.array([0.0, 0.2, 0.0]))\narm.mark('B')\narm.home()"
    )
    assert ch.check_challenge(5, st, kin, cfg)["passed"]
    wrong = trace_of("arm.move_j([0.2, 0, 0])\narm.mark('A')")
    assert not ch.check_challenge(5, wrong, kin, cfg)["passed"]

    circle = (
        "c = np.array([-1.3, -1.3, 2.0])\npts = [c + 0.3*np.array([math.cos(2*math.pi*k/36), "
        "math.sin(2*math.pi*k/36), 0.0]) for k in range(37)]\narm.move_to(pts[0])\narm.move_path(pts[1:], linear=True)"
    )
    assert ch.check_challenge(6, trace_of(circle), kin, cfg)["passed"]
    assert not ch.check_challenge(6, trace_of("arm.move_j([0.5, 0, 0])"), kin, cfg)["passed"]

    pts = [kin.position(q).tolist() for q in ch.WAYPOINTS_SEQ.values()]
    ordered = "\n".join(f"arm.move_to({p})\narm.mark('P{i + 1}')" for i, p in enumerate(pts))
    assert ch.check_challenge(7, trace_of(ordered), kin, cfg)["passed"]
    reverse = "\n".join(f"arm.move_to({p})" for p in reversed(pts))
    assert not ch.check_challenge(7, trace_of(reverse), kin, cfg)["passed"]
    # 10: any order, but short; the nearest-neighbour tour with straight lines
    best = _best_tour(pts)
    prog = "\n".join(f"arm.move_l({p})" for p in best)
    assert ch.check_challenge(10, trace_of(prog), kin, cfg)["passed"]
    sloppy = "\n".join(f"arm.move_to({p})\narm.home()" for p in pts)
    assert not ch.check_challenge(10, trace_of(sloppy), kin, cfg)["passed"]


def _best_tour(pts):
    import itertools

    pts = [np.array(p) for p in pts]
    best = min(
        itertools.permutations(range(4)),
        key=lambda perm: sum(
            np.linalg.norm(b - a)
            for a, b in zip([HOME, *[pts[i] for i in perm]], [pts[i] for i in perm], strict=False)
        ),
    )
    return [pts[i].tolist() for i in best]


def test_inspection_challenges_8_and_9():
    good = [[0, -0.2, 1.0], [0, 0.4, 1.0], [5, 5, 5]]
    assert ch.check_challenge(8, {"answers": {"points": good}}, kin, cfg)["passed"]
    assert not ch.check_challenge(8, {"answers": {"points": [*good[:2], [-1, -1, 2]]}}, kin, cfg)[
        "passed"
    ]
    assert not ch.check_challenge(
        8, {"answers": {"points": [good[0], good[0], good[2]]}}, kin, cfg
    )["passed"]
    q_d = [0.2, 0.3, -1.0]  # d = 0
    q_w = [
        0.2,
        np.arctan2(1.0, 1.0 * 1.0) * 0 + np.arctan(1.0 / 1.0),
        0.0,
    ]  # w = L2 cos q2 - d sin q2 = 0 at tan q2 = L2/d
    assert abs(kin.jacobian_determinant(q_w)) < 1e-12
    assert ch.check_challenge(9, {"answers": {"configs": [q_d, q_w]}}, kin, cfg)["passed"]
    assert not ch.check_challenge(9, {"answers": {"configs": [q_d, q_d]}}, kin, cfg)["passed"]
    assert not ch.check_challenge(9, {"answers": {"configs": [q_d, [0, 0, 0]]}}, kin, cfg)["passed"]
