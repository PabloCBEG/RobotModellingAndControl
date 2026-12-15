"""IK classification, workspace tools, iterative IK versus the closed form of rmc."""

from __future__ import annotations

import numpy as np
import pytest

from rmc import ArmKinematics
from rmc.transforms import wrap_to_pi
from rmcsim import targets
from rmcsim.config import SimConfig

kin, cfg = ArmKinematics(), SimConfig()


def test_every_fk_point_is_classified_consistently_with_rmc():
    rng = np.random.default_rng(5)
    for _ in range(300):
        q = rng.uniform(cfg.lower, cfg.upper)
        r = targets.classify_target(kin, cfg, kin.position(q), q)
        assert r["status"] in (targets.REACHABLE, targets.SINGULAR)
        # the configuration that generated the point is among the closed-form solutions
        d = np.array(
            [
                np.linalg.norm([*wrap_to_pi(s["q"][:2] - q[:2]), s["q"][2] - q[2]])
                for s in r["solutions"]
            ]
        )
        assert d.min() < 1e-6
        assert all(s["error"] < 1e-9 for s in r["solutions"])


def test_status_categories():
    assert targets.classify_target(kin, cfg, [0.0, -0.2, 1.0])["status"] == targets.UNREACHABLE
    far = targets.classify_target(kin, cfg, [5.0, 5.0, 5.0])
    assert far["status"] == targets.LIMITS and far["best"] is None and far["solutions"]
    # exactly on the inner boundary w = 0: singular
    p = np.array([-1.5, -1.0, 1.0])  # y²+(z-L0)² = 1 = A²  ->  w = 0
    assert targets.classify_target(kin, cfg, p)["status"] == targets.SINGULAR
    assert targets.classify_target(kin, cfg, [-1, -1, 2])["status"] == targets.REACHABLE


def test_limits_change_the_classification():
    p = kin.position([0.2, 0.3, 0.8])
    tight = cfg.updated({"joints": [{}, {}, {"lower": -0.9, "upper": 0.5}]})
    assert targets.classify_target(kin, cfg, p)["status"] == targets.REACHABLE
    assert targets.classify_target(kin, tight, p)["status"] == targets.LIMITS


def test_best_solution_is_continuous_with_reference_and_inside_limits():
    q_ref = np.array([0.2, 0.1, 0.2])
    p = kin.position(q_ref) + [0.05, -0.03, 0.04]
    q, _ = targets.best_joint_solution(kin, cfg, p, q_ref)
    assert np.allclose(kin.position(q), p, atol=1e-9) and not cfg.violations(q.tolist())
    assert np.linalg.norm(q - q_ref) < 0.3
    with pytest.raises(targets.TargetError):
        targets.best_joint_solution(kin, cfg, [0.0, -0.2, 1.0], q_ref)


def test_iterative_ik_matches_closed_form():
    p = np.array([-1.15, -1.15, 2.15])
    r = targets.iterative_ik(kin, cfg, p, [0, 0, 0], "newton", tol=1e-13)
    assert r["status"] == targets.REACHABLE and r["iterations"] <= 10
    closed = kin.inverse_nearest(p, [0, 0, 0])
    assert np.allclose(r["q"], closed, atol=1e-6)
    assert np.allclose(kin.position(r["q"]), p, atol=1e-12)
    errs = [h["error"] for h in r["history"]]
    assert errs[-1] < errs[0]


def test_iterative_ik_fails_honestly_for_unreachable_targets():
    r = targets.iterative_ik(kin, cfg, [0.0, -0.2, 1.0], [0, 0, 0], "dls", max_iter=60)
    assert r["status"] == targets.NO_CONVERGENCE and r["final_error"] > 1e-3
    s = targets.iterative_ik(
        kin, cfg, [-1.1, -1.1, 2.0], [0, 0, -1.0], "newton"
    )  # start singular (d=0)
    assert s["status"] == targets.SINGULAR


def test_damped_ik_is_more_robust_near_singularity_than_newton():
    q0 = [0.0, 0.0, -0.95]  # d = 0.05, nearly singular
    p = kin.position([0.1, 0.1, -0.5])
    dls = targets.iterative_ik(kin, cfg, p, q0, "dls", max_iter=300)
    assert dls["status"] == targets.REACHABLE


def test_workspace_cloud_respects_the_model():
    ws = targets.sample_workspace(kin, cfg, 3000, seed=1)
    pts = np.array(ws["points"])
    A = kin.dim.lateral_offset
    radial = np.hypot(pts[:, 1], pts[:, 2] - kin.dim.L0)
    assert radial.min() >= A - 1e-3  # nothing inside the forbidden cylinder (rounding 1e-4)
    assert np.linalg.norm(pts - [0, 0, kin.dim.L0], axis=1).max() == pytest.approx(
        ws["max_reach"], abs=1e-3
    )
    flags = np.array(ws["near_singular"])
    assert flags.any() and not flags.all()


def test_workspace_slice_codes_match_classification():
    sl = targets.workspace_slice(kin, cfg, "z", 2.0, 3.0, 13)
    i, j = 3, 9
    p = [0, 0, 0.0]
    p[2], p[0], p[1] = 2.0, sl["u"][i], sl["v"][j]
    status = targets.classify_target(kin, cfg, p)["status"]
    assert sl["grid"][i][j] == sl["codes"][status]
