"""Generic kinematics: one engine, many robots, checked against independent references."""

from __future__ import annotations

import numpy as np
import pytest
from robot_helpers import random_robot  # noqa: I001

from rmc import ArmKinematics
from rmc.robot import Chain, make_template, rrp_reference
from rmc.robot.kinematics import rotation_error
from rmc.transforms import rot_z


# ------------------------------------------------------------------------ the original RRP is preserved
def test_rrp_reference_matches_rmc_forward_kinematics_and_jacobian():
    chain, kin = Chain(rrp_reference()), ArmKinematics()
    rng = np.random.default_rng(3)
    for q in rng.uniform([-3, -3, -0.9], [3, 3, 1.0], (60, 3)):
        assert np.allclose(chain.forward(q), kin.chain.end_transform(q), atol=1e-12)
        assert np.allclose(chain.jacobian(q), kin.chain.geometric_jacobian(q), atol=1e-12)
        assert np.allclose(chain.jacobian(q)[:3], kin.jacobian(q), atol=1e-12)


def test_rrp_reference_frames_match_dh_frames():
    """Link i of the generic model followed by its fixed A_i(0) equals DH frame i."""
    robot = rrp_reference()
    chain, kin = Chain(robot), ArmKinematics()
    q = np.array([0.4, -0.8, 0.3])
    dh = kin.chain.frames(q)  # B0..B3
    links = chain.link_frames(q)  # base, link1, link2, link3, tool
    assert np.allclose(links[0], np.eye(4))
    assert np.allclose(links[-1], dh[3], atol=1e-12)  # tool == frame 3
    assert np.allclose(chain.position(q), kin.position(q), atol=1e-12)


def test_rrp_singularity_agrees_with_rmc():
    chain, kin = Chain(rrp_reference()), ArmKinematics()
    q_sing = np.array([0.3, 0.2, -1.0])  # d = L3A + q3 = 0
    assert chain.singularity(q_sing)["singular"] and kin.singularity(q_sing)
    q_ok = np.array([0.3, 0.2, 0.4])
    assert not chain.singularity(q_ok)["singular"] and not kin.singularity(q_ok)
    # |det J| of the position block equals the repository's closed form
    assert abs(np.linalg.det(chain.jacobian(q_ok)[:3])) == pytest.approx(
        abs(kin.jacobian_determinant(q_ok))
    )


def test_rrp_numeric_ik_reaches_the_same_point_as_closed_form():
    chain, kin = Chain(rrp_reference()), ArmKinematics()
    p = kin.position(np.array([0.5, -0.4, 0.3]))
    res = chain.inverse(p, [0.0, 0.0, 0.0])
    assert res["status"] == "reachable"
    assert np.allclose(chain.position(res["solutions"][0]["q"]), p, atol=1e-5)


# ------------------------------------------------------------------------ closed-form references
def test_cartesian_is_translation():
    c = Chain(make_template("cartesian"))
    assert np.allclose(c.position([0.3, 0.5, 0.1]), [0.3, 0.5, 0.2 + 0.1 - 0.3])


def test_cylindrical_polar_formula():
    c = Chain(make_template("cylindrical", h=0.4))
    th, z, r = 0.7, 0.3, 0.5
    assert np.allclose(
        c.position([th, z, r]), [(r + 0.1) * np.cos(th), (r + 0.1) * np.sin(th), 0.4 + z]
    )


def test_spherical_polar_formula():
    c = Chain(make_template("spherical", h=0.4))
    th, ph, r = 0.6, 0.5, 0.4
    rr = r + 0.1
    assert np.allclose(
        c.position([th, ph, r]),
        [rr * np.cos(ph) * np.cos(th), rr * np.cos(ph) * np.sin(th), 0.4 + rr * np.sin(ph)],
    )


def test_scara_formula_and_tool_rotation():
    a1, a2, h = 0.4, 0.3, 0.5
    c = Chain(make_template("scara", a1=a1, a2=a2, h=h))
    q1, q2, q3, q4 = 0.5, -0.9, 0.1, 0.4
    T = c.forward([q1, q2, q3, q4])
    assert np.allclose(
        T[:3, 3],
        [
            a1 * np.cos(q1) + a2 * np.cos(q1 + q2),
            a1 * np.sin(q1) + a2 * np.sin(q1 + q2),
            h - q3 - 0.25 - 0.05,
        ],
    )
    assert np.allclose(T[:3, :3], rot_z(q1 + q2 + q4), atol=1e-12)


def test_articulated_formula():
    a2, a3, h = 0.5, 0.4, 0.4
    c = Chain(make_template("articulated", a2=a2, a3=a3, h=h))
    q1, q2, q3 = 0.3, 0.6, -0.5
    reach = a2 * np.cos(q2) + a3 * np.cos(q2 + q3)
    assert np.allclose(
        c.position([q1, q2, q3]),
        [reach * np.cos(q1), reach * np.sin(q1), h + a2 * np.sin(q2) + a3 * np.sin(q2 + q3)],
    )


def test_helical_joint_couples_rotation_and_translation():
    r = make_template("empty")
    from rmc.robot import ops

    r = ops.add_joint(r, "H", pitch=0.01, jid="screw")
    c = Chain(r)
    T = c.forward([2.0])
    assert np.allclose(T[:3, 3], [0, 0, 0.02]) and np.allclose(T[:3, :3], rot_z(2.0))
    assert np.allclose(c.jacobian([2.0])[:, 0], [0, 0, 0.01, 0, 0, 1])


# ------------------------------------------------------------------------ properties on random robots
@pytest.mark.parametrize("seed", range(12))
def test_jacobian_matches_finite_differences_on_random_robots(seed):
    robot = random_robot(seed)
    c = Chain(robot)
    rng = np.random.default_rng(seed)
    q = rng.uniform(-1.5, 1.5, c.n)
    J = c.jacobian(q)
    h = 1e-6
    T0 = c.forward(q)
    for k in range(c.n):
        dq = np.zeros(c.n)
        dq[k] = h
        Tp, Tm = c.forward(q + dq), c.forward(q - dq)
        v = (Tp[:3, 3] - Tm[:3, 3]) / (2 * h)
        w = rotation_error(Tp[:3, :3], Tm[:3, :3]) / (2 * h)
        assert np.allclose(J[:3, k], v, atol=1e-6), (seed, k)
        assert np.allclose(J[3:, k], w, atol=1e-6), (seed, k)
    assert np.allclose(T0[:3, :3] @ T0[:3, :3].T, np.eye(3), atol=1e-12)


@pytest.mark.parametrize("seed", range(6))
def test_numeric_ik_recovers_reachable_targets(seed):
    robot = random_robot(seed, n=6, types="RR")
    c = Chain(robot)
    q_true = np.random.default_rng(seed).uniform(-1.2, 1.2, c.n)
    target = c.position(q_true)
    res = c.inverse(target, np.zeros(c.n), restarts=12)
    assert res["status"] == "reachable"
    assert np.linalg.norm(c.position(res["solutions"][0]["q"]) - target) < 1e-5


def test_ik_pose_task_with_orientation():
    c = Chain(make_template("articulated", wrist=True))
    q_true = np.array([0.3, 0.5, -0.8, 0.4, 0.6, -0.2])
    T = c.forward(q_true)
    res = c.inverse_numeric(T[:3, 3], q_true + 0.2, target_rotation=T[:3, :3])
    assert res["converged"] and res["orientation_error"] < 1e-4


def test_ik_status_vocabulary():
    c = Chain(make_template("planar2r", a1=0.5, a2=0.4))
    assert (
        c.inverse([2.0, 0, 0.2])["status"] == "no_convergence"
    )  # out of reach (not a proof: see note)
    limited = make_template("planar2r")
    limited.joints[0].lower, limited.joints[0].upper = -0.1, 0.1
    res = Chain(limited).inverse([0.0, 0.7, 0.2])  # needs q1 ≈ π/2, outside ±0.1
    assert res["status"] == "limits" and res["outside_limits"] and not res["solutions"]


def test_singularities_of_planar_2r():
    c = Chain(make_template("planar2r"))
    for q2, expected in ((0.0, True), (np.pi, True), (1.0, False)):
        s = c.singularity([0.4, q2])
        assert s["singular"] is expected
    assert c.singularity([0.0, 1.0])["rank"] == 2


def test_violations_use_defined_limits_only():
    r = make_template("planar2r")
    r.joints[1].lower = r.joints[1].upper = None
    c = Chain(r)
    assert c.violations([0.0, 50.0]) == []  # unknown limit: no violation can be claimed
    assert [v["joint"] for v in c.violations([5.0, 0.0])] == ["q1"]


def test_workspace_needs_defined_prismatic_limits_and_reports_assumptions():
    r = make_template("cylindrical")
    r.joints[2].upper = None
    with pytest.raises(ValueError, match="prismática"):
        Chain(r).sample_workspace(100)
    r2 = make_template("planar2r")
    r2.joints[0].lower = r2.joints[0].upper = None
    ws = Chain(r2).sample_workspace(500)
    assert ws["assumed_sampling"] == ["q1"] and ws["max_radius"] <= np.hypot(0.9, 0.2) + 1e-9


def test_workspace_of_planar_2r_is_an_annulus():
    ws = Chain(make_template("planar2r", a1=0.5, a2=0.4)).sample_workspace(4000)
    r = np.linalg.norm(np.array(ws["points"])[:, :2], axis=1)
    assert r.max() <= 0.9 + 1e-9 and r.min() >= 0.1 - 1e-9
