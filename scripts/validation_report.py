"""Reproduce the quantitative results quoted in docs/VALIDATION.md.

Run from the repository root:  python scripts/validation_report.py
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tests"))

import legacy_matlab as legacy  # noqa: E402
from rmc import ArmDynamics, ArmKinematics, default_parameters  # noqa: E402
from rmc.kinematics import joint_distance, sample_configurations  # noqa: E402
from rmc.studies import circle_study, control_study  # noqa: E402
from rmc.symbolic import lagrange_model  # noqa: E402


def section(title: str) -> None:
    print(f"\n## {title}\n")


def ik_comparison(kin: ArmKinematics, n: int = 20000) -> None:
    section(f"Inverse kinematics on {n} random reachable targets")
    rng = np.random.default_rng(0)
    qs = sample_configurations(n, rng)
    new_err, new_found, leg_err, leg_found, leg_nan = [], 0, [], 0, 0
    for q in qs:
        p = kin.position(q)
        sols = kin.inverse(p)
        new_err.append(np.abs(kin.position(sols) - p).max())
        new_found += np.min(np.linalg.norm(joint_distance(sols, q), axis=1)) < 1e-8
        Q = legacy.ik(p).T
        finite = np.all(np.isfinite(Q), axis=1)
        leg_nan += int(not finite.all())
        errs = np.abs(kin.position(Q[finite]) - p).max(axis=1) if finite.any() else np.array([np.inf])
        leg_err.append(errs.max())
        leg_found += bool(finite.any()) and np.min(
            np.linalg.norm(joint_distance(Q[finite], q), axis=1)) < 1e-6
    new_err, leg_err = np.array(new_err), np.array(leg_err)
    print("| metric | legacy MATLAB IK (ported) | new closed form |")
    print("|---|---|---|")
    print(f"| max FK(IK(p)) - p over all returned solutions [m] | {leg_err.max():.3g} "
          f"| {new_err.max():.3g} |")
    print(f"| targets where some returned solution is wrong (> 1e-6 m) | "
          f"{np.mean(leg_err > 1e-6):.1%} | {np.mean(new_err > 1e-6):.1%} |")
    print(f"| targets with NaN in the output | {leg_nan / n:.1%} | 0.0% |")
    print(f"| generating configuration recovered | {leg_found / n:.1%} | {new_found / n:.1%} |")


def ik_edge_cases(kin: ArmKinematics, n: int = 500) -> None:
    section("Inverse kinematics edge cases")
    rng = np.random.default_rng(3)
    print("| case | legacy: max FK error of finite solutions / share with NaN | new |")
    print("|---|---|---|")
    for eps in (1e-3, 1e-6, 1e-9, 0.0):
        leg, nan, new = [], 0, []
        for _ in range(n):
            p = np.array([rng.uniform(-2, 2), rng.choice([-1, 1]) * rng.uniform(1.5, 2.5),
                          kin.dim.L0 + eps * rng.choice([-1, 1])])
            Q = legacy.ik(p).T
            fin = np.all(np.isfinite(Q), axis=1)
            nan += int(not fin.all())
            if fin.any():
                leg.append(np.abs(kin.position(Q[fin]) - p).max())
            new.append(np.abs(kin.position(kin.inverse(p)) - p).max())
        print(f"| \\|z - L0\\| = {eps:g} m | {max(leg) if leg else float('nan'):.2g} m / "
              f"{nan / n:.0%} | {max(new):.2g} m / 0% |")
    # unreachable targets: inside the cylinder of radius A around the joint-1 axis
    wrong = 0
    for _ in range(n):
        r = rng.uniform(0.0, 0.95) * kin.dim.lateral_offset
        a = rng.uniform(-np.pi, np.pi)
        p = np.array([rng.uniform(-2, 2), r * np.cos(a), kin.dim.L0 + r * np.sin(a)])
        assert kin.inverse(p).shape[0] == 0
        Q = legacy.ik(p).T
        fin = np.all(np.isfinite(Q), axis=1)
        wrong += bool(fin.any())
    print(f"| unreachable target (inside radius A) | finite, wrong 'solutions' returned for "
          f"{wrong / n:.0%} of targets | empty result (0 solutions) |")


def dynamics_comparison(dyn: ArmDynamics) -> None:
    section("Dynamics cross-checks (500 random states)")
    lm = lagrange_model(dyn.params)
    Ma, Va, Ga = legacy.dynamic_model()
    rng = np.random.default_rng(1)
    dM = dG = dC = lM = lV = 0.0
    lG = []
    for q in sample_configurations(500, rng):
        qd = rng.uniform(-2, 2, 3)
        dM = max(dM, np.abs(dyn.mass_matrix(q) - lm.mass_matrix(q)).max())
        dG = max(dG, np.abs(dyn.gravity_torque(q) - lm.gravity(q)).max())
        dC = max(dC, np.abs(dyn.coriolis_torque(q, qd) - lm.coriolis(q, qd) @ qd).max())
        M = dyn.actuated_mass_matrix(q)
        lM = max(lM, np.abs(Ma(q) - M).max() / np.abs(M).max())
        V = dyn.coriolis_torque(q, qd) + dyn.friction_torque(qd)
        lV = max(lV, np.abs(Va(q, qd) - V).max() / max(1.0, np.abs(V).max()))
        lG.append(np.abs(Ga(q) - dyn.gravity_torque(q)).max())
    print("| comparison | max abs difference |")
    print("|---|---|")
    print(f"| RNEA vs Lagrange, M(q) [kg m², kg m, kg] | {dM:.2e} |")
    print(f"| RNEA vs Lagrange, g(q) [N m / N] | {dG:.2e} |")
    print(f"| RNEA vs Lagrange, C(q,q̇)q̇ [N m / N] | {dC:.2e} |")
    print(f"| new vs legacy Ma (relative to max entry) | {lM:.2e} |")
    print(f"| new vs legacy Va (relative) | {lV:.2e} |")
    print(f"| new vs legacy Ga [N m / N] | median {np.median(lG):.0f}, max {np.max(lG):.0f} |")


def performance(dyn: ArmDynamics, kin: ArmKinematics) -> None:
    section("Timing (single core, this machine)")
    q, qd, tau = np.array([0.1, 0.2, 0.3]), np.array([0.3, 0.2, 0.1]), np.ones(3)

    def per_call(f, n=2000):
        f()
        t = time.perf_counter()
        for _ in range(n):
            f()
        return (time.perf_counter() - t) / n * 1e6

    print("| operation | time per call [µs] |")
    print("|---|---|")
    print(f"| forward dynamics (M, bias, solve) | {per_call(lambda: dyn.forward_dynamics(q, qd, tau)):.0f} |")
    print(f"| inverse dynamics (RNEA) | {per_call(lambda: dyn.inverse_dynamics(q, qd, qd)):.0f} |")
    p = kin.position(q)
    print(f"| closed-form IK (4 solutions) | {per_call(lambda: kin.inverse(p)):.0f} |")


def studies() -> None:
    section("Task A5: circle, 72 points, centre (-1.5, -1.5, 2) m, radius 0.5 m")
    c = circle_study()
    print(f"max |FK(q_i) - p_i| = {c.roundtrip_error:.2e} m; min |det J| on path = "
          f"{c.min_abs_det:.3f}; joint ranges: "
          f"{np.ptp(c.q, axis=0).round(4).tolist()} (rad, rad, m)")

    section("Task D4: HOME -> +(-0.15, -0.15, 0.15) m, wn = 10 rad/s")
    t0 = time.perf_counter()
    study = control_study()
    elapsed = time.perf_counter() - t0
    print(f"goal q = {np.round(study.q_goal, 6).tolist()}\n")
    print("| T [s] | controller | max abs error q1, q2 [mrad], q3 [mm] | final error [mrad, mrad, mm] | "
          "max abs torque [N m, N m, N] |")
    print("|---|---|---|---|---|")
    for row in study.table():
        e = row["max_abs_error"] * 1e3
        f = row["final_error"] * 1e3
        tq = row["max_abs_torque"]
        print(f"| {row['duration']:g} | {row['controller']} | {e[0]:.3g}, {e[1]:.3g}, {e[2]:.3g} "
              f"| {abs(f[0]):.2g}, {abs(f[1]):.2g}, {abs(f[2]):.2g} "
              f"| {tq[0]:.0f}, {tq[1]:.0f}, {tq[2]:.0f} |")
    print(f"\n(16 closed-loop simulations in {elapsed:.1f} s)")


if __name__ == "__main__":
    params = default_parameters()
    kin, dyn = ArmKinematics(params.dimensions), ArmDynamics(params)
    ik_comparison(kin)
    ik_edge_cases(kin)
    dynamics_comparison(dyn)
    performance(dyn, kin)
    studies()
