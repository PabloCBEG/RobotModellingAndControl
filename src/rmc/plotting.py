"""Matplotlib figures (presentation layer only; no computations of record here)."""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np

try:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.figure import Figure
except ImportError as exc:  # pragma: no cover
    raise ImportError("plotting requires matplotlib: pip install 'rmc[plot]'") from exc

from .kinematics import ArmKinematics
from .simulation import SimulationResult
from .studies import CircleStudy, ControlStudy

JOINT_LABELS = ("q1 [rad]", "q2 [rad]", "q3 [m]")
TORQUE_LABELS = ("τ1 [N·m]", "τ2 [N·m]", "f3 [N]")


def plot_arm(kin: ArmKinematics, q: Sequence[float], ax=None) -> Figure:
    """3-D stick figure of the arm (base, column, links 1-3) at configuration ``q``."""
    if ax is None:
        fig = plt.figure(figsize=(6, 6))
        ax = fig.add_subplot(projection="3d")
    else:
        fig = ax.figure
    frames = kin.chain.frames(q)
    T0, T1, T2, T3 = frames
    dim = kin.dim
    joint2 = T1[:3, 3] + dim.L1 * T1[:3, 2]  # link 1 runs along z1
    elbow = T2[:3, 3] + (dim.L3A + q[2]) * T2[:3, 2]  # link 3 slides along z2
    pts = np.array([np.zeros(3), T0[:3, 3], joint2, T2[:3, 3], elbow, T3[:3, 3]])
    ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], "-o", lw=3, color="tab:blue")
    for T in frames:
        for k, c in enumerate(("r", "g", "b")):
            a = T[:3, 3]
            b = a + 0.25 * T[:3, k]
            ax.plot([a[0], b[0]], [a[1], b[1]], [a[2], b[2]], color=c, lw=1)
    ax.set_xlabel("x_B [m]")
    ax.set_ylabel("y_B [m]")
    ax.set_zlabel("z_B [m]")
    ax.set_box_aspect((1, 1, 1))
    return fig


def plot_circle_study(study: CircleStudy) -> Figure:
    fig = plt.figure(figsize=(11, 5))
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    p = study.points
    ax.plot(p[:, 0], p[:, 1], p[:, 2], ".-")
    ax.set_title("Cartesian circle (task A5)")
    ax.set_xlabel("x_B [m]")
    ax.set_ylabel("y_B [m]")
    ax.set_zlabel("z_B [m]")
    idx = np.arange(len(p))
    for j in range(3):
        a = fig.add_subplot(3, 2, 2 * (j + 1))
        a.plot(idx, study.q[:, j], ".-")
        a.set_ylabel(JOINT_LABELS[j])
        a.grid(True)
    a.set_xlabel("sample")
    fig.tight_layout()
    return fig


def plot_tracking(results: Sequence[SimulationResult], title: str = "") -> Figure:
    """Joint positions, tracking errors and torques for several simulations."""
    fig, axes = plt.subplots(3, 3, figsize=(13, 8), sharex=True)
    for res in results:
        for j in range(3):
            axes[0, j].plot(res.t, res.q[:, j], label=res.label)
            axes[1, j].plot(res.t, res.error[:, j], label=res.label)
            axes[2, j].plot(res.t, res.tau[:, j], label=res.label)
    if results and results[0].q_ref is not None:
        for j in range(3):
            axes[0, j].plot(results[0].t, results[0].q_ref[:, j], "k--", lw=1, label="reference")
    for j in range(3):
        axes[0, j].set_title(JOINT_LABELS[j])
        axes[1, j].set_ylabel("error")
        axes[2, j].set_ylabel(TORQUE_LABELS[j])
        axes[2, j].set_xlabel("t [s]")
        for i in range(3):
            axes[i, j].grid(True)
    axes[0, 0].legend(fontsize=7)
    fig.suptitle(title)
    fig.tight_layout()
    return fig


def plot_control_study(study: ControlStudy) -> list[tuple[str, Figure]]:
    durations = sorted({d for (_, d) in study.results})
    figs = []
    for duration in durations:
        res = [r for (name, d), r in study.results.items() if d == duration]
        figs.append(
            (
                f"control_T{duration:g}s",
                plot_tracking(res, f"Task D4: HOME → +(-0.15, -0.15, 0.15) m in {duration:g} s"),
            )
        )
    return figs
