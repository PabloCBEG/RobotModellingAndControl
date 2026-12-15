"""Target analysis: IK classification, workspace sampling, iterative IK.

All kinematics are delegated to :class:`rmc.kinematics.ArmKinematics`; this
module only adds the *interpretation* the simulator needs (joint limits,
singularity flags, status categories) and educational tools built on the
same functions.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from numpy.typing import ArrayLike

from rmc.kinematics import ArmKinematics, joint_distance

from .config import SimConfig

# Status vocabulary shared by the API, the program runner and the UI.
REACHABLE = "reachable"
UNREACHABLE = "unreachable"  # outside the workspace: no mathematical IK solution
LIMITS = "limits"  # solutions exist but all violate the joint limits
SINGULAR = "singular"  # only (nearly) singular solutions remain
NO_CONVERGENCE = "no_convergence"  # iterative IK only


def analyse_configuration(kin: ArmKinematics, cfg: SimConfig, q: ArrayLike) -> dict[str, Any]:
    q = np.asarray(q, dtype=float)
    det = kin.jacobian_determinant(q)
    kinds = kin.singularity(q)
    violations = cfg.violations(q.tolist())
    near = abs(det) < cfg.singular_det_tol
    return {
        "q": q.tolist(),
        "position": kin.position(q).tolist(),
        "det": det,
        "singularities": kinds,
        "near_singular": bool(kinds or near),
        "within_limits": not violations,
        "violations": violations,
    }


def classify_target(
    kin: ArmKinematics, cfg: SimConfig, p: ArrayLike, q_ref: ArrayLike | None = None
) -> dict[str, Any]:
    """Classify a Cartesian target and list every IK solution with its verdict.

    ``status`` is one of ``reachable`` / ``unreachable`` / ``limits`` /
    ``singular``. ``best`` is the index (into ``solutions``) of the admissible
    solution nearest to ``q_ref`` (``None`` unless ``status == "reachable"``).
    """
    p = np.asarray(p, dtype=float).reshape(3)
    q_ref_v = np.asarray(cfg.home if q_ref is None else q_ref, dtype=float)
    raw = kin.inverse(p)
    sols = []
    for q in raw:
        info = analyse_configuration(kin, cfg, q)
        info["error"] = float(np.linalg.norm(kin.position(q) - p))
        info["distance"] = float(np.linalg.norm(joint_distance(q, q_ref_v)))
        info["admissible"] = bool(
            info["within_limits"]
            and not info["near_singular"]
            and info["error"] <= cfg.position_tol
        )
        sols.append(info)
    if not sols:
        status = UNREACHABLE
    elif not any(s["within_limits"] for s in sols):
        status = LIMITS
    elif not any(s["admissible"] for s in sols):
        status = SINGULAR
    else:
        status = REACHABLE
    best = None
    if status == REACHABLE:
        best = min(
            (i for i, s in enumerate(sols) if s["admissible"]), key=lambda i: sols[i]["distance"]
        )
    return {"target": p.tolist(), "status": status, "solutions": sols, "best": best}


def best_joint_solution(
    kin: ArmKinematics, cfg: SimConfig, p: ArrayLike, q_ref: ArrayLike
) -> tuple[np.ndarray, dict[str, Any]]:
    """Admissible IK solution nearest to ``q_ref`` or raise with the category."""
    info = classify_target(kin, cfg, p, q_ref)
    if info["best"] is None:
        raise TargetError(info["status"], info)
    q = np.asarray(info["solutions"][info["best"]]["q"], dtype=float)
    # keep revolute joints continuous w.r.t. q_ref (no 2π jumps)
    q = np.asarray(q_ref, dtype=float) + joint_distance(q, q_ref)
    if cfg.violations(q.tolist()):  # unwrapping may have left the interval
        q = np.asarray(info["solutions"][info["best"]]["q"], dtype=float)
    return q, info


class TargetError(ValueError):
    """A target cannot be used; ``category`` is one of the status constants."""

    def __init__(self, category: str, info: dict[str, Any] | None = None, message: str = ""):
        self.category = category
        self.info = info or {}
        super().__init__(message or MESSAGES.get(category, category))


MESSAGES = {
    UNREACHABLE: "Objetivo fuera del espacio de trabajo (no existe solución de cinemática inversa).",
    LIMITS: "Configuración no admisible: existe solución matemática, pero todas violan los límites articulares.",
    SINGULAR: "Singularidad: las únicas soluciones están en (o muy cerca de) una configuración singular.",
    NO_CONVERGENCE: "El algoritmo iterativo no convergió dentro de la tolerancia.",
}


# ---------------------------------------------------------------------------
# Workspace
# ---------------------------------------------------------------------------
def sample_workspace(
    kin: ArmKinematics, cfg: SimConfig, n: int = 12000, seed: int = 0, det_tol: float | None = None
) -> dict[str, Any]:
    """Cloud of reachable end points from uniform sampling inside the joint limits."""
    rng = np.random.default_rng(seed)
    lo, hi = np.array(cfg.lower), np.array(cfg.upper)
    q = lo + (hi - lo) * rng.random((n, 3))
    pts = kin.position(q)
    dets = np.array([kin.jacobian_determinant(qi) for qi in q])
    tol = cfg.singular_det_tol if det_tol is None else det_tol
    base = np.array([0.0, 0.0, kin.dim.L0])
    reach = np.linalg.norm(pts - base, axis=1)
    return {
        "points": np.round(pts, 4).tolist(),
        "near_singular": (np.abs(dets) < tol).tolist(),
        "n": n,
        "max_reach": float(reach.max()),
        "bbox": [pts.min(axis=0).tolist(), pts.max(axis=0).tolist()],
        "inner_cylinder_radius": kin.dim.lateral_offset,
        "joint1_axis_point": base.tolist(),
    }


def workspace_slice(
    kin: ArmKinematics,
    cfg: SimConfig,
    axis: str = "z",
    value: float = 2.0,
    half: float = 3.0,
    n: int = 41,
) -> dict[str, Any]:
    """Status grid over a plane ``axis = value`` (cell codes as in ``codes``)."""
    ia = "xyz".index(axis)
    u_axis, v_axis = [i for i in range(3) if i != ia]
    codes = {REACHABLE: 0, UNREACHABLE: 1, LIMITS: 2, SINGULAR: 3}
    us = np.linspace(-half, half, n)
    grid = np.zeros((n, n), dtype=int)
    for i, u in enumerate(us):
        for j, v in enumerate(us):
            p = np.zeros(3)
            p[ia], p[u_axis], p[v_axis] = value, u, v
            grid[i, j] = codes[classify_target(kin, cfg, p)["status"]]
    return {
        "axis": axis,
        "value": value,
        "u": us.tolist(),
        "v": us.tolist(),
        "grid": grid.tolist(),
        "codes": codes,
        "u_axis": "xyz"[u_axis],
        "v_axis": "xyz"[v_axis],
    }


# ---------------------------------------------------------------------------
# Iterative (Jacobian-based) IK: didactic, to *compare* with the closed form
# ---------------------------------------------------------------------------
def iterative_ik(
    kin: ArmKinematics,
    cfg: SimConfig,
    p: ArrayLike,
    q0: ArrayLike,
    method: str = "dls",
    damping: float = 0.05,
    max_iter: int = 100,
    tol: float | None = None,
) -> dict[str, Any]:
    """Newton-type IK using ``kin.position`` and ``kin.jacobian``.

    ``method``: ``"newton"`` (``q += J⁻¹ e``; unstable near singularities) or
    ``"dls"`` (damped least squares, ``q += Jᵀ (J Jᵀ + λ² I)⁻¹ e``).
    Returns the whole history so the UI can show convergence.
    """
    if method not in ("newton", "dls"):
        raise ValueError("method must be 'newton' or 'dls'")
    tol = cfg.position_tol if tol is None else tol
    p = np.asarray(p, dtype=float).reshape(3)
    q = np.asarray(q0, dtype=float).copy()
    history = []
    status = NO_CONVERGENCE
    for it in range(max_iter + 1):
        e = p - kin.position(q)
        err = float(np.linalg.norm(e))
        det = kin.jacobian_determinant(q)
        history.append({"iter": it, "q": q.tolist(), "error": err, "det": det})
        if err <= tol:
            status = REACHABLE
            break
        if it == max_iter:
            break
        J = kin.jacobian(q)
        if method == "newton":
            if abs(det) < 1e-12:
                status = SINGULAR
                break
            dq = np.linalg.solve(J, e)
        else:
            dq = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(3), e)
        step = float(np.max(np.abs(dq)))
        if step > 0.5:  # trust region: keeps the demonstration from flying away
            dq *= 0.5 / step
        q = q + dq
        if not np.all(np.isfinite(q)):
            status = NO_CONVERGENCE
            break
    final = np.asarray(history[-1]["q"])
    violations = cfg.violations(final.tolist())
    if status == REACHABLE and violations:
        status = LIMITS
    return {
        "status": status,
        "method": method,
        "history": history,
        "q": final.tolist(),
        "iterations": len(history) - 1,
        "violations": violations,
        "final_error": history[-1]["error"],
    }
