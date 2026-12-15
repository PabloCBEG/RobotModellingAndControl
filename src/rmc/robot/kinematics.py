"""Generic serial-chain kinematics for any valid :class:`~rmc.robot.model.Robot`.

One implementation serves every robot (RRP reference, Cartesian, SCARA, ...):
nothing here is specific to a topology.

Conventions
-----------
* World frame = frame of the base link. Units: m, rad.
* For joint *i* (in order from the base) with fixed ``Origin_i`` and motion
  ``M_i(q_i)`` about/along the unit ``axis_i`` (given in the joint frame)::

      T_pre_i  = T_post_{i-1} · Origin_i        (joint frame, before moving)
      T_post_i = T_pre_i · M_i(q_i)             (frame of the child link)

  ``R``: ``M = Rot(axis, q)``; ``P``: ``M = Trans(axis·q)``;
  ``H``: both, ``Trans(axis·pitch·q)`` per ``Rot(axis, q)``; ``F``: identity.
* Geometric Jacobian ``J = [v; ω]`` (6×n, world frame) of the tip-frame origin:
  ``R``: ``[z×(p−o); z]``, ``P``: ``[z; 0]``, ``H``: ``[z×(p−o) + pitch·z; z]``
  where ``z`` and ``o`` are the world axis and origin of the joint frame.
* Joint values ``q`` only contain the movable joints (type ≠ ``F``), in order.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import ArrayLike

from ..transforms import FloatArray, homogeneous, skew
from .model import Joint, Robot


def axis_angle_matrix(axis: ArrayLike, angle: float) -> FloatArray:
    """Rodrigues rotation about the unit ``axis``."""
    K = skew(axis)
    return np.eye(3) + np.sin(angle) * K + (1.0 - np.cos(angle)) * (K @ K)


def rotation_error(R_target: ArrayLike, R_current: ArrayLike) -> FloatArray:
    """World-frame rotation vector (axis·angle) taking ``R_current`` to ``R_target``."""
    Rt = np.asarray(R_target, dtype=float)
    Rc = np.asarray(R_current, dtype=float)
    Re = Rt @ Rc.T
    cos_a = float(np.clip((np.trace(Re) - 1.0) / 2.0, -1.0, 1.0))
    angle = float(np.arccos(cos_a))
    v = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
    if angle < 1e-9:
        return 0.5 * v
    if np.pi - angle < 1e-6:  # near 180°: axis from the symmetric part
        M = (Re + np.eye(3)) / 2.0
        k = int(np.argmax(np.diag(M)))
        axis = M[:, k] / np.sqrt(max(M[k, k], 1e-12))
        return angle * axis / np.linalg.norm(axis)
    return angle * v / (2.0 * np.sin(angle))


@dataclass(frozen=True)
class JointInfo:
    id: str
    type: str
    index: int | None  # position in q, None for fixed joints
    unit: str
    lower: float | None
    upper: float | None
    vmax: float | None
    home: float


class Chain:
    """Kinematic model compiled from a valid :class:`Robot`."""

    def __init__(self, robot: Robot) -> None:
        self.robot = robot
        self.joints: list[Joint] = robot.ordered_joints()  # raises RobotModelError if invalid
        self._origin = [j.origin.matrix() for j in self.joints]
        self._axis = [j.unit_axis() for j in self.joints]
        self.info: list[JointInfo] = []
        k = 0
        for j in self.joints:
            idx = None
            if j.dof > 0:
                idx = k
                k += 1
            self.info.append(JointInfo(j.id, j.type, idx, j.unit, j.lower, j.upper, j.vmax, j.home))
        self.n = k
        self.moving = [i for i in self.info if i.index is not None]
        self.lower = np.array([np.nan if i.lower is None else i.lower for i in self.moving])
        self.upper = np.array([np.nan if i.upper is None else i.upper for i in self.moving])
        self.home = np.array([i.home for i in self.moving])

    # ------------------------------------------------------------------ helpers
    def check_q(self, q: ArrayLike) -> FloatArray:
        q = np.asarray(q, dtype=float).reshape(-1)
        if q.shape != (self.n,):
            raise ValueError(f"se esperaban {self.n} valores articulares, recibidos {q.shape[0]}")
        if not np.all(np.isfinite(q)):
            raise ValueError("los valores articulares deben ser finitos")
        return q

    def _motion(self, i: int, qi: float) -> FloatArray:
        j = self.joints[i]
        a = self._axis[i]
        if j.type == "R":
            return homogeneous(axis_angle_matrix(a, qi), np.zeros(3))
        if j.type == "P":
            return homogeneous(np.eye(3), a * qi)
        if j.type == "H":
            assert j.pitch is not None
            return homogeneous(axis_angle_matrix(a, qi), a * j.pitch * qi)
        return np.eye(4)

    # ------------------------------------------------------------------ kinematics
    def frames(self, q: ArrayLike) -> tuple[FloatArray, FloatArray]:
        """``(pre, post)``: ``(m,4,4)`` world transforms of each joint frame and child frame."""
        q = self.check_q(q)
        m = len(self.joints)
        pre = np.empty((m, 4, 4))
        post = np.empty((m, 4, 4))
        T = np.eye(4)
        for i, info in enumerate(self.info):
            pre[i] = T @ self._origin[i]
            qi = 0.0 if info.index is None else float(q[info.index])
            post[i] = pre[i] @ self._motion(i, qi)
            T = post[i]
        return pre, post

    def link_frames(self, q: ArrayLike) -> FloatArray:
        """World transform of every link frame, base first: shape ``(m+1, 4, 4)``."""
        _, post = self.frames(q)
        return np.concatenate([np.eye(4)[None], post]) if len(post) else np.eye(4)[None]

    def forward(self, q: ArrayLike) -> FloatArray:
        """Pose of the tip frame in the world frame (4×4)."""
        return self.link_frames(q)[-1]

    def position(self, q: ArrayLike) -> FloatArray:
        return self.forward(q)[:3, 3]

    def jacobian(self, q: ArrayLike) -> FloatArray:
        """6×n geometric Jacobian of the tip-frame origin (world frame)."""
        q = self.check_q(q)
        pre, post = self.frames(q)
        p_end = post[-1, :3, 3] if len(post) else np.zeros(3)
        J = np.zeros((6, self.n))
        for i, info in enumerate(self.info):
            if info.index is None:
                continue
            z = pre[i, :3, :3] @ self._axis[i]
            o = pre[i, :3, 3]
            t = info.type
            if t == "R":
                J[:3, info.index] = np.cross(z, p_end - o)
                J[3:, info.index] = z
            elif t == "P":
                J[:3, info.index] = z
            elif t == "H":
                pitch = self.joints[i].pitch or 0.0
                J[:3, info.index] = np.cross(z, p_end - o) + pitch * z
                J[3:, info.index] = z
        return J

    def joint_axes_world(self, q: ArrayLike) -> list[dict[str, Any]]:
        pre, _ = self.frames(q)
        out = []
        for i, info in enumerate(self.info):
            out.append(
                {
                    "id": info.id,
                    "type": info.type,
                    "origin": pre[i, :3, 3].tolist(),
                    "axis": (pre[i, :3, :3] @ self._axis[i]).tolist(),
                }
            )
        return out

    # ------------------------------------------------------------------ limits
    def violations(self, q: ArrayLike, tol: float = 1e-9) -> list[dict[str, Any]]:
        q = self.check_q(q)
        out = []
        for info in self.moving:
            v = float(q[info.index])  # type: ignore[index]
            if (info.lower is not None and v < info.lower - tol) or (
                info.upper is not None and v > info.upper + tol
            ):
                out.append({"joint": info.id, "value": v, "lower": info.lower, "upper": info.upper})
        return out

    # ------------------------------------------------------------------ singularities
    def singularity(self, q: ArrayLike, tol: float = 1e-3) -> dict[str, Any]:
        """Rank/conditioning of the *position* Jacobian (3×n block).

        A configuration is singular when ``rank(Jp) < min(3, n)`` or the ratio
        ``σ_min/σ_max`` of its singular values falls below ``tol``. For ``n ≥ 3``
        ``lost_direction`` is the Cartesian direction in which the tip cannot move.
        """
        Jp = self.jacobian(q)[:3]
        if self.n == 0:
            return {
                "singular": False,
                "rank": 0,
                "sigma": [],
                "condition": None,
                "manipulability": None,
                "lost_direction": None,
            }
        U, s, _ = np.linalg.svd(Jp)
        r = min(3, self.n)
        s = s[:r]
        smax = float(s[0])
        singular = bool(smax == 0.0 or s[-1] / smax < tol)
        rank = int(np.sum(s > tol * max(smax, 1e-300)))
        cond = float(smax / s[-1]) if s[-1] > 0 else None
        manip = float(np.prod(s))
        lost = U[:, r - 1].tolist() if (self.n >= 3 and singular) else None
        return {
            "singular": singular,
            "rank": rank,
            "sigma": s.tolist(),
            "condition": cond,
            "manipulability": manip,
            "lost_direction": lost,
            "tolerance": tol,
        }

    # ------------------------------------------------------------------ inverse kinematics
    def inverse_numeric(
        self,
        target: ArrayLike,
        q0: ArrayLike,
        *,
        target_rotation: ArrayLike | None = None,
        orientation_weight: float = 0.3,
        damping: float = 0.05,
        max_iter: int = 200,
        tol: float = 1e-6,
        respect_limits: bool = True,
    ) -> dict[str, Any]:
        """Damped-least-squares IK from the start ``q0`` (one local solution)."""
        target = np.asarray(target, dtype=float).reshape(3)
        q = self.check_q(q0).copy()
        lo = (
            np.where(np.isnan(self.lower), -np.inf, self.lower)
            if respect_limits
            else -np.inf * np.ones(self.n)
        )
        hi = (
            np.where(np.isnan(self.upper), np.inf, self.upper)
            if respect_limits
            else np.inf * np.ones(self.n)
        )
        q = np.clip(q, lo, hi)
        err = np.inf
        it = 0
        history: list[float] = []
        for it in range(max_iter + 1):
            T = self.forward(q)
            e = target - T[:3, 3]
            if target_rotation is not None:
                eo = orientation_weight * rotation_error(target_rotation, T[:3, :3])
                e = np.concatenate([e, eo])
            err = float(np.linalg.norm(e[:3]))
            err_o = (
                float(np.linalg.norm(e[3:]) / orientation_weight)
                if target_rotation is not None
                else 0.0
            )
            if err < tol and err_o < tol * 10:
                break
            if it == max_iter:
                break
            history.append(err)
            if len(history) > 12 and history[-13] - err < 1e-9 * max(1.0, history[-13]):
                break  # stalled in a local minimum (typical for unreachable targets)
            J = self.jacobian(q)
            if target_rotation is not None:
                J = np.vstack([J[:3], orientation_weight * J[3:]])
            else:
                J = J[:3]
            dq = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(J.shape[0]), e)
            step = float(np.max(np.abs(dq))) if dq.size else 0.0
            if step > 0.5:  # trust region
                dq *= 0.5 / step
            q = np.clip(q + dq, lo, hi)
        T = self.forward(q)
        pos_err = float(np.linalg.norm(target - T[:3, 3]))
        ori_err = (
            float(np.linalg.norm(rotation_error(target_rotation, T[:3, :3])))
            if target_rotation is not None
            else None
        )
        ok = pos_err < tol * 10 and (ori_err is None or ori_err < tol * 100)
        return {
            "q": q.tolist(),
            "converged": bool(ok),
            "position_error": pos_err,
            "orientation_error": ori_err,
            "iterations": it,
        }

    def inverse(
        self,
        target: ArrayLike,
        q_ref: ArrayLike | None = None,
        *,
        target_rotation: ArrayLike | None = None,
        restarts: int = 24,
        seed: int = 0,
        sampling_range: tuple[float, float] = (-np.pi, np.pi),
    ) -> dict[str, Any]:
        """Multi-start numeric IK with the same verdict vocabulary as ``rmcsim``.

        ``status``: ``reachable`` (a solution inside the *defined* limits),
        ``limits`` (solutions exist only outside them), ``no_convergence``
        (no start converged: **not** a proof that the target is unreachable).
        Joints without defined limits are unbounded; random restarts draw them
        from ``sampling_range`` (a sampling choice, not a limit).
        """
        q0 = self.home if q_ref is None else self.check_q(q_ref)
        rng = np.random.default_rng(seed)
        starts = [q0]
        for _ in range(restarts):
            lo = np.where(np.isnan(self.lower), sampling_range[0], self.lower)
            hi = np.where(np.isnan(self.upper), sampling_range[1], self.upper)
            starts.append(rng.uniform(lo, hi))
        sols: list[dict[str, Any]] = []
        outside: list[dict[str, Any]] = []
        for s in starts:
            for respect, bucket in ((True, sols), (False, outside)):
                r = self.inverse_numeric(
                    target, s, target_rotation=target_rotation, respect_limits=respect
                )
                if r["converged"]:
                    qs = np.asarray(r["q"])
                    if not any(np.allclose(qs, np.asarray(x["q"]), atol=1e-4) for x in bucket):
                        r["violations"] = self.violations(qs)
                        bucket.append(r)
                    break  # constrained solve worked: skip the unconstrained one
        if sols:
            sols.sort(key=lambda r: float(np.linalg.norm(np.asarray(r["q"]) - q0)))
            status = "reachable"
        elif outside:
            outside.sort(key=lambda r: float(np.linalg.norm(np.asarray(r["q"]) - q0)))
            status = "limits"
        else:
            status = "no_convergence"
        return {
            "status": status,
            "solutions": sols,
            "outside_limits": outside if not sols else [],
            "note": (
                "Solución numérica local (mínimos cuadrados amortiguados con reinicios): "
                "'no_convergence' no demuestra que el objetivo sea inalcanzable."
            ),
        }

    # ------------------------------------------------------------------ workspace
    def sample_workspace(
        self,
        n: int = 8000,
        seed: int = 0,
        sampling_range: tuple[float, float] = (-np.pi, np.pi),
    ) -> dict[str, Any]:
        """Monte-Carlo cloud of reachable tip positions inside the defined limits.

        Undefined limits of revolute/helical joints are sampled over
        ``sampling_range`` and reported in ``assumed``; an undefined *prismatic*
        range cannot be guessed and raises ``ValueError``.
        """
        rng = np.random.default_rng(seed)
        lo = self.lower.copy()
        hi = self.upper.copy()
        assumed = []
        for info in self.moving:
            k = info.index
            assert k is not None
            if np.isnan(lo[k]) or np.isnan(hi[k]):
                if info.type == "P":
                    raise ValueError(
                        f"'{info.id}' es prismática sin límites definidos: define su recorrido para calcular el espacio de trabajo."
                    )
                lo[k], hi[k] = sampling_range
                assumed.append(info.id)
        Q = rng.uniform(lo, hi, size=(n, self.n))
        pts = np.array([self.position(q) for q in Q]) if self.n else np.zeros((1, 3))
        return {
            "points": pts.tolist(),
            "n": int(len(pts)),
            "bbox_min": pts.min(axis=0).tolist(),
            "bbox_max": pts.max(axis=0).tolist(),
            "max_radius": float(np.linalg.norm(pts, axis=1).max()),
            "assumed_sampling": assumed,
            "sampling_range": list(sampling_range),
            "kind": "calculado (muestreo Monte-Carlo dentro de los límites definidos)",
        }
