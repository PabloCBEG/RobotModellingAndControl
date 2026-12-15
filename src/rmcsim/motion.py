"""Motion planning: turns a goal into a sampled :class:`Timeline`.

Joint moves use :class:`rmc.trajectory.JointQuintic`; Cartesian (linear)
moves use :class:`rmc.trajectory.CartesianReference` with
:meth:`rmc.trajectory.CartesianPath.line`. Both are the repository's own
reference generators; this module only

* chooses a duration so no joint exceeds its (provisional) speed limit,
* samples the reference,
* refuses plans that leave the workspace, violate joint limits or hit a
  singularity (nothing is clamped silently),
* optionally replays the plan on the dynamic model with the repository's
  computed-torque controller (``mode="dynamic"``).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from numpy.typing import ArrayLike

from rmc.control import ComputedTorqueController, computed_torque_gains
from rmc.dynamics import ArmDynamics
from rmc.kinematics import ArmKinematics, SingularConfigurationError, WorkspaceError
from rmc.simulation import simulate_closed_loop
from rmc.trajectory import CartesianPath, CartesianReference, JointQuintic, Reference

from .config import SimConfig
from .targets import LIMITS, SINGULAR, UNREACHABLE, TargetError, best_joint_solution

MAX_DURATION = 600.0
PEAK_FACTOR = 1.875  # max of the quintic time scaling derivative s'(t)·T


@dataclass
class Timeline:
    """Uniformly sampled motion ``t, q, qd, qdd, p`` (``tau`` in dynamic mode)."""

    kind: str
    t: np.ndarray
    q: np.ndarray
    qd: np.ndarray
    qdd: np.ndarray
    p: np.ndarray
    tau: np.ndarray | None = None
    meta: dict[str, Any] = field(default_factory=dict)

    @property
    def duration(self) -> float:
        return float(self.t[-1])

    @property
    def q_end(self) -> np.ndarray:
        return self.q[-1]

    def to_json(self, decimals: int = 6) -> dict[str, Any]:
        r = lambda a: np.round(a, decimals).tolist()  # noqa: E731
        out = {
            "kind": self.kind,
            "t": r(self.t),
            "q": r(self.q),
            "p": r(self.p),
            "duration": self.duration,
            "meta": self.meta,
        }
        if self.tau is not None:
            out["tau"] = r(self.tau)
        return out


def _grid(duration: float, rate: float) -> np.ndarray:
    n = max(2, int(math.ceil(duration * rate)) + 1)
    return np.linspace(0.0, duration, n)


class MotionPlanner:
    def __init__(self, kin: ArmKinematics, dyn: ArmDynamics, cfg: SimConfig) -> None:
        self.kin, self.dyn, self.cfg = kin, dyn, cfg

    # ------------------------------------------------------------------ joint
    def joint_move(
        self, q0: ArrayLike, q1: ArrayLike, speed: float = 1.0, mode: str = "kinematic"
    ) -> Timeline:
        q0 = np.asarray(q0, dtype=float).reshape(3)
        q1 = np.asarray(q1, dtype=float).reshape(3)
        self._require_inside(q1, "destino")
        delta = np.abs(q1 - q0)
        if float(delta.max()) == 0.0:
            return self._still(q0, "joint")
        ratio = PEAK_FACTOR * float(np.max(delta / np.array(self.cfg.vmax)))
        T = self._duration(ratio, speed)
        ref = JointQuintic(q0, q1, T)
        return self._finish(ref, T, "joint", mode, speed)

    # ----------------------------------------------------------------- linear
    def linear_move(
        self, q0: ArrayLike, p1: ArrayLike, speed: float = 1.0, mode: str = "kinematic"
    ) -> Timeline:
        """Straight line of the end point from ``FK(q0)`` to ``p1`` (IK branch kept)."""
        q0 = np.asarray(q0, dtype=float).reshape(3)
        p1 = np.asarray(p1, dtype=float).reshape(3)
        p0 = self.kin.position(q0)
        if float(np.linalg.norm(p1 - p0)) < 1e-12:
            return self._still(q0, "linear")
        # the target itself must be classified first, to give a precise category
        best_joint_solution(self.kin, self.cfg, p1, q0)
        path = CartesianPath.line(p0, p1)
        unit = self._cartesian_ref(path, 1.0, q0)
        peak = self._peak_joint_ratio(unit)
        T = self._duration(peak, speed)
        ref = unit if T == 1.0 else self._cartesian_ref(path, T, q0)
        return self._finish(ref, T, "linear", mode, speed)

    # --------------------------------------------------------------- internals
    def _cartesian_ref(self, path: CartesianPath, T: float, q0: np.ndarray) -> CartesianReference:
        try:
            return CartesianReference(self.kin, path, T, q0)
        except WorkspaceError as exc:
            pts = path.position(np.linspace(0.0, 1.0, 400, dtype=np.float64))
            for k, pt in enumerate(pts):
                if self.kin.inverse(pt).shape[0] == 0:
                    raise TargetError(
                        UNREACHABLE,
                        {"u": k / 399, "point": pt.tolist()},
                        f"La recta sale del espacio de trabajo al {100 * k / 399:.0f}% del camino.",
                    ) from exc
            raise TargetError(
                SINGULAR,
                {},
                "La recta cruza una singularidad u obliga a cambiar de rama de la IK.",
            ) from exc

    def _peak_joint_ratio(self, ref: Reference) -> float:
        """``max_i max_t |q̇_i|/vmax_i`` for a unit-duration reference (scales as 1/T)."""
        vmax = np.array(self.cfg.vmax)
        peak = 0.0
        for t in np.linspace(0.0, ref.duration, 201):
            try:
                _, qd, _ = ref.sample(float(t))
            except SingularConfigurationError as exc:
                raise TargetError(
                    SINGULAR,
                    {"t_fraction": float(t / ref.duration)},
                    "El Jacobiano es singular a lo largo de la trayectoria lineal.",
                ) from exc
            peak = max(peak, float(np.max(np.abs(qd) / vmax)))
        return peak

    def _duration(self, ratio: float, speed: float) -> float:
        speed = min(max(float(speed), 0.01), 1.0)
        T = max(self.cfg.min_duration, ratio / speed)
        if T > MAX_DURATION:
            raise TargetError(
                SINGULAR,
                {},
                "El movimiento exigiría velocidades articulares "
                "no alcanzables (cerca de una singularidad).",
            )
        return float(T)

    def _require_inside(self, q: np.ndarray, what: str) -> None:
        v = self.cfg.violations(q.tolist())
        if v:
            names = ", ".join(
                f"{x['joint']}={x['value']:.4f} fuera de [{x['lower']:.3f}, {x['upper']:.3f}]"
                for x in v
            )
            raise TargetError(
                LIMITS, {"violations": v}, f"Configuración no admisible ({what}): {names}."
            )

    def _still(self, q: np.ndarray, kind: str) -> Timeline:
        z = np.zeros((1, 3))
        return Timeline(
            kind,
            np.zeros(1),
            q[None, :].copy(),
            z,
            z.copy(),
            self.kin.position(q)[None, :],
            meta={"duration": 0.0, "empty": True},
        )

    def _finish(self, ref: Reference, T: float, kind: str, mode: str, speed: float) -> Timeline:
        t = _grid(T, self.cfg.sample_rate)
        tau = None
        if mode == "dynamic":
            kp, kd = computed_torque_gains(wn=20.0)
            ctl = ComputedTorqueController(self.dyn, kp, kd)
            res = simulate_closed_loop(self.dyn, ctl, ref, t_final=T, n_samples=len(t))
            q, qd, qdd, tau = res.q, res.qd, res.qdd, res.tau
        elif mode == "kinematic":
            samples = [ref.sample(float(ti)) for ti in t]
            q, qd, qdd = (np.array([s[i] for s in samples]) for i in range(3))
        else:
            raise ValueError("mode must be 'kinematic' or 'dynamic'")
        # constraints: refuse the plan instead of clamping
        lo, hi = np.array(self.cfg.lower), np.array(self.cfg.upper)
        bad = np.nonzero(np.any((q < lo - 1e-9) | (q > hi + 1e-9), axis=1))[0]
        if bad.size:
            k = int(bad[0])
            v = self.cfg.violations(q[k].tolist(), tol=1e-9)
            names = ", ".join(f"{x['joint']}={x['value']:.3f}" for x in v)
            raise TargetError(
                LIMITS,
                {"violations": v, "t": float(t[k])},
                f"La trayectoria viola los límites articulares en t={t[k]:.2f} s ({names}).",
            )
        p = self.kin.position(q)
        dets = np.array([self.kin.jacobian_determinant(qi) for qi in q])
        warnings = []
        if float(np.min(np.abs(dets))) < self.cfg.singular_det_tol:
            warnings.append(
                f"Pasa cerca de una singularidad (min |det J| = {np.min(np.abs(dets)):.2e} m²)."
            )
        peak_v = np.max(np.abs(qd), axis=0)
        meta = {
            "duration": float(T),
            "speed": float(speed),
            "mode": mode,
            "peak_qd": peak_v.tolist(),
            "peak_qdd": np.max(np.abs(qdd), axis=0).tolist(),
            "min_abs_det": float(np.min(np.abs(dets))),
            "path_length": float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1))),
            "warnings": warnings,
        }
        if tau is not None:
            meta["peak_tau"] = np.max(np.abs(tau), axis=0).tolist()
        return Timeline(kind, t, q, qd, qdd, p, tau, meta)

    def wait(self, q: np.ndarray, seconds: float) -> Timeline:
        seconds = max(0.0, float(seconds))
        t = _grid(seconds, 10.0) if seconds > 0 else np.zeros(1)
        n = len(t)
        z = np.zeros((n, 3))
        qq = np.tile(q, (n, 1))
        return Timeline(
            "wait", t, qq, z, z.copy(), self.kin.position(qq), meta={"duration": seconds}
        )
