"""Motion planning for any robot of :mod:`rmc.robot`: joint and Cartesian-line moves.

* Joint moves use the repository's :class:`rmc.trajectory.QuinticTimeScaling`
  (rest-to-rest quintic) on a straight line in joint space.
* Linear moves follow the straight Cartesian line of the tip with the same time
  scaling; joint values come from the generic numeric IK, warm-started sample to
  sample so the solution branch is kept. Orientation is free (position task).
* Durations come from the joint speed limits that are **defined**. If no joint has
  ``vmax`` the move uses a *demonstration rate* (1 rad/s, 0.25 m/s) and says so in
  ``meta['speed_basis']``: it is a planning choice, not a property of the robot.
* Plans are **rejected, never clamped**: a target or sample outside the defined
  joint limits, an IK failure or a singularity raises :class:`MotionError`.
* With ``dynamics=True`` and a dynamically complete model, the joint efforts the
  *reference* requires (inverse dynamics, gravity included) are added as ``tau``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from numpy.typing import ArrayLike

from ..trajectory import QuinticTimeScaling
from ..transforms import FloatArray
from .dynamics import Dynamics, dynamics_availability
from .kinematics import Chain

PEAK_FACTOR = 1.875  # max of the quintic time scaling derivative s'(t)·T
MAX_DURATION = 600.0
DEMO_RATE = {"R": 1.0, "H": 1.0, "P": 0.25}  # rad/s, rad/s, m/s (demonstration only)
LOCAL_CATEGORIES = ("limits", "no_convergence", "singular", "request")


class MotionError(Exception):
    """A motion request that cannot be executed (reported, never silently altered)."""

    def __init__(self, category: str, info: dict[str, Any], message: str) -> None:
        super().__init__(message)
        self.category, self.info = category, info


@dataclass
class Timeline:
    """Uniformly sampled motion: ``t, q, qd, qdd, p`` (+ ``tau``) and the link frames."""

    kind: str
    t: FloatArray
    q: FloatArray
    qd: FloatArray
    qdd: FloatArray
    p: FloatArray
    frames: FloatArray  # (n, links, 4, 4) world transforms, base first
    pre: FloatArray  # (n, joints, 4, 4) world transform of each joint frame before its motion
    tau: FloatArray | None = None
    meta: dict[str, Any] = field(default_factory=dict)

    @property
    def duration(self) -> float:
        return float(self.t[-1])

    def to_json(self, decimals: int = 6) -> dict[str, Any]:
        def r(a: Any) -> Any:
            return np.round(a, decimals).tolist()

        n = len(self.t)
        out = {
            "kind": self.kind,
            "t": r(self.t),
            "q": r(self.q),
            "qd": r(self.qd),
            "qdd": r(self.qdd),
            "p": r(self.p),
            "frames": r(self.frames.reshape(n, -1)),  # per sample: links × 16, row-major
            "pre": r(self.pre.reshape(n, -1)),  # per sample: joints × 16 (viewer joint markers)
            "duration": self.duration,
            "meta": self.meta,
        }
        if self.tau is not None:
            out["tau"] = r(self.tau)
        return out


def _grid(duration: float, rate: float) -> FloatArray:
    n = max(2, int(math.ceil(duration * rate)) + 1)
    return np.asarray(np.linspace(0.0, duration, n), dtype=np.float64)


class RobotPlanner:
    def __init__(self, chain: Chain, sample_rate: float = 50.0, min_duration: float = 0.2) -> None:
        self.chain = chain
        self.sample_rate, self.min_duration = sample_rate, min_duration
        self._avail = dynamics_availability(chain.robot)
        self._dyn: Dynamics | None = Dynamics(chain.robot) if self._avail["dynamics"] else None
        self.vmax = np.array([np.nan if i.vmax is None else i.vmax for i in chain.moving])

    @property
    def dynamics_available(self) -> bool:
        return self._dyn is not None

    # ------------------------------------------------------------------ public moves
    def joint_move(
        self,
        q0: ArrayLike,
        q1: ArrayLike,
        speed: float = 1.0,
        duration: float | None = None,
        dynamics: bool = False,
    ) -> Timeline:
        q0 = self.chain.check_q(q0)
        q1 = self.chain.check_q(q1)
        self._require_inside(q1, "destino")
        delta = q1 - q0
        if float(np.max(np.abs(delta), initial=0.0)) == 0.0:
            return self._still(q0, "joint")
        T, basis = self._duration(PEAK_FACTOR * self._ratio(np.abs(delta)), speed, duration)
        t = _grid(T, self.sample_rate)
        s, sd, sdd = QuinticTimeScaling(T)(t)
        q = np.asarray(q0 + np.outer(s, delta), dtype=np.float64)
        qd = np.asarray(np.outer(sd, delta), dtype=np.float64)
        qdd = np.asarray(np.outer(sdd, delta), dtype=np.float64)
        return self._finish("joint", t, q, qd, qdd, speed, basis, dynamics)

    def joint_move_to_point(
        self,
        q0: ArrayLike,
        p1: ArrayLike,
        speed: float = 1.0,
        duration: float | None = None,
        dynamics: bool = False,
    ) -> Timeline:
        """IK to ``p1`` (solution nearest to ``q0``) then a joint move."""
        q0 = self.chain.check_q(q0)
        res = self.chain.inverse(p1, q0)
        if res["status"] == "reachable":
            return self.joint_move(q0, res["solutions"][0]["q"], speed, duration, dynamics)
        if res["status"] == "limits":
            v = res["outside_limits"][0]["violations"]
            raise MotionError(
                "limits",
                {"violations": v},
                "El punto solo se alcanza con configuraciones fuera de los límites articulares.",
            )
        raise MotionError(
            "no_convergence",
            {},
            "La cinemática inversa numérica no converge a ese punto (puede estar fuera del "
            "espacio de trabajo; esto no es una demostración).",
        )

    def linear_move(
        self,
        q0: ArrayLike,
        p1: ArrayLike,
        speed: float = 1.0,
        duration: float | None = None,
        dynamics: bool = False,
    ) -> Timeline:
        """Straight line of the tip from ``FK(q0)`` to ``p1`` (orientation free)."""
        q0 = self.chain.check_q(q0)
        p1 = np.asarray(p1, dtype=float).reshape(3)
        p0 = self.chain.position(q0)
        if float(np.linalg.norm(p1 - p0)) < 1e-12:
            return self._still(q0, "linear")
        coarse_s = np.asarray(np.linspace(0.0, 1.0, 81), dtype=np.float64)
        Qc = self._ik_path(p0, p1, coarse_s, q0)
        dq_ds = np.asarray(np.abs(np.gradient(Qc, coarse_s, axis=0)), dtype=np.float64)
        T, basis = self._duration(PEAK_FACTOR * self._ratio(dq_ds.max(axis=0)), speed, duration)
        t = _grid(T, self.sample_rate)
        s, _, _ = QuinticTimeScaling(T)(t)
        q = self._ik_path(p0, p1, s, q0)
        qd = np.gradient(q, t, axis=0)
        qdd = np.gradient(qd, t, axis=0)
        return self._finish("linear", t, q, qd, qdd, speed, basis, dynamics)

    def wait(self, q: ArrayLike, seconds: float) -> Timeline:
        q = self.chain.check_q(q)
        seconds = max(0.0, float(seconds))
        t = _grid(seconds, 10.0) if seconds > 0 else np.zeros(1)
        qq = np.tile(q, (len(t), 1))
        z = np.zeros_like(qq)
        tl = self._pack("wait", t, qq, z, z.copy(), None)
        tl.meta.update(duration=seconds)
        return tl

    # ------------------------------------------------------------------ internals
    def _ik_path(
        self, p0: FloatArray, p1: FloatArray, s: FloatArray, q_start: FloatArray
    ) -> FloatArray:
        out = np.empty((len(s), self.chain.n))
        q = q_start.copy()
        for k, sk in enumerate(s):
            target = p0 + sk * (p1 - p0)
            r = self.chain.inverse_numeric(target, q, damping=0.02, max_iter=80, tol=1e-9)
            if not r["converged"]:
                self._explain_failure(target, q, float(sk))
            q = np.asarray(r["q"])
            out[k] = q
        return out

    def _explain_failure(self, target: FloatArray, q_prev: FloatArray, u: float) -> None:
        sing = self.chain.singularity(q_prev)
        free = self.chain.inverse_numeric(
            target, q_prev, respect_limits=False, damping=0.02, max_iter=80
        )
        if free["converged"]:
            v = self.chain.violations(free["q"])
            raise MotionError(
                "limits",
                {"u": u, "violations": v},
                f"La recta obliga a salir de los límites articulares al {100 * u:.0f}% del camino.",
            )
        if sing["singular"]:
            raise MotionError(
                "singular",
                {"u": u},
                f"La recta cruza una singularidad al {100 * u:.0f}% del camino.",
            )
        raise MotionError(
            "no_convergence",
            {"u": u, "point": target.tolist()},
            f"La IK no converge al {100 * u:.0f}% de la recta (fuera del espacio de trabajo o "
            "cambio de rama).",
        )

    def _ratio(self, peak_dq: FloatArray) -> float:
        """``max_i |Δq_i| / vmax_i`` over the joints with a defined (or demo) speed limit."""
        defined = ~np.isnan(self.vmax)
        if defined.any():
            self._basis = "vmax" if defined.all() else "mixed"
            return float(np.max(peak_dq[defined] / self.vmax[defined]))
        self._basis = "demo"
        demo = np.array([DEMO_RATE[i.type] for i in self.chain.moving])
        return float(np.max(peak_dq / demo))

    def _duration(self, ratio: float, speed: float, duration: float | None) -> tuple[float, str]:
        basis = getattr(self, "_basis", "vmax")
        if duration is not None:
            d = float(duration)
            if not (0.0 < d <= MAX_DURATION) or not math.isfinite(d):
                raise MotionError("request", {}, f"duración no válida: {duration!r}")
            return d, "duration"
        speed = min(max(float(speed), 0.01), 1.0)
        T = max(self.min_duration, ratio / speed)
        if T > MAX_DURATION:
            raise MotionError(
                "singular",
                {},
                "El movimiento exigiría velocidades articulares no alcanzables (cerca de una singularidad).",
            )
        return float(T), basis

    def _require_inside(self, q: FloatArray, what: str) -> None:
        v = self.chain.violations(q)
        if v:
            names = ", ".join(
                f"{x['joint']}={x['value']:.4f} fuera de [{_f(x['lower'])}, {_f(x['upper'])}]"
                for x in v
            )
            raise MotionError(
                "limits", {"violations": v}, f"Configuración no admisible ({what}): {names}."
            )

    def _pack(
        self,
        kind: str,
        t: FloatArray,
        q: FloatArray,
        qd: FloatArray,
        qdd: FloatArray,
        tau: FloatArray | None,
    ) -> Timeline:
        pre_list, link_list = [], []
        for qi in q:
            pre_i, post_i = self.chain.frames(qi)
            pre_list.append(pre_i)
            link_list.append(np.concatenate([np.eye(4)[None], post_i]))
        frames, pre = np.array(link_list), np.array(pre_list)
        p = frames[:, -1, :3, 3]
        return Timeline(kind, t, q, qd, qdd, p, frames, pre, tau, {})

    def _still(self, q: FloatArray, kind: str) -> Timeline:
        tl = self._pack(
            kind, np.zeros(1), q[None, :].copy(), np.zeros((1, len(q))), np.zeros((1, len(q))), None
        )
        tl.meta.update(duration=0.0, empty=True)
        return tl

    def _finish(
        self,
        kind: str,
        t: FloatArray,
        q: FloatArray,
        qd: FloatArray,
        qdd: FloatArray,
        speed: float,
        basis: str,
        dynamics: bool,
    ) -> Timeline:
        bad = np.nonzero([bool(self.chain.violations(qi, tol=1e-9)) for qi in q])[0]
        if bad.size:
            k = int(bad[0])
            v = self.chain.violations(q[k])
            names = ", ".join(f"{x['joint']}={x['value']:.3f}" for x in v)
            raise MotionError(
                "limits",
                {"violations": v, "t": float(t[k])},
                f"La trayectoria viola los límites articulares en t={t[k]:.2f} s ({names}).",
            )
        tau = None
        tau_info: dict[str, Any] = {}
        if dynamics:
            if self._dyn is None:
                tau_info = {"tau_status": "no_disponible", "tau_missing": self._avail["missing"]}
            else:
                tau = np.array(
                    [self._dyn.inverse(a, b, c) for a, b, c in zip(q, qd, qdd, strict=True)]
                )
                tau_info = {"tau_status": self._avail["status"]}
        tl = self._pack(kind, t, q, qd, qdd, tau)
        sing = [self.chain.singularity(qi)["condition"] for qi in q[:: max(1, len(q) // 40)]]
        worst = max((c for c in sing if c is not None), default=0.0)
        warnings = []
        if any(self.chain.singularity(qi)["singular"] for qi in q[:: max(1, len(q) // 40)]):
            warnings.append("Pasa por (o muy cerca de) una singularidad del Jacobiano de posición.")
        tl.meta.update(
            duration=float(t[-1]),
            speed=float(speed),
            speed_basis=basis,
            peak_qd=np.max(np.abs(qd), axis=0).tolist(),
            peak_qdd=np.max(np.abs(qdd), axis=0).tolist(),
            path_length=float(np.sum(np.linalg.norm(np.diff(tl.p, axis=0), axis=1))),
            max_condition=float(worst),
            warnings=warnings,
            **tau_info,
        )
        if basis == "demo":
            tl.meta["speed_note"] = (
                "Sin vmax definidas: velocidad de demostración (no es un límite del robot)."
            )
        if tau is not None:
            tl.meta["peak_tau"] = np.max(np.abs(tau), axis=0).tolist()
        return tl


def _f(v: float | None) -> str:
    return "?" if v is None else f"{v:.3f}"
