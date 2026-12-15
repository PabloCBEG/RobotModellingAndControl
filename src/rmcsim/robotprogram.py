"""Robot-independent programming API for the generic builder.

Programs are ordinary Python written against ``arm`` (motion commands, state), ``kin``
(the generic :class:`rmc.robot.Chain`) and ``dyn`` (:class:`rmc.robot.Dynamics`, or an
object that explains what data is missing). The sandbox, step recorder and resource
limits are exactly those of :mod:`rmcsim.program`; only the robot behind ``arm`` changes.

Nothing here assumes a topology: ``arm.dof``, ``arm.joint_names`` and ``arm.limits``
describe whichever robot was loaded. Moves that cannot be executed raise
:class:`rmc.robot.motion.MotionError` (also reachable as ``TargetError``), whose
``category`` is ``limits`` / ``no_convergence`` / ``singular`` / ``request``.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np

import rmc
from rmc.robot import Chain, Dynamics, Robot, dynamics_availability
from rmc.robot.motion import MotionError, RobotPlanner, Timeline
from rmc.transforms import matrix_to_euler_zxz

from .program import Recorder, execute_traced, safe_namespace

EXAMPLES_DIR = Path(__file__).parent / "examples_generic"
STATUS = {"REACHABLE": "reachable", "LIMITS": "limits", "NO_CONVERGENCE": "no_convergence"}


class _NoDynamics:
    """Stands in for ``dyn`` when the model lacks physical data: explains instead of guessing."""

    def __init__(self, missing: list[str]) -> None:
        self._missing = missing

    def __getattr__(self, name: str) -> Any:
        raise RuntimeError(
            "dinámica no disponible; faltan: "
            + ", ".join(self._missing or ["articulaciones móviles"])
        )


class RobotArm:
    """The ``arm`` object seen by programs (same verbs as the RRP simulator)."""

    def __init__(self, chain: Chain, planner: RobotPlanner, rec: Recorder, q0: Any) -> None:
        self._chain, self._planner, self._rec = chain, planner, rec
        self._q = chain.check_q(chain.home if q0 is None else q0).copy()
        self._speed = 1.0
        self._dynamic = False
        self.kin = chain

    # -- state -----------------------------------------------------------------
    @property
    def q(self) -> np.ndarray:
        return self._q.copy()

    @property
    def dof(self) -> int:
        return self._chain.n

    @property
    def joint_names(self) -> list[str]:
        return [i.id for i in self._chain.moving]

    @property
    def limits(self) -> list[tuple[float | None, float | None]]:
        """``(lower, upper)`` per joint; ``None`` where the robot defines no limit."""
        return [(i.lower, i.upper) for i in self._chain.moving]

    @property
    def home_q(self) -> np.ndarray:
        return self._chain.home.copy()

    def position(self) -> np.ndarray:
        return self._chain.position(self._q)

    def pose(self) -> np.ndarray:
        """4×4 homogeneous transform of the tip frame in the world frame."""
        return self._chain.forward(self._q)

    def orientation(self) -> np.ndarray:
        """ZXZ Euler angles ``(phi, theta, psi)`` of the tip frame."""
        return matrix_to_euler_zxz(self.pose()[:3, :3])[0]

    def jacobian(self, q: Any = None) -> np.ndarray:
        return self._chain.jacobian(self._q if q is None else q)

    # -- settings -----------------------------------------------------------------
    def set_speed(self, fraction: float) -> None:
        self._speed = min(max(float(fraction), 0.01), 1.0)

    def set_mode(self, mode: str) -> None:
        if mode not in ("kinematic", "dynamic"):
            raise ValueError("mode must be 'kinematic' or 'dynamic'")
        self._dynamic = mode == "dynamic"

    # -- motion -------------------------------------------------------------------
    def _run(self, label: str, fn: Any) -> None:
        def go() -> Timeline:
            tl = fn()
            self._q = tl.q[-1].copy()
            return tl

        self._rec.motion(label, go)

    def move_j(self, q: Any, speed: float | None = None, duration: float | None = None) -> None:
        q = np.asarray(q, dtype=float)
        self._run(
            f"move_j({np.round(q, 3).tolist()})",
            lambda: self._planner.joint_move(
                self._q, q, speed or self._speed, duration, self._dynamic
            ),
        )

    def move_to(self, p: Any, speed: float | None = None, duration: float | None = None) -> None:
        p = np.asarray(p, dtype=float)
        self._run(
            f"move_to({np.round(p, 3).tolist()})",
            lambda: self._planner.joint_move_to_point(
                self._q, p, speed or self._speed, duration, self._dynamic
            ),
        )

    def move_l(self, p: Any, speed: float | None = None, duration: float | None = None) -> None:
        p = np.asarray(p, dtype=float)
        self._run(
            f"move_l({np.round(p, 3).tolist()})",
            lambda: self._planner.linear_move(
                self._q, p, speed or self._speed, duration, self._dynamic
            ),
        )

    def move_path(self, points: Any, linear: bool = True, speed: float | None = None) -> None:
        for pt in points:
            (self.move_l if linear else self.move_to)(pt, speed)

    def home(self, speed: float | None = None) -> None:
        self.move_j(self._chain.home, speed)

    def wait(self, seconds: float) -> None:
        self._run(f"wait({seconds})", lambda: self._planner.wait(self._q, seconds))

    def mark(self, label: str = "") -> None:
        self._rec.event(
            {"type": "mark", "label": str(label), "p": self.position().round(6).tolist()}
        )

    def well_conditioned(self, n: int = 400, seed: int = 0) -> np.ndarray:
        """A configuration near home with the best Jacobian conditioning (not singular).

        Samples joint values inside the defined limits, or within ±1 rad / ±0.1 m of home
        where a limit is undefined (a *sampling* choice, not a limit), and returns the one
        with the largest manipulability ``Π σ_i`` of the position Jacobian.
        """
        rng = np.random.default_rng(seed)
        home = self._chain.home
        span = np.array([0.1 if i.type == "P" else 1.0 for i in self._chain.moving])
        lo = np.where(
            np.isnan(self._chain.lower), home - span, np.maximum(self._chain.lower, home - 3 * span)
        )
        hi = np.where(
            np.isnan(self._chain.upper), home + span, np.minimum(self._chain.upper, home + 3 * span)
        )
        best, best_m = home.copy(), -1.0
        for q in rng.uniform(lo, hi, size=(n, self._chain.n)):
            m = self._chain.singularity(q)["manipulability"] or 0.0
            if m > best_m:
                best, best_m = q, m
        return best

    # -- inverse kinematics helpers ----------------------------------------------------
    def ik(self, p: Any, rotation: Any = None) -> list[np.ndarray]:
        """IK solutions inside the defined limits (numeric; empty list if none found)."""
        res = self._chain.inverse(p, self._q, target_rotation=rotation, restarts=8)
        return [np.array(s["q"]) for s in res["solutions"]]

    def check(self, p: Any) -> str:
        """``"reachable"``, ``"limits"`` or ``"no_convergence"`` (not a proof of unreachable)."""
        return str(self._chain.inverse(p, self._q, restarts=8)["status"])


def run_robot_program(code: str, robot: Robot, q0: list[float] | None = None) -> dict[str, Any]:
    """Run ``code`` against ``robot`` and return the recorded events (see :mod:`rmcsim.program`)."""
    chain = Chain(robot)  # raises for invalid structures: the caller reports it
    planner = RobotPlanner(chain)
    rec = Recorder(None)
    arm = RobotArm(chain, planner, rec, q0)
    rec.arm = arm
    avail = dynamics_availability(robot)
    ns = safe_namespace(rec)
    ns.update(
        {
            "arm": arm,
            "kin": chain,
            "dyn": Dynamics(robot) if avail["dynamics"] else _NoDynamics(avail["missing"]),
            "np": np,
            "math": math,
            "rmc": rmc,
            "MotionError": MotionError,
            "TargetError": MotionError,
            "REACHABLE": "reachable",
            "LIMITS": "limits",
            "NO_CONVERGENCE": "no_convergence",
        }
    )
    return execute_traced(code, rec, ns, lambda: arm.q.tolist(), (MotionError,))


def generic_examples() -> list[dict[str, str]]:
    out = []
    for path in sorted(EXAMPLES_DIR.glob("*.py")):
        text = path.read_text(encoding="utf-8")
        title = text.splitlines()[0].lstrip("# ").strip() if text else path.stem
        out.append({"id": path.stem, "title": title, "code": text})
    return out
