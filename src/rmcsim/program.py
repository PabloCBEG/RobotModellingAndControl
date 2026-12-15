"""Run a student program against the arm and record what happened.

Programs are ordinary **Python** (the language of the repository's ``rmc``
package) written against three objects:

* ``kin`` / ``dyn``: the real :class:`rmc.ArmKinematics` / :class:`rmc.ArmDynamics`
  (``kin.position(q)``, ``kin.inverse(p)``, ``kin.jacobian(q)``, ...);
* ``arm``: motion commands of the simulator layer (:class:`ProgramArm`).

The program is executed once, line by line under ``sys.settrace``; every line
event (with a snapshot of the variables) and every motion (a sampled
:class:`~rmcsim.motion.Timeline`) is recorded. The browser then *plays back*
that event list, which gives pause / resume / step / stop and "active line"
highlighting without a second implementation of anything.

.. warning::
   Student code is executed in the server process with a restricted set of
   builtins and imports. That prevents accidents, **not** attacks: run the
   server only on ``127.0.0.1`` (the default) and never expose it.
"""

from __future__ import annotations

import builtins
import math
import sys
import time
import traceback
from collections.abc import Callable
from typing import Any

import numpy as np

import rmc
from rmc.dynamics import ArmDynamics
from rmc.kinematics import ArmKinematics
from rmc.transforms import matrix_to_euler_zxz

from . import targets
from .config import SimConfig
from .hal import Arm, VirtualDriver
from .targets import TargetError

PROGRAM_FILE = "<programa>"
MAX_LINE_EVENTS = 20_000  # recorded line events (execution continues beyond this)
MAX_STEPS = 400_000  # executed lines before the run is aborted
MAX_WALL_SECONDS = 20.0
MAX_MOTIONS = 3_000
MAX_SIM_SECONDS = 3_600.0

_ALLOWED_IMPORTS = ("math", "numpy", "rmc", "rmcsim", "dataclasses", "itertools", "functools")
_SAFE_BUILTINS = (
    "abs all any bool dict enumerate float int len list map filter max min pow range "
    "reversed round set sorted str sum tuple zip isinstance repr divmod complex slice "
    "Exception ValueError TypeError ArithmeticError ZeroDivisionError IndexError KeyError "
    "StopIteration RuntimeError AssertionError NotImplementedError True False None "
    "__build_class__ object property staticmethod classmethod super type"
).split()


class ProgramStopError(Exception):
    """Raised inside the program when a resource limit is hit."""


def _restricted_import(name: str, globals=None, locals=None, fromlist=(), level=0):  # noqa: A002
    if level != 0 or name.split(".")[0] not in _ALLOWED_IMPORTS:
        raise ImportError(f"importar '{name}' no está permitido en el simulador")
    return builtins.__import__(name, globals, locals, fromlist, level)


class ProgramArm:
    """The ``arm`` object seen by student programs."""

    def __init__(self, arm: Arm, recorder: Recorder) -> None:
        self._arm, self._rec = arm, recorder
        self.kin, self.cfg = arm.kin, arm.cfg

    # -- state ----------------------------------------------------------------
    @property
    def q(self) -> np.ndarray:
        """Current joint vector ``(q1, q2, q3)`` [rad, rad, m]."""
        return self._arm.q

    def position(self) -> np.ndarray:
        """Cartesian position of the end point (frame 3 origin) in the base frame."""
        return self.kin.position(self.q)

    def orientation(self) -> np.ndarray:
        """ZXZ Euler angles ``(phi, theta, psi)`` of frame 3 (as in the course brief)."""
        T = self.kin.chain.end_transform(self.q)
        return matrix_to_euler_zxz(T[:3, :3])[0]

    def jacobian(self, q=None) -> np.ndarray:
        return self.kin.jacobian(self.q if q is None else q)

    @property
    def limits(self) -> list[tuple[float, float]]:
        return [(j.lower, j.upper) for j in self.cfg.joints]

    # -- settings ------------------------------------------------------------
    def set_speed(self, fraction: float) -> None:
        """Fraction (0.01-1) of the maximum joint speeds used by following moves."""
        self._arm.speed = min(max(float(fraction), 0.01), 1.0)

    def set_mode(self, mode: str) -> None:
        """``"kinematic"`` (default) or ``"dynamic"`` (replayed on the dynamic model)."""
        if mode not in ("kinematic", "dynamic"):
            raise ValueError("mode must be 'kinematic' or 'dynamic'")
        self._arm.mode = mode

    # -- motion ---------------------------------------------------------------
    def move_j(self, q, speed: float | None = None) -> None:
        """Joint-space move: every joint goes straight (in q) to ``q``."""
        q = np.asarray(q, dtype=float)
        self._rec.motion(
            f"move_j({np.round(q, 3).tolist()})", lambda: self._arm.move_joints(q, speed)
        )

    def move_to(self, p, speed: float | None = None) -> None:
        """Move to point ``p`` interpolating in joint space (IK branch nearest to q)."""
        p = np.asarray(p, dtype=float)

        def go():
            q, _ = targets.best_joint_solution(self.kin, self.cfg, p, self.q)
            return self._arm.move_joints(q, speed)

        self._rec.motion(f"move_to({np.round(p, 3).tolist()})", go)

    def move_l(self, p, speed: float | None = None) -> None:
        """Straight-line move of the end point to ``p`` (Cartesian interpolation)."""
        p = np.asarray(p, dtype=float)
        self._rec.motion(
            f"move_l({np.round(p, 3).tolist()})", lambda: self._arm.move_linear(p, speed)
        )

    def move_path(self, points, linear: bool = True, speed: float | None = None) -> None:
        """Visit ``points`` in order; ``linear`` selects Cartesian or joint interpolation."""
        for pt in points:
            (self.move_l if linear else self.move_to)(pt, speed)

    def home(self, speed: float | None = None) -> None:
        self.move_j(self.cfg.home, speed)

    def wait(self, seconds: float) -> None:
        self._rec.motion(f"wait({seconds})", lambda: self._arm.wait(seconds))

    def mark(self, label: str = "") -> None:
        """Drop a labelled marker at the current end-point position."""
        self._rec.event(
            {"type": "mark", "label": str(label), "p": self.position().round(6).tolist()}
        )

    # -- inverse kinematics helpers --------------------------------------------
    def ik(self, p) -> list[np.ndarray]:
        """All *admissible* IK solutions for ``p`` (within limits, not singular)."""
        info = targets.classify_target(self.kin, self.cfg, p, self.q)
        return [np.array(s["q"]) for s in info["solutions"] if s["admissible"]]

    def check(self, p) -> str:
        """``"reachable"``, ``"unreachable"``, ``"limits"`` or ``"singular"``."""
        return targets.classify_target(self.kin, self.cfg, p, self.q)["status"]


class Recorder:
    def __init__(self, arm: Any) -> None:
        self.arm = arm
        self.events: list[dict[str, Any]] = []
        self.line = 0
        self.t = 0.0
        self.n_motions = 0
        self.truncated = False
        self.n_lines = 0

    def event(self, ev: dict[str, Any]) -> None:
        ev.setdefault("line", self.line)
        self.events.append(ev)

    def motion(self, label: str, fn) -> None:
        self.n_motions += 1
        if self.n_motions > MAX_MOTIONS:
            raise ProgramStopError(f"demasiados movimientos (máximo {MAX_MOTIONS})")
        tl = fn()
        if tl.duration == 0.0:
            return
        self.t += tl.duration
        if self.t > MAX_SIM_SECONDS:
            raise ProgramStopError("tiempo simulado excesivo")
        js = tl.to_json(5)
        js.update(
            {"type": "motion", "label": label, "line": self.line, "t_start": self.t - tl.duration}
        )
        self.events.append(js)


def _simple(v: Any, depth: int = 0) -> Any:
    if isinstance(v, (bool, int, str)) or v is None:
        return v if not isinstance(v, str) else v[:60]
    if isinstance(v, (float, np.floating)):
        return None if not math.isfinite(float(v)) else round(float(v), 6)
    if isinstance(v, np.integer):
        return int(v)
    if isinstance(v, np.ndarray) and v.size <= 16 and v.dtype.kind in "fiub":
        return np.round(v.astype(float), 6).tolist() if v.dtype.kind == "f" else v.tolist()
    if isinstance(v, (list, tuple)) and len(v) <= 16 and depth < 2:
        out = [_simple(x, depth + 1) for x in v]
        return out if all(o is not _SKIP for o in out) else _SKIP
    return _SKIP


_SKIP = object()


def _snapshot(ns: dict[str, Any], hidden: set[str]) -> dict[str, Any]:
    out = {}
    for k, v in list(ns.items()):
        if k.startswith("_") or k in hidden:
            continue
        s = _simple(v)
        if s is not _SKIP:
            out[k] = s
    return out


def safe_namespace(rec: Recorder) -> dict[str, Any]:
    """Restricted ``__builtins__`` + ``print`` bound to the recorder (shared by all runners)."""

    def _print(*args, **kw):
        rec.event({"type": "print", "text": " ".join(str(a) for a in args)[:500]})

    safe = {n: getattr(builtins, n) for n in _SAFE_BUILTINS if hasattr(builtins, n)}
    safe.update(print=_print, __import__=_restricted_import, __name__="__programa__")
    return {"__builtins__": safe, "__name__": "__programa__"}


def execute_traced(
    code: str,
    rec: Recorder,
    ns: dict[str, Any],
    final_q: Callable[[], list[float]],
    error_types: tuple[type[BaseException], ...] = (TargetError,),
) -> dict[str, Any]:
    """Compile and run ``code`` in ``ns`` line by line, recording events into ``rec``.

    ``error_types`` are the *expected* motion errors (carry ``category`` and ``info``);
    anything else a program raises is reported as a Python error. Resource limits apply.
    """
    started = time.monotonic()
    steps = 0
    try:
        compiled = compile(code, PROGRAM_FILE, "exec")
    except SyntaxError as exc:
        return {
            "ok": False,
            "events": [
                {
                    "type": "error",
                    "line": exc.lineno or 1,
                    "category": "syntax",
                    "message": f"Error de sintaxis: {exc.msg}",
                }
            ],
            "final_q": final_q(),
            "total_time": 0.0,
        }
    hidden = set(ns)

    def tracer(frame, event, arg):
        nonlocal steps
        if frame.f_code.co_filename != PROGRAM_FILE:
            return None
        if event == "line":
            steps += 1
            rec.line = frame.f_lineno
            if steps > MAX_STEPS:
                raise ProgramStopError(
                    f"límite de {MAX_STEPS} instrucciones superado (¿bucle infinito?)"
                )
            if steps % 500 == 0 and time.monotonic() - started > MAX_WALL_SECONDS:
                raise ProgramStopError(f"tiempo de cálculo superior a {MAX_WALL_SECONDS:.0f} s")
            if rec.n_lines < MAX_LINE_EVENTS:
                rec.n_lines += 1
                rec.events.append(
                    {
                        "type": "line",
                        "line": frame.f_lineno,
                        "vars": _snapshot(frame.f_locals, hidden),
                    }
                )
            else:
                rec.truncated = True
        return tracer

    ok = True
    old = sys.gettrace()
    sys.settrace(tracer)
    try:
        exec(compiled, ns)  # noqa: S102 - local teaching tool, see module docstring
    except error_types as exc:
        ok = False
        info = getattr(exc, "info", None)
        rec.event(
            {
                "type": "error",
                "category": getattr(exc, "category", "python"),
                "message": str(exc),
                "line": _user_line(exc) or rec.line,
                "violations": info.get("violations", []) if isinstance(info, dict) else [],
            }
        )
    except ProgramStopError as exc:
        ok = False
        rec.event({"type": "error", "category": "limit", "message": str(exc), "line": rec.line})
    except Exception as exc:  # noqa: BLE001 - everything a student can raise is reported
        ok = False
        rec.event(
            {
                "type": "error",
                "category": "python",
                "line": _user_line(exc) or rec.line,
                "message": f"{type(exc).__name__}: {exc}",
            }
        )
    finally:
        sys.settrace(old)
    rec.events.append({"type": "end", "line": rec.line, "vars": _snapshot(ns, hidden)})
    return {
        "ok": ok,
        "events": rec.events,
        "final_q": final_q(),
        "total_time": rec.t,
        "truncated": rec.truncated,
        "n_motions": rec.n_motions,
    }


def run_program(
    code: str,
    kin: ArmKinematics,
    dyn: ArmDynamics,
    cfg: SimConfig,
    q0: list[float] | None = None,
) -> dict[str, Any]:
    """Execute ``code`` and return ``{"events": [...], "ok": bool, ...}``."""
    arm = Arm(kin, dyn, cfg, VirtualDriver(cfg, q0))
    rec = Recorder(arm)
    ns = safe_namespace(rec)
    ns.update(
        {
            "arm": ProgramArm(arm, rec),
            "kin": kin,
            "dyn": dyn,
            "np": np,
            "math": math,
            "rmc": rmc,
            "TargetError": TargetError,
            "REACHABLE": targets.REACHABLE,
            "UNREACHABLE": targets.UNREACHABLE,
            "LIMITS": targets.LIMITS,
            "SINGULAR": targets.SINGULAR,
        }
    )
    return execute_traced(code, rec, ns, lambda: arm.q.tolist(), (TargetError,))


def _user_line(exc: BaseException) -> int | None:
    line = None
    for fs in traceback.extract_tb(exc.__traceback__):
        if fs.filename == PROGRAM_FILE:
            line = fs.lineno
    return line
