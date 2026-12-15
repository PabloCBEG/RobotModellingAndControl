"""Time-domain simulation of the arm (open loop and closed loop).

The state is ``x = [q, q̇, z]`` where ``z`` holds controller states
(integrators). Integration uses SciPy's adaptive ``solve_ivp`` (DOP853 by
default) with tight tolerances, so the numerical error is far below the
physical effects being studied; tolerances are exposed for convergence
studies.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike
from scipy.integrate import solve_ivp

from .control import Controller
from .dynamics import ArmDynamics
from .trajectory import Reference
from .transforms import FloatArray


class SimulationError(RuntimeError):
    """Raised when the integrator fails or the state diverges."""


@dataclass(frozen=True)
class SimulationResult:
    t: FloatArray  # (N,)
    q: FloatArray  # (N, 3)
    qd: FloatArray  # (N, 3)
    qdd: FloatArray  # (N, 3)
    tau: FloatArray  # (N, 3)
    q_ref: FloatArray | None = None
    qd_ref: FloatArray | None = None
    label: str = ""

    @property
    def error(self) -> FloatArray:
        if self.q_ref is None:
            raise ValueError("open-loop result has no reference")
        return self.q_ref - self.q

    def metrics(self) -> dict[str, FloatArray]:
        """Per-joint tracking metrics (rad for joints 1-2, m for joint 3)."""
        e = self.error
        return {
            "max_abs_error": np.max(np.abs(e), axis=0),
            "rms_error": np.sqrt(np.mean(e**2, axis=0)),
            "final_error": e[-1],
            "max_abs_torque": np.max(np.abs(self.tau), axis=0),
        }


@dataclass(frozen=True)
class IntegratorSettings:
    method: str = "DOP853"
    rtol: float = 1e-9
    atol: float = 1e-11
    max_step: float = np.inf


def _integrate(
    rhs: Callable[[float, FloatArray], FloatArray],
    x0: FloatArray,
    t_final: float,
    t_eval: FloatArray,
    settings: IntegratorSettings,
) -> tuple[FloatArray, FloatArray]:
    if t_final <= 0:
        raise ValueError("t_final must be positive")
    try:
        with np.errstate(over="raise", invalid="raise"):
            sol = solve_ivp(
                rhs,
                (0.0, t_final),
                x0,
                method=settings.method,
                t_eval=t_eval,
                rtol=settings.rtol,
                atol=settings.atol,
                max_step=settings.max_step,
            )
    except (FloatingPointError, ValueError, np.linalg.LinAlgError) as exc:
        raise SimulationError(f"integration aborted: {exc}") from exc
    if not sol.success:
        raise SimulationError(f"integration failed: {sol.message}")
    if not np.all(np.isfinite(sol.y)):
        raise SimulationError("state diverged (non-finite values)")
    return sol.t, sol.y.T


def simulate_open_loop(
    plant: ArmDynamics,
    torque: Callable[[float, FloatArray, FloatArray], FloatArray],
    q0: ArrayLike,
    qd0: ArrayLike,
    t_final: float,
    n_samples: int = 1001,
    settings: IntegratorSettings | None = None,
) -> SimulationResult:
    """Integrate ``q̈ = FD(q, q̇, tau(t, q, q̇))``."""
    settings = settings or IntegratorSettings()
    x0 = np.concatenate([np.asarray(q0, float), np.asarray(qd0, float)])

    def rhs(t: float, x: FloatArray) -> FloatArray:
        q, qd = x[:3], x[3:]
        return np.concatenate([qd, plant.forward_dynamics(q, qd, torque(t, q, qd))])

    t_eval = np.linspace(0.0, t_final, n_samples, dtype=np.float64)
    t, X = _integrate(rhs, x0, t_final, t_eval, settings)
    q, qd = X[:, :3], X[:, 3:]
    tau = np.array([torque(ti, qi, qdi) for ti, qi, qdi in zip(t, q, qd, strict=True)])
    qdd = np.array([plant.forward_dynamics(*a) for a in zip(q, qd, tau, strict=True)])
    return SimulationResult(t, q, qd, qdd, tau, label="open loop")


def simulate_closed_loop(
    plant: ArmDynamics,
    controller: Controller,
    reference: Reference,
    t_final: float,
    q0: ArrayLike | None = None,
    qd0: ArrayLike | None = None,
    torque_limit: ArrayLike | None = None,
    n_samples: int = 1001,
    settings: IntegratorSettings | None = None,
) -> SimulationResult:
    """Closed-loop simulation of ``controller`` tracking ``reference``.

    ``q0``/``qd0`` default to the reference at ``t = 0``. ``torque_limit``
    (per joint, optional) saturates the commanded torques symmetrically.
    """
    settings = settings or IntegratorSettings()
    r0 = reference.sample(0.0)
    q0_v = r0[0] if q0 is None else np.asarray(q0, float)
    qd0_v = r0[1] if qd0 is None else np.asarray(qd0, float)
    nz = controller.n_states
    x0 = np.concatenate([q0_v, qd0_v, np.zeros(nz)])
    limit = None if torque_limit is None else np.broadcast_to(np.asarray(torque_limit, float), 3)

    def command(t: float, x: FloatArray) -> tuple[FloatArray, tuple[FloatArray, ...]]:
        q, qd, z = x[:3], x[3:6], x[6:]
        ref = reference.sample(t)
        tau = controller.torque(q, qd, *ref, z)
        if limit is not None:
            tau = np.clip(tau, -limit, limit)
        return tau, ref

    def rhs(t: float, x: FloatArray) -> FloatArray:
        q, qd, z = x[:3], x[3:6], x[6:]
        tau, ref = command(t, x)
        zdot = controller.state_derivative(q, qd, ref[0], ref[1], z)
        return np.concatenate([qd, plant.forward_dynamics(q, qd, tau), zdot])

    t_eval = np.linspace(0.0, t_final, n_samples, dtype=np.float64)
    t, X = _integrate(rhs, x0, t_final, t_eval, settings)
    taus, q_ref, qd_ref, qdd = [], [], [], []
    for ti, xi in zip(t, X, strict=True):
        tau, ref = command(ti, xi)
        taus.append(tau)
        q_ref.append(ref[0])
        qd_ref.append(ref[1])
        qdd.append(plant.forward_dynamics(xi[:3], xi[3:6], tau))
    return SimulationResult(
        t,
        X[:, :3],
        X[:, 3:6],
        np.array(qdd),
        np.array(taus),
        np.array(q_ref),
        np.array(qd_ref),
        label=controller.name,
    )
