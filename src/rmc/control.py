"""Joint-space controllers: decentralised PD / PID and computed torque.

All controllers output joint-side generalised forces ``tau`` (N·m for the
revolute joints, N for the prismatic joint) and share one interface so the
simulator can treat them uniformly:

* ``n_states``          number of internal states (integrators),
* ``torque(...)``       control law,
* ``state_derivative``  dynamics of the internal states.

Gain design (decentralised controllers)
---------------------------------------
Each joint is treated as an isolated double integrator ``J_i q̈_i = tau_i``
with ``J_i`` the diagonal of ``M(q*) + N² Jm`` at a nominal configuration
``q*``. Coupling, gravity and the configuration dependence of ``M`` are
treated as disturbances. That is the standard textbook approximation; the
simulations quantify how good it is for this robot.

* PD:  ``J s² + Kd s + Kp``          → ``Kp = J ωn²``, ``Kd = 2 ζ J ωn``
* PID: ``J s³ + Kd s² + Kp s + Ki`` with a triple pole at ``-ωn``
  → ``Kd = 3 J ωn``, ``Kp = 3 J ωn²``, ``Ki = J ωn³``
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol

import numpy as np
from numpy.typing import ArrayLike

from .dynamics import ArmDynamics
from .transforms import FloatArray


class Controller(Protocol):
    n_states: int
    name: str

    def torque(
        self,
        q: FloatArray,
        qd: FloatArray,
        q_ref: FloatArray,
        qd_ref: FloatArray,
        qdd_ref: FloatArray,
        z: FloatArray,
    ) -> FloatArray: ...

    def state_derivative(
        self, q: FloatArray, qd: FloatArray, q_ref: FloatArray, qd_ref: FloatArray, z: FloatArray
    ) -> FloatArray: ...


def _diag3(gains: ArrayLike, name: str) -> FloatArray:
    g = np.broadcast_to(np.asarray(gains, dtype=float), (3,)).copy()
    if not np.all(np.isfinite(g)) or np.any(g < 0):
        raise ValueError(f"{name} gains must be finite and non-negative, got {g}")
    return g


@dataclass
class PDController:
    """Decentralised PD: ``tau = Kp e + Kd ė`` (optionally ``+ g(q)``).

    Without gravity compensation the closed loop has a steady-state error
    ``e_ss = Kp⁻¹ g(q_ss)`` whenever gravity loads a joint.
    """

    Kp: FloatArray
    Kd: FloatArray
    gravity_model: ArmDynamics | None = None
    name: str = "PD"
    n_states: int = 0

    def __post_init__(self) -> None:
        self.Kp = _diag3(self.Kp, "Kp")
        self.Kd = _diag3(self.Kd, "Kd")
        if self.gravity_model is not None and self.name == "PD":
            self.name = "PD + gravity compensation"

    def torque(self, q, qd, q_ref, qd_ref, qdd_ref, z):  # noqa: D102
        tau = self.Kp * (q_ref - q) + self.Kd * (qd_ref - qd)
        if self.gravity_model is not None:
            tau = tau + self.gravity_model.gravity_torque(q)
        return tau

    def state_derivative(self, q, qd, q_ref, qd_ref, z):  # noqa: D102
        return np.zeros(0)


@dataclass
class PIDController:
    """Decentralised PID: ``tau = Kp e + Ki ∫e + Kd ė``.

    ``integral_limit`` (optional, per joint, in rad·s or m·s) clamps the
    integrator state as a simple anti-windup measure.
    """

    Kp: FloatArray
    Ki: FloatArray
    Kd: FloatArray
    integral_limit: FloatArray | None = None
    name: str = "PID"
    n_states: int = 3

    def __post_init__(self) -> None:
        self.Kp = _diag3(self.Kp, "Kp")
        self.Ki = _diag3(self.Ki, "Ki")
        self.Kd = _diag3(self.Kd, "Kd")
        if self.integral_limit is not None:
            self.integral_limit = _diag3(self.integral_limit, "integral_limit")

    def torque(self, q, qd, q_ref, qd_ref, qdd_ref, z):  # noqa: D102
        return self.Kp * (q_ref - q) + self.Ki * z + self.Kd * (qd_ref - qd)

    def state_derivative(self, q, qd, q_ref, qd_ref, z):  # noqa: D102
        zdot = q_ref - q
        if self.integral_limit is not None:
            saturated = (np.abs(z) >= self.integral_limit) & (np.sign(zdot) == np.sign(z))
            zdot = np.where(saturated, 0.0, zdot)
        return zdot


@dataclass
class ComputedTorqueController:
    """Computed torque (inverse dynamics) control.

    ``tau = Ma(q) (q̈_ref + Kd ė + Kp e) + C(q, q̇) q̇ + Br q̇ + g(q)``

    With a perfect model the error obeys ``ë + Kd ė + Kp e = 0`` for every
    joint independently. ``model`` may differ from the simulated plant to
    study robustness to parameter errors.
    """

    model: ArmDynamics
    Kp: FloatArray
    Kd: FloatArray
    name: str = "Computed torque"
    n_states: int = 0

    def __post_init__(self) -> None:
        self.Kp = _diag3(self.Kp, "Kp")
        self.Kd = _diag3(self.Kd, "Kd")

    def torque(self, q, qd, q_ref, qd_ref, qdd_ref, z):  # noqa: D102
        v = qdd_ref + self.Kd * (qd_ref - qd) + self.Kp * (q_ref - q)
        return self.model.inverse_dynamics(q, qd, v)

    def state_derivative(self, q, qd, q_ref, qd_ref, z):  # noqa: D102
        return np.zeros(0)


@dataclass(frozen=True)
class DecentralizedGains:
    effective_inertia: FloatArray
    Kp: FloatArray
    Kd: FloatArray
    Ki: FloatArray = field(default_factory=lambda: np.zeros(3))


def effective_inertia(model: ArmDynamics, q_nominal: ArrayLike) -> FloatArray:
    """Diagonal of ``M(q*) + N² Jm`` used for per-joint gain design."""
    return np.diag(model.actuated_mass_matrix(q_nominal)).copy()


def pd_gains(
    model: ArmDynamics, q_nominal: ArrayLike, wn: ArrayLike, zeta: float = 1.0
) -> DecentralizedGains:
    if zeta <= 0:
        raise ValueError("zeta must be positive")
    J = effective_inertia(model, q_nominal)
    wn = _diag3(wn, "wn")
    return DecentralizedGains(J, J * wn**2, 2.0 * zeta * J * wn)


def pid_gains(model: ArmDynamics, q_nominal: ArrayLike, wn: ArrayLike) -> DecentralizedGains:
    J = effective_inertia(model, q_nominal)
    wn = _diag3(wn, "wn")
    return DecentralizedGains(J, 3.0 * J * wn**2, 3.0 * J * wn, J * wn**3)


def computed_torque_gains(wn: ArrayLike, zeta: float = 1.0) -> tuple[FloatArray, FloatArray]:
    """``Kp = ωn²``, ``Kd = 2 ζ ωn`` for the decoupled unit-mass error dynamics."""
    if zeta <= 0:
        raise ValueError("zeta must be positive")
    wn = _diag3(wn, "wn")
    return wn**2, 2.0 * zeta * wn
