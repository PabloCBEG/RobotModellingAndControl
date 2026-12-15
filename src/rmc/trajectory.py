"""Reference trajectory generation in joint and Cartesian space.

A *reference* is any object with ``sample(t) -> (q, qd, qdd)`` returning
``(3,)`` arrays; controllers and the simulator only depend on that interface.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol

import numpy as np
from numpy.typing import ArrayLike

from .kinematics import ArmKinematics, WorkspaceError
from .transforms import FloatArray


class Reference(Protocol):
    @property
    def duration(self) -> float: ...

    def sample(self, t: float) -> tuple[FloatArray, FloatArray, FloatArray]: ...


@dataclass(frozen=True)
class QuinticTimeScaling:
    """``s(t) = 10τ³ - 15τ⁴ + 6τ⁵``, ``τ = t/T``: rest-to-rest, zero end accelerations.

    Peak values: ``ṡ_max = 1.875/T`` (at ``τ = 0.5``),
    ``|s̈|_max = 10/(√3 T²) ≈ 5.7735/T²``.
    """

    duration: float

    def __post_init__(self) -> None:
        if not np.isfinite(self.duration) or self.duration <= 0:
            raise ValueError("duration must be positive")

    def __call__(self, t: ArrayLike) -> tuple[FloatArray, FloatArray, FloatArray]:
        T = self.duration
        tau = np.clip(np.asarray(t, dtype=float) / T, 0.0, 1.0)
        s = tau**3 * (10 - 15 * tau + 6 * tau**2)
        sd = 30 * tau**2 * (1 - tau) ** 2 / T
        sdd = 60 * tau * (1 - tau) * (1 - 2 * tau) / T**2
        return s, sd, sdd


@dataclass(frozen=True)
class JointQuintic:
    """Straight line in joint space with quintic timing (holds ``qf`` after ``T``)."""

    q0: FloatArray
    qf: FloatArray
    duration: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "q0", np.asarray(self.q0, dtype=float).reshape(3))
        object.__setattr__(self, "qf", np.asarray(self.qf, dtype=float).reshape(3))
        QuinticTimeScaling(self.duration)  # validates duration

    def sample(self, t: float) -> tuple[FloatArray, FloatArray, FloatArray]:
        s, sd, sdd = QuinticTimeScaling(self.duration)(t)
        delta = self.qf - self.q0
        return self.q0 + s * delta, sd * delta, sdd * delta


@dataclass(frozen=True)
class CartesianPath:
    """Geometric path ``p(u)``, ``u ∈ [0, 1]``, with first and second derivatives."""

    position: Callable[[FloatArray], FloatArray]
    first: Callable[[FloatArray], FloatArray]
    second: Callable[[FloatArray], FloatArray]

    @staticmethod
    def line(p0: ArrayLike, p1: ArrayLike) -> CartesianPath:
        a = np.asarray(p0, dtype=float)
        delta = np.asarray(p1, dtype=float) - a

        def pos(u: FloatArray) -> FloatArray:
            return a + np.multiply.outer(np.asarray(u, float), delta)

        return CartesianPath(
            pos,
            lambda u: np.broadcast_to(delta, np.shape(u) + (3,)).copy(),
            lambda u: np.zeros(np.shape(u) + (3,)),
        )

    @staticmethod
    def circle_xy(center: ArrayLike, radius: float, start_angle: float = 0.0) -> CartesianPath:
        """Full circle in a plane parallel to ``X_B Y_B`` (constant z)."""
        if radius <= 0:
            raise ValueError("radius must be positive")
        c = np.asarray(center, dtype=float)
        two_pi = 2 * np.pi

        def pos(u: FloatArray) -> FloatArray:
            a = start_angle + two_pi * np.asarray(u, float)
            return np.stack(
                [c[0] + radius * np.cos(a), c[1] + radius * np.sin(a), np.full_like(a, c[2])],
                axis=-1,
            )

        def first(u: FloatArray) -> FloatArray:
            a = start_angle + two_pi * np.asarray(u, float)
            k = two_pi * radius
            return np.stack([-k * np.sin(a), k * np.cos(a), np.zeros_like(a)], axis=-1)

        def second(u: FloatArray) -> FloatArray:
            a = start_angle + two_pi * np.asarray(u, float)
            k = two_pi**2 * radius
            return np.stack([-k * np.cos(a), -k * np.sin(a), np.zeros_like(a)], axis=-1)

        return CartesianPath(pos, first, second)


def ik_along_path(
    kin: ArmKinematics, points: ArrayLike, q_start: ArrayLike, max_step: float = 0.5
) -> FloatArray:
    """Continuous joint trajectory through Cartesian ``points`` (``(N, 3)``).

    Each point takes the IK branch closest to the previous solution. Raises
    :class:`WorkspaceError` if a point is unreachable or if the solution
    jumps by more than ``max_step`` (rad or m) between consecutive samples,
    which indicates a branch switch at a singularity or a too-coarse sampling.
    """
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    q = np.empty_like(pts)
    q_prev = np.asarray(q_start, dtype=float)
    for k, p in enumerate(pts):
        q[k] = kin.inverse_nearest(p, q_prev)
        jump = float(np.max(np.abs(q[k] - q_prev)))
        if k > 0 and jump > max_step:
            raise WorkspaceError(f"IK branch discontinuity at sample {k} (|Δq| = {jump:.3f})")
        q_prev = q[k]
    return q


@dataclass
class CartesianReference:
    """Cartesian path followed with quintic timing, converted to joint space.

    Joint velocities/accelerations use the analytic Jacobian::

        q̇ = J⁻¹ ṗ,   q̈ = J⁻¹ (p̈ - J̇ q̇)

    where ``J̇ q̇`` is evaluated by a central difference of ``J`` along ``q̇``
    (step 1e-6 s, error O(h²)).
    """

    kin: ArmKinematics
    path: CartesianPath
    duration: float
    q_start: FloatArray

    def __post_init__(self) -> None:
        self._timing = QuinticTimeScaling(self.duration)
        self.q_start = np.asarray(self.q_start, dtype=float)
        # Solve the whole path once on a dense grid: fails early if any point
        # is unreachable, and fixes the IK branch so that sample() is a pure
        # function of t (the integrator may evaluate times out of order).
        self._u_grid = np.linspace(0.0, 1.0, 721, dtype=np.float64)
        self._q_grid = ik_along_path(self.kin, self.path.position(self._u_grid), self.q_start)

    def sample(self, t: float) -> tuple[FloatArray, FloatArray, FloatArray]:
        u, ud, udd = self._timing(t)
        p = self.path.position(u)
        dp = self.path.first(u)
        ddp = self.path.second(u)
        pd = dp * ud
        pdd = ddp * ud**2 + dp * udd
        q_hint = np.array([np.interp(u, self._u_grid, self._q_grid[:, j]) for j in range(3)])
        q = self.kin.inverse_nearest(p, q_hint)
        Jinv = self.kin.inverse_jacobian(q)
        qd = Jinv @ pd
        h = 1e-6
        Jdot_qd = (self.kin.jacobian(q + h * qd) - self.kin.jacobian(q - h * qd)) / (2 * h) @ qd
        qdd = Jinv @ (pdd - Jdot_qd)
        return q, qd, qdd


def cartesian_increment_goal(
    kin: ArmKinematics, q_start: ArrayLike, increment: ArrayLike
) -> FloatArray:
    """Joint goal reaching ``FK(q_start) + increment`` on the nearest IK branch."""
    q_start = np.asarray(q_start, dtype=float)
    target = kin.position(q_start) + np.asarray(increment, dtype=float)
    return kin.inverse_nearest(target, q_start)
