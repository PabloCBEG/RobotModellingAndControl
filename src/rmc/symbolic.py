"""Symbolic derivations (requires ``sympy``).

Two purposes:

1. Produce the closed-form expressions requested by the coursework (forward
   kinematics, Jacobian and its determinant) directly from the DH table, so
   they are derived rather than hand-copied.
2. Provide an *independent* Euler-Lagrange derivation of the dynamic model
   (energy-based, with angular velocities obtained from ``Ṙ Rᵀ``) used to
   verify the numerical Newton-Euler implementation in :mod:`rmc.dynamics`.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

try:
    import sympy as sp
except ImportError as exc:  # pragma: no cover - exercised only without sympy
    raise ImportError("rmc.symbolic requires sympy: pip install 'rmc[symbolic]'") from exc

from .parameters import RobotParameters

q1, q2, q3 = sp.symbols("q1 q2 q3", real=True)
qd1, qd2, qd3 = sp.symbols("qd1 qd2 qd3", real=True)
L0, L1, L2, L3A, L3B = sp.symbols("L0 L1 L2 L3A L3B", positive=True)
Q = sp.Matrix([q1, q2, q3])
QD = sp.Matrix([qd1, qd2, qd3])


def dh(theta: sp.Expr, d: sp.Expr, a: sp.Expr, alpha: sp.Expr) -> sp.Matrix:
    ct, st, ca, sa = sp.cos(theta), sp.sin(theta), sp.cos(alpha), sp.sin(alpha)
    return sp.Matrix(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0, sa, ca, d],
            [0, 0, 0, 1],
        ]
    )


def arm_frames() -> list[sp.Matrix]:
    """Symbolic ``[T_B0, T_B1, T_B2, T_B3]`` of the 3-DOF arm."""
    half_pi = sp.pi / 2
    T = [dh(half_pi, L0, 0, half_pi)]
    T.append(T[-1] * dh(q1 + half_pi, 0, 0, -half_pi))
    T.append(T[-1] * dh(q2, L1, L2, -half_pi))
    T.append(T[-1] * dh(half_pi, L3A + q3, -L3B, 0))
    return T


def forward_kinematics() -> sp.Matrix:
    """Symbolic end-point position ``(x, y, z)`` of frame 3."""
    return sp.simplify(arm_frames()[-1][:3, 3])


def jacobian() -> tuple[sp.Matrix, sp.Expr]:
    """Symbolic linear-velocity Jacobian and its factored determinant."""
    p = forward_kinematics()
    J = sp.simplify(p.jacobian(Q))
    return J, sp.factor(sp.simplify(J.det()))


def inverse_jacobian() -> sp.Matrix:
    """Symbolic ``J⁻¹`` (adjugate / determinant), valid away from singularities."""
    J, det = jacobian()
    return sp.simplify(J.adjugate() / det)


@dataclass(frozen=True)
class LagrangeModel:
    """Numerical callables generated from the symbolic Lagrangian model."""

    mass_matrix: Callable[[np.ndarray], np.ndarray]
    gravity: Callable[[np.ndarray], np.ndarray]
    coriolis: Callable[[np.ndarray, np.ndarray], np.ndarray]


def lagrange_model(params: RobotParameters | None = None) -> LagrangeModel:
    """Euler-Lagrange model of the rigid arm (no drives), lambdified to NumPy.

    ``M = Σ mᵢ Jvᵢᵀ Jvᵢ + Jωᵢᵀ Rᵢ Iᵢ Rᵢᵀ Jωᵢ``, ``g = ∂V/∂q`` and
    ``C`` from Christoffel symbols of the first kind.
    """
    params = params or RobotParameters()
    dim = params.dimensions
    subs = {L0: dim.L0, L1: dim.L1, L2: dim.L2, L3A: dim.L3A, L3B: dim.L3B}
    frames = [T.subs(subs) for T in arm_frames()]
    bodies = params.link_mass_properties()
    g = params.gravity

    M = sp.zeros(3, 3)
    V = sp.Integer(0)
    for i, body in enumerate(bodies):
        T = frames[i + 1]
        R = T[:3, :3]
        com = T[:3, 3] + R * sp.Matrix(body.com.tolist())
        Jv = com.jacobian(Q)
        # angular velocity: skew(ω) = Ṙ Rᵀ, Ṙ = Σ_k ∂R/∂q_k q̇_k
        Jw = sp.zeros(3, 3)
        for k in range(3):
            W = sp.simplify(R.diff(Q[k]) * R.T)
            Jw[:, k] = sp.Matrix([W[2, 1], W[0, 2], W[1, 0]])
        I_world = R * sp.Matrix(body.inertia.tolist()) * R.T
        M += body.mass * Jv.T * Jv + Jw.T * I_world * Jw
        V += body.mass * g * com[2]

    G = sp.Matrix([V.diff(qk) for qk in Q])
    C = sp.zeros(3, 3)
    for i in range(3):
        for j in range(3):
            C[i, j] = sum(
                sp.Rational(1, 2) * (M[i, j].diff(Q[k]) + M[i, k].diff(Q[j]) - M[j, k].diff(Q[i]))
                * QD[k]
                for k in range(3)
            )

    args_q = list(Q)
    args_qd = list(QD)
    f_M = sp.lambdify(args_q, M, "numpy")
    f_G = sp.lambdify(args_q, G, "numpy")
    f_C = sp.lambdify(args_q + args_qd, C, "numpy")

    def _q(q: np.ndarray) -> list[float]:
        return [float(v) for v in np.asarray(q, float).reshape(3)]

    return LagrangeModel(
        mass_matrix=lambda q: np.array(f_M(*_q(q)), dtype=float),
        gravity=lambda q: np.array(f_G(*_q(q)), dtype=float).reshape(3),
        coriolis=lambda q, qd: np.array(f_C(*_q(q), *_q(qd)), dtype=float),
    )
