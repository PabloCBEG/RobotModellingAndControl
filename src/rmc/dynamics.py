"""Rigid-body dynamics of the RRP arm with geared drives.

Equation of motion (joint side)::

    tau = (M(q) + Jr) q̈ + C(q, q̇) q̇ + Br q̇ + g(q)

* ``M(q)``  rigid-body mass matrix of links 1-3,
* ``Jr = diag(N² Jm)`` rotor inertia reflected through the gearboxes,
* ``C q̇``   Coriolis/centripetal terms,
* ``Br = diag(N² Bm)`` viscous friction reflected to the joint side,
* ``g(q)``  gravity load, gravity acting along ``-z_B``.

Everything is computed with a recursive Newton-Euler algorithm (RNEA)
written directly in the base frame. ``M`` is obtained column by column from
RNEA with unit accelerations. The formulation is cross-checked in the test
suite against an independent symbolic Euler-Lagrange derivation
(:mod:`rmc.symbolic`) and against energy conservation.

Note on joint 3 (prismatic)
---------------------------
The course data gives joint 3 a rotary motor with reduction ``N3 = 20``.
For a prismatic joint the reflected inertia ``N² Jm`` only has units of mass
if ``N`` is interpreted in rad/m (e.g. a screw drive). This package keeps the
course values and that interpretation; see ``docs/VALIDATION.md``.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import cast

import numpy as np
from numpy.typing import ArrayLike

from .kinematics import JointType, arm_chain
from .parameters import RobotParameters
from .transforms import FloatArray

Vec = tuple[float, float, float]
_Mat3 = tuple[Vec, Vec, Vec]


def _cross(a: Vec, b: Vec) -> Vec:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _add(*vs: Vec) -> Vec:
    return (sum(v[0] for v in vs), sum(v[1] for v in vs), sum(v[2] for v in vs))


def _sub(a: Vec, b: Vec) -> Vec:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _scale(a: Vec, k: float) -> Vec:
    return (a[0] * k, a[1] * k, a[2] * k)


def _dot(a: Vec, b: Vec) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _matvec(m: _Mat3, v: Vec) -> Vec:
    return (_dot(m[0], v), _dot(m[1], v), _dot(m[2], v))


@dataclass(frozen=True)
class _LinkWorld:
    """Per-configuration link data expressed in the base frame (plain floats)."""

    axis: Vec  # z_{i-1}: axis of joint i
    joint_origin: Vec  # o_{i-1}
    frame_origin: Vec  # o_i
    com: Vec  # c_i
    inertia: _Mat3  # I_i about c_i, base-frame axes


class ArmDynamics:
    """Inverse and forward dynamics of the 3-DOF arm.

    Implementation note: the recursion operates on 3-tuples of Python floats
    rather than NumPy arrays. For 3-vectors the per-call overhead of NumPy
    dominates; scalar arithmetic is roughly an order of magnitude faster here
    (see ``tests/test_performance.py``). Configuration-dependent geometry is
    computed once per call and shared by all RNEA passes that need it.
    """

    n = 3

    def __init__(self, params: RobotParameters | None = None) -> None:
        self.params = params or RobotParameters()
        self.chain = arm_chain(self.params.dimensions)
        self.bodies = self.params.link_mass_properties()
        self.masses = np.array([b.mass for b in self.bodies])
        self.rotor_inertia = self.params.reflected_inertia
        self.friction = self.params.reflected_friction
        self.gravity_vector_base = np.array([0.0, 0.0, -self.params.gravity])
        self._revolute = [j.joint_type is JointType.REVOLUTE for j in self.chain.joints]
        self._mass = [float(m) for m in self.masses]

    # ------------------------------------------------------------------
    def _link_world(self, q: FloatArray) -> list[_LinkWorld]:
        frames = self.chain.frames(q)
        links = []
        for i, body in enumerate(self.bodies):
            T_prev, T_i = frames[i], frames[i + 1]
            R = T_i[:3, :3]
            I_w = R @ body.inertia @ R.T
            links.append(
                _LinkWorld(
                    axis=tuple(T_prev[:3, 2].tolist()),
                    joint_origin=tuple(T_prev[:3, 3].tolist()),
                    frame_origin=tuple(T_i[:3, 3].tolist()),
                    com=tuple((T_i[:3, 3] + R @ body.com).tolist()),
                    inertia=cast(_Mat3, tuple(tuple(row) for row in I_w.tolist())),
                )
            )
        return links

    def _rnea_links(
        self, links: list[_LinkWorld], qd: list[float], qdd: list[float], gravity: bool
    ) -> list[float]:
        zero: Vec = (0.0, 0.0, 0.0)
        omega, alpha = zero, zero
        # Base-acceleration trick: accelerating the base upwards by g is
        # equivalent to applying gravity to every link. ``acc`` holds the
        # acceleration of o_{i-1}, the origin of the previous frame.
        acc: Vec = (0.0, 0.0, self.params.gravity) if gravity else zero

        acc_com, omegas, alphas = [], [], []
        for i, link in enumerate(links):
            z = link.axis
            r = _sub(link.frame_origin, link.joint_origin)
            if self._revolute[i]:
                # o_{i-1} lies on the joint axis, so it is shared by links i-1 and i
                alpha = _add(alpha, _scale(z, qdd[i]), _cross(omega, _scale(z, qd[i])))
                omega = _add(omega, _scale(z, qd[i]))
                acc = _add(acc, _cross(alpha, r), _cross(omega, _cross(omega, r)))
            else:
                # prismatic: link i slides along z relative to link i-1
                acc = _add(
                    acc,
                    _cross(alpha, r),
                    _cross(omega, _cross(omega, r)),
                    _scale(_cross(omega, z), 2.0 * qd[i]),
                    _scale(z, qdd[i]),
                )
            rc = _sub(link.com, link.frame_origin)
            acc_com.append(_add(acc, _cross(alpha, rc), _cross(omega, _cross(omega, rc))))
            omegas.append(omega)
            alphas.append(alpha)

        tau = [0.0, 0.0, 0.0]
        f_next: Vec = zero
        n_next: Vec = zero  # moment about o_i exerted by link i on link i+1
        for i in reversed(range(self.n)):
            link = links[i]
            inertial_force = _scale(acc_com[i], self._mass[i])
            f = _add(f_next, inertial_force)
            I_w = link.inertia
            moment = _add(
                n_next,
                _cross(_sub(link.frame_origin, link.joint_origin), f_next),
                _cross(_sub(link.com, link.joint_origin), inertial_force),
                _matvec(I_w, alphas[i]),
                _cross(omegas[i], _matvec(I_w, omegas[i])),
            )
            tau[i] = _dot(moment, link.axis) if self._revolute[i] else _dot(f, link.axis)
            f_next, n_next = f, moment
        return tau

    def rnea(
        self, q: ArrayLike, qd: ArrayLike, qdd: ArrayLike, *, gravity: bool = True
    ) -> FloatArray:
        """Rigid-body joint forces/torques ``M q̈ + C q̇ + g`` (no drives)."""
        q_v, qd_v, qdd_v = (self._vec(v, n) for v, n in ((q, "q"), (qd, "qd"), (qdd, "qdd")))
        links = self._link_world(q_v)
        return np.array(self._rnea_links(links, qd_v.tolist(), qdd_v.tolist(), gravity))

    def _mass_matrix_links(self, links: list[_LinkWorld]) -> FloatArray:
        zeros = [0.0, 0.0, 0.0]
        cols = []
        for j in range(self.n):
            e = [0.0, 0.0, 0.0]
            e[j] = 1.0
            cols.append(self._rnea_links(links, zeros, e, False))
        M = np.array(cols).T
        return 0.5 * (M + M.T)  # remove round-off asymmetry

    # ------------------------------------------------------------------
    # Model terms
    # ------------------------------------------------------------------
    def mass_matrix(self, q: ArrayLike) -> FloatArray:
        """Rigid-body mass matrix ``M(q)`` (without reflected rotor inertia)."""
        return self._mass_matrix_links(self._link_world(self._vec(q, "q")))

    def actuated_mass_matrix(self, q: ArrayLike) -> FloatArray:
        """``M(q) + diag(N² Jm)``: inertia seen by the joint torques."""
        return self.mass_matrix(q) + np.diag(self.rotor_inertia)

    def gravity_torque(self, q: ArrayLike) -> FloatArray:
        zeros = np.zeros(self.n)
        return self.rnea(q, zeros, zeros, gravity=True)

    def coriolis_torque(self, q: ArrayLike, qd: ArrayLike) -> FloatArray:
        """Coriolis and centripetal terms ``C(q, q̇) q̇``."""
        return self.rnea(q, qd, np.zeros(self.n), gravity=False)

    def friction_torque(self, qd: ArrayLike) -> FloatArray:
        return self.friction * self._vec(qd, "qd")

    def coriolis_matrix(self, q: ArrayLike, qd: ArrayLike, h: float = 1e-6) -> FloatArray:
        """Christoffel-consistent ``C(q, q̇)`` (``Ṁ - 2C`` skew-symmetric).

        ``∂M/∂q`` is evaluated with central finite differences (error O(h²)),
        so this is intended for analysis and verification, not for control.
        """
        q, qd = self._vec(q, "q"), self._vec(qd, "qd")
        dM = np.empty((self.n, self.n, self.n))  # dM[k] = ∂M/∂q_k
        for k in range(self.n):
            e = np.zeros(self.n)
            e[k] = h
            dM[k] = (self.mass_matrix(q + e) - self.mass_matrix(q - e)) / (2 * h)
        C = np.zeros((self.n, self.n))
        for i in range(self.n):
            for j in range(self.n):
                C[i, j] = sum(
                    0.5 * (dM[k][i, j] + dM[j][i, k] - dM[i][j, k]) * qd[k] for k in range(self.n)
                )
        return C

    # ------------------------------------------------------------------
    # Full actuated model
    # ------------------------------------------------------------------
    def inverse_dynamics(self, q: ArrayLike, qd: ArrayLike, qdd: ArrayLike) -> FloatArray:
        """Joint torques required for a motion, including drives and friction."""
        qd_v, qdd_v = self._vec(qd, "qd"), self._vec(qdd, "qdd")
        return self.rnea(q, qd_v, qdd_v) + self.rotor_inertia * qdd_v + self.friction * qd_v

    def forward_dynamics(self, q: ArrayLike, qd: ArrayLike, tau: ArrayLike) -> FloatArray:
        """Joint accelerations produced by joint torques ``tau``."""
        q_v, qd_v, tau_v = self._vec(q, "q"), self._vec(qd, "qd"), self._vec(tau, "tau")
        links = self._link_world(q_v)
        bias = np.array(self._rnea_links(links, qd_v.tolist(), [0.0, 0.0, 0.0], True))
        bias += self.friction * qd_v
        Ma = self._mass_matrix_links(links) + np.diag(self.rotor_inertia)
        return np.linalg.solve(Ma, tau_v - bias)

    # ------------------------------------------------------------------
    # Energies (for verification)
    # ------------------------------------------------------------------
    def kinetic_energy(self, q: ArrayLike, qd: ArrayLike, *, include_rotors: bool = True) -> float:
        qd_v = self._vec(qd, "qd")
        M = self.actuated_mass_matrix(q) if include_rotors else self.mass_matrix(q)
        return float(0.5 * qd_v @ M @ qd_v)

    def potential_energy(self, q: ArrayLike) -> float:
        links = self._link_world(self._vec(q, "q"))
        g = self.params.gravity
        return float(sum(m * g * link.com[2] for m, link in zip(self._mass, links, strict=True)))

    def com_positions(self, q: ArrayLike) -> FloatArray:
        return np.array([link.com for link in self._link_world(self._vec(q, "q"))])

    # ------------------------------------------------------------------
    def _vec(self, v: ArrayLike, name: str) -> FloatArray:
        arr = np.asarray(v, dtype=float).reshape(-1)
        if arr.shape != (self.n,):
            raise ValueError(f"{name} must have {self.n} elements, got shape {arr.shape}")
        if not np.all(np.isfinite(arr)):
            raise ValueError(f"{name} must be finite")
        return arr
