"""Kinematics of the RRP arm: DH chains, forward/inverse kinematics, Jacobians.

Frames and conventions (see ``docs/MODEL.md`` for the derivation):

* Base frame ``B``: ``z_B`` vertical (up), gravity along ``-z_B``.
* Frame 0 is attached to the top of the fixed column (height ``L0``);
  joint 1 rotates about ``z_0 = x_B`` (horizontal).
* Joint 2 rotates about ``z_1``; joint 3 slides along ``z_2``.
* The reduced (3-DOF) frame 3 is placed at the end of link 3 with
  ``alpha_3 = 0`` (parallel to the sliding axis), as allowed by footnote 1
  of the course brief; the 6-DOF chain uses ``alpha_3 = -pi/2`` so that
  ``z_3`` is aligned with joint 4.

The end point ``p = (x, y, z)`` of the 3-DOF arm is the origin of frame 3:

    x = -d·c2 - L2·s2
    y = -A·c1 - w·s1
    z = L0 - A·s1 + w·c1

with ``d = L3A + q3`` (prismatic extension), ``A = L1 + L3B`` and
``w = L2·c2 - d·s2``. ``(y, z - L0)`` is the vector ``(-A, w)`` rotated by
``q1`` and ``(-x, w)`` is ``(d, L2)`` rotated by ``q2``; the closed-form IK
below simply inverts those two planar rotations.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum

import numpy as np
from numpy.typing import ArrayLike

from .parameters import Dimensions
from .transforms import FloatArray, dh_transform, matrix_to_euler_zxz, wrap_to_pi


class WorkspaceError(ValueError):
    """Raised when a Cartesian target is outside the reachable workspace."""


class SingularConfigurationError(np.linalg.LinAlgError):
    """Raised when an operation requires a non-singular Jacobian."""


class JointType(Enum):
    REVOLUTE = "R"
    PRISMATIC = "P"
    FIXED = "F"


@dataclass(frozen=True)
class DHJoint:
    """One row of a standard DH table.

    For a revolute joint ``theta`` is the *offset* added to ``q``; for a
    prismatic joint ``d`` is the offset added to ``q``.
    """

    joint_type: JointType
    theta: float
    d: float
    a: float
    alpha: float
    name: str = ""

    def transform(self, q: float = 0.0) -> FloatArray:
        if self.joint_type is JointType.REVOLUTE:
            return dh_transform(self.theta + q, self.d, self.a, self.alpha)
        if self.joint_type is JointType.PRISMATIC:
            return dh_transform(self.theta, self.d + q, self.a, self.alpha)
        return dh_transform(self.theta, self.d, self.a, self.alpha)


@dataclass(frozen=True)
class SerialChain:
    """Serial chain ``T_B,n = base · A_1(q1) · ... · A_n(qn)``."""

    base: FloatArray
    joints: tuple[DHJoint, ...]

    @property
    def n_joints(self) -> int:
        return len(self.joints)

    def _check_q(self, q: ArrayLike) -> FloatArray:
        q = np.asarray(q, dtype=float).reshape(-1)
        if q.shape != (self.n_joints,):
            raise ValueError(f"expected {self.n_joints} joint values, got shape {q.shape}")
        if not np.all(np.isfinite(q)):
            raise ValueError("joint values must be finite")
        return q

    def frames(self, q: ArrayLike) -> FloatArray:
        """All frames ``[T_B0, T_B1, ..., T_Bn]`` as an ``(n+1, 4, 4)`` array."""
        q = self._check_q(q)
        out = np.empty((self.n_joints + 1, 4, 4))
        out[0] = self.base
        for i, (joint, qi) in enumerate(zip(self.joints, q, strict=True)):
            out[i + 1] = out[i] @ joint.transform(qi)
        return out

    def end_transform(self, q: ArrayLike) -> FloatArray:
        return self.frames(q)[-1]

    def geometric_jacobian(self, q: ArrayLike) -> FloatArray:
        """6xn geometric Jacobian ``[v; ω]`` of the last frame origin, in ``B``."""
        frames = self.frames(q)
        p_end = frames[-1, :3, 3]
        J = np.zeros((6, self.n_joints))
        for i, joint in enumerate(self.joints):
            z = frames[i, :3, 2]
            o = frames[i, :3, 3]
            if joint.joint_type is JointType.REVOLUTE:
                J[:3, i] = np.cross(z, p_end - o)
                J[3:, i] = z
            elif joint.joint_type is JointType.PRISMATIC:
                J[:3, i] = z
        return J


def base_transform(dim: Dimensions) -> FloatArray:
    """``T_B0``: fixed transform from the floor frame to frame 0 (DH row 0)."""
    return dh_transform(np.pi / 2, dim.L0, 0.0, np.pi / 2)


def arm_chain(dim: Dimensions) -> SerialChain:
    """3-DOF RRP chain (reduced robot) with frame 3 at the end of link 3."""
    half_pi = np.pi / 2
    return SerialChain(
        base=base_transform(dim),
        joints=(
            DHJoint(JointType.REVOLUTE, half_pi, 0.0, 0.0, -half_pi, "q1"),
            DHJoint(JointType.REVOLUTE, 0.0, dim.L1, dim.L2, -half_pi, "q2"),
            DHJoint(JointType.PRISMATIC, half_pi, dim.L3A, -dim.L3B, 0.0, "q3"),
        ),
    )


def full_chain(dim: Dimensions) -> SerialChain:
    """6-DOF RRPPPR chain exactly as specified in the legacy ``tablaDH.m``.

    Warning: the placement of ``L6`` (``d6 = L6`` along ``z5``) could not be
    confirmed against the original data sheet; see ``docs/VALIDATION.md``.
    """
    half_pi = np.pi / 2
    return SerialChain(
        base=base_transform(dim),
        joints=(
            DHJoint(JointType.REVOLUTE, half_pi, 0.0, 0.0, -half_pi, "q1"),
            DHJoint(JointType.REVOLUTE, 0.0, dim.L1, dim.L2, -half_pi, "q2"),
            DHJoint(JointType.PRISMATIC, half_pi, dim.L3A, -dim.L3B, -half_pi, "q3"),
            DHJoint(JointType.PRISMATIC, np.pi, dim.L4, 0.0, half_pi, "q4"),
            DHJoint(JointType.PRISMATIC, 0.0, dim.L5, 0.0, half_pi, "q5"),
            DHJoint(JointType.REVOLUTE, 0.0, dim.L6, 0.0, 0.0, "q6"),
        ),
    )


@dataclass(frozen=True)
class Pose:
    position: FloatArray
    rotation: FloatArray
    euler_zxz: FloatArray
    gimbal_lock: bool


#: Joint types of the arm, used for distances between configurations.
ARM_JOINT_TYPES = (JointType.REVOLUTE, JointType.REVOLUTE, JointType.PRISMATIC)


def joint_distance(qa: ArrayLike, qb: ArrayLike) -> FloatArray:
    """Per-joint distance with angle wrapping on the revolute joints."""
    diff = np.asarray(qa, float) - np.asarray(qb, float)
    diff = np.array(diff, dtype=float)
    diff[..., 0] = wrap_to_pi(diff[..., 0])
    diff[..., 1] = wrap_to_pi(diff[..., 1])
    return diff


class ArmKinematics:
    """Closed-form kinematics of the 3-DOF RRP arm."""

    def __init__(self, dimensions: Dimensions | None = None) -> None:
        self.dim = dimensions or Dimensions()
        self.chain = arm_chain(self.dim)

    # ------------------------------------------------------------------
    # Forward kinematics
    # ------------------------------------------------------------------
    def position(self, q: ArrayLike) -> FloatArray:
        """End point position; accepts ``(3,)`` or ``(N, 3)`` joint arrays."""
        q = np.asarray(q, dtype=float)
        if q.shape[-1] != 3:
            raise ValueError("joint array must have 3 columns")
        q1, q2, q3 = q[..., 0], q[..., 1], q[..., 2]
        dm = self.dim
        d = dm.L3A + q3
        A = dm.lateral_offset
        s1, c1, s2, c2 = np.sin(q1), np.cos(q1), np.sin(q2), np.cos(q2)
        w = dm.L2 * c2 - d * s2
        return np.stack(
            [-d * c2 - dm.L2 * s2, -A * c1 - w * s1, dm.L0 - A * s1 + w * c1], axis=-1
        )

    def forward(self, q: ArrayLike) -> Pose:
        """Full pose of frame 3 (position, rotation and ZXZ Euler angles)."""
        T = self.chain.end_transform(q)
        euler, lock = matrix_to_euler_zxz(T[:3, :3])
        return Pose(T[:3, 3].copy(), T[:3, :3].copy(), euler, lock)

    # ------------------------------------------------------------------
    # Inverse kinematics
    # ------------------------------------------------------------------
    def inverse(self, p: ArrayLike, tol: float = 1e-10) -> FloatArray:
        """All inverse-kinematics solutions for a target position.

        Returns an array of shape ``(k, 3)``, ``k`` in ``{0, 1, 2, 4}``; rows are
        ordered by branch ``(sign w, sign d)`` = ``(+,+), (+,-), (-,+), (-,-)``.
        Solutions that coincide on a singular boundary are returned once.
        ``q1`` and ``q2`` are wrapped to ``(-pi, pi]``.

        Workspace conditions (both must hold):

        * ``y² + (z-L0)² >= A²``  (outside the cylinder around the joint-1 axis)
        * ``x² + w² >= L2²``      (always true when the first holds with
          ``|w|`` large enough; checked explicitly)

        ``tol`` is a *relative* tolerance on the squared radii that snaps
        targets lying numerically on a boundary onto it.
        """
        x, y, z = self._check_point(p)
        dm = self.dim
        A = dm.lateral_offset
        zr = z - dm.L0

        w_sq = y * y + zr * zr - A * A
        scale_w = max(1.0, y * y + zr * zr)
        if w_sq < -tol * scale_w:
            return np.empty((0, 3))
        w_abs = np.sqrt(max(w_sq, 0.0))
        w_values = [w_abs] if w_abs <= np.sqrt(tol * scale_w) else [w_abs, -w_abs]

        solutions: list[FloatArray] = []
        for w in w_values:
            d_sq = x * x + w * w - dm.L2**2
            scale_d = max(1.0, x * x + w * w)
            if d_sq < -tol * scale_d:
                continue
            d_abs = np.sqrt(max(d_sq, 0.0))
            d_values = [d_abs] if d_abs <= np.sqrt(tol * scale_d) else [d_abs, -d_abs]
            for d in d_values:
                # (-x, w) = Rot(q2) · (d, L2)
                den2 = d * d + dm.L2**2
                c2 = (-d * x + dm.L2 * w) / den2
                s2 = (-dm.L2 * x - d * w) / den2
                # (y, z - L0) = Rot(q1) · (-A, w)
                den1 = A * A + w * w
                c1 = (-A * y + w * zr) / den1
                s1 = (-w * y - A * zr) / den1
                q1 = float(wrap_to_pi(np.arctan2(s1, c1)))
                q2 = float(wrap_to_pi(np.arctan2(s2, c2)))
                solutions.append(np.array([q1, q2, d - dm.L3A]))
        if not solutions:
            return np.empty((0, 3))
        return np.vstack(solutions)

    def inverse_nearest(self, p: ArrayLike, q_ref: ArrayLike) -> FloatArray:
        """IK solution closest to ``q_ref`` (angles compared modulo 2π).

        The returned revolute angles are unwrapped so that they lie within π
        of ``q_ref``; this keeps joint trajectories continuous.
        """
        sols = self.inverse(p)
        if sols.shape[0] == 0:
            raise WorkspaceError(f"target {np.asarray(p).tolist()} is outside the workspace")
        q_ref = np.asarray(q_ref, dtype=float)
        diffs = joint_distance(sols, q_ref)
        best = int(np.argmin(np.linalg.norm(diffs, axis=1)))
        return q_ref + diffs[best]

    # ------------------------------------------------------------------
    # Differential kinematics
    # ------------------------------------------------------------------
    def jacobian(self, q: ArrayLike) -> FloatArray:
        """Analytic 3x3 linear-velocity Jacobian ``ṗ = J(q) q̇`` (base frame)."""
        q1, q2, q3 = self._check_q(q)
        dm = self.dim
        d = dm.L3A + q3
        A = dm.lateral_offset
        s1, c1, s2, c2 = np.sin(q1), np.cos(q1), np.sin(q2), np.cos(q2)
        w = dm.L2 * c2 - d * s2
        dw_dq2 = -dm.L2 * s2 - d * c2  # equals x
        return np.array(
            [
                [0.0, d * s2 - dm.L2 * c2, -c2],
                [A * s1 - w * c1, -dw_dq2 * s1, s1 * s2],
                [-A * c1 - w * s1, dw_dq2 * c1, -c1 * s2],
            ]
        )

    def jacobian_determinant(self, q: ArrayLike) -> float:
        """``det J = -(L3A + q3) · (L2 cos q2 - (L3A + q3) sin q2) = -d·w``."""
        _, q2, q3 = self._check_q(q)
        d = self.dim.L3A + q3
        return float(-d * (self.dim.L2 * np.cos(q2) - d * np.sin(q2)))

    def inverse_jacobian(self, q: ArrayLike, min_abs_det: float = 1e-9) -> FloatArray:
        """``J⁻¹``; raises :class:`SingularConfigurationError` near singularities."""
        det = self.jacobian_determinant(q)
        if abs(det) < min_abs_det:
            raise SingularConfigurationError(
                f"Jacobian is singular (det = {det:.3e}) at q = {np.asarray(q).tolist()}"
            )
        return np.asarray(np.linalg.inv(self.jacobian(q)), dtype=np.float64)

    def singularity(self, q: ArrayLike, tol: float = 1e-6) -> list[str]:
        """Classify the singularities present at ``q`` (empty list if regular).

        * ``"prismatic-retracted"``: ``d = L3A + q3 = 0``; joints 1 and 2 cannot
          move the end point along the sliding direction.
        * ``"boundary"``: ``w = 0``; the end point lies on the cylinder of radius
          ``A`` around the joint-1 axis (inner workspace boundary), where the
          two ``w``-branches of the IK merge.
        """
        _, q2, q3 = self._check_q(q)
        d = self.dim.L3A + q3
        w = self.dim.L2 * np.cos(q2) - d * np.sin(q2)
        kinds = []
        if abs(d) < tol:
            kinds.append("prismatic-retracted")
        if abs(w) < tol:
            kinds.append("boundary")
        return kinds

    # ------------------------------------------------------------------
    @staticmethod
    def _check_q(q: ArrayLike) -> FloatArray:
        q = np.asarray(q, dtype=float).reshape(-1)
        if q.shape != (3,) or not np.all(np.isfinite(q)):
            raise ValueError(f"expected 3 finite joint values, got {q}")
        return q

    @staticmethod
    def _check_point(p: ArrayLike) -> FloatArray:
        p = np.asarray(p, dtype=float).reshape(-1)
        if p.shape != (3,) or not np.all(np.isfinite(p)):
            raise ValueError(f"expected a finite 3-vector, got {p}")
        return p


def sample_configurations(
    n: int, rng: np.random.Generator, q3_range: Sequence[float] = (-0.9, 1.0)
) -> FloatArray:
    """Random configurations (q1, q2 uniform in (-π, π], q3 uniform in range)."""
    q = np.empty((n, 3))
    q[:, 0] = rng.uniform(-np.pi, np.pi, n)
    q[:, 1] = rng.uniform(-np.pi, np.pi, n)
    q[:, 2] = rng.uniform(q3_range[0], q3_range[1], n)
    return q
