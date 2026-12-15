"""Rigid-body transformation primitives.

Conventions
-----------
* Homogeneous transforms are 4x4 ``numpy`` arrays ``T`` mapping coordinates
  expressed in the child frame to the parent frame: ``p_parent = T @ p_child``.
* Denavit-Hartenberg transforms use the *standard* (distal) convention::

      A_i = Rot_z(theta_i) · Trans_z(d_i) · Trans_x(a_i) · Rot_x(alpha_i)

* Euler angles follow the *intrinsic* ZXZ convention used by the course
  brief: ``R = Rot_z(phi) · Rot_x(theta) · Rot_z(psi)`` with
  ``theta`` in ``[0, pi]``.
"""

from __future__ import annotations

import numpy as np
from numpy.typing import ArrayLike, NDArray

FloatArray = NDArray[np.float64]

#: Below this value of ``sin(theta)`` the ZXZ decomposition is treated as
#: gimbal-locked (``phi`` and ``psi`` are no longer independent).
GIMBAL_LOCK_TOL = 1e-9


def rot_x(angle: float) -> FloatArray:
    """Rotation matrix about the x axis."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_y(angle: float) -> FloatArray:
    """Rotation matrix about the y axis."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(angle: float) -> FloatArray:
    """Rotation matrix about the z axis."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def homogeneous(rotation: ArrayLike, translation: ArrayLike) -> FloatArray:
    """Assemble a 4x4 homogeneous transform from ``R`` (3x3) and ``p`` (3,)."""
    T = np.eye(4)
    T[:3, :3] = np.asarray(rotation, dtype=float)
    T[:3, 3] = np.asarray(translation, dtype=float)
    return T


def invert_transform(T: ArrayLike) -> FloatArray:
    """Closed-form inverse of a rigid transform (no general matrix inversion)."""
    T = np.asarray(T, dtype=float)
    R = T[:3, :3]
    p = T[:3, 3]
    return homogeneous(R.T, -R.T @ p)


def dh_transform(theta: float, d: float, a: float, alpha: float) -> FloatArray:
    """Standard Denavit-Hartenberg link transform ``A = Rz(θ) Tz(d) Tx(a) Rx(α)``."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )


def skew(v: ArrayLike) -> FloatArray:
    """Skew-symmetric matrix such that ``skew(a) @ b == cross(a, b)``."""
    x, y, z = np.asarray(v, dtype=float)
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def wrap_to_pi(angle: ArrayLike) -> FloatArray:
    """Wrap angle(s) to the half-open interval ``(-pi, pi]``."""
    a = np.asarray(angle, dtype=float)
    wrapped = np.mod(a + np.pi, 2.0 * np.pi) - np.pi
    # map -pi to +pi so the interval is (-pi, pi]
    return np.where(np.isclose(wrapped, -np.pi, atol=0.0, rtol=0.0), np.pi, wrapped)


def euler_zxz_to_matrix(phi: float, theta: float, psi: float) -> FloatArray:
    """Rotation matrix for intrinsic ZXZ Euler angles."""
    return rot_z(phi) @ rot_x(theta) @ rot_z(psi)


def matrix_to_euler_zxz(R: ArrayLike) -> tuple[FloatArray, bool]:
    """Decompose a rotation matrix into intrinsic ZXZ Euler angles.

    Returns
    -------
    angles:
        ``[phi, theta, psi]`` with ``theta`` in ``[0, pi]`` and ``phi``, ``psi``
        in ``(-pi, pi]``.
    gimbal_lock:
        ``True`` when ``sin(theta) ≈ 0``. In that case only ``phi ± psi`` is
        determined; by convention ``psi`` is set to 0 and the whole rotation
        about z is assigned to ``phi``. The returned angles still reproduce
        ``R`` exactly.

    Notes
    -----
    The legacy MATLAB implementation divided each ``atan2`` argument by
    ``sin(theta)``. That is unnecessary (``sin(theta) >= 0``) and is
    undefined (0/0) at gimbal lock; here the lock case is handled explicitly.
    """
    R = np.asarray(R, dtype=float)
    sin_theta = np.hypot(R[0, 2], R[1, 2])
    theta = np.arctan2(sin_theta, R[2, 2])
    if sin_theta > GIMBAL_LOCK_TOL:
        phi = np.arctan2(R[0, 2], -R[1, 2])
        psi = np.arctan2(R[2, 0], R[2, 1])
        lock = False
    else:
        # theta = 0:  R = Rz(phi + psi)
        # theta = pi: R = Rz(phi - psi) Rx(pi)
        # In both cases the first column is [cos(phi ± psi), sin(phi ± psi), 0],
        # so with psi = 0 we read phi from it directly.
        psi = 0.0
        phi = np.arctan2(R[1, 0], R[0, 0])
        lock = True
    return np.array([float(wrap_to_pi(phi)), float(theta), float(wrap_to_pi(psi))]), lock


def is_rotation_matrix(R: ArrayLike, tol: float = 1e-9) -> bool:
    """Check orthonormality and right-handedness."""
    R = np.asarray(R, dtype=float)
    return (
        R.shape == (3, 3)
        and np.allclose(R.T @ R, np.eye(3), atol=tol)
        and abs(np.linalg.det(R) - 1.0) < tol
    )
