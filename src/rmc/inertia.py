"""Mass properties of links built from cylindrical segments.

Every link of the robot is modelled as one or more straight cylindrical tubes
(``r_inner = 0`` gives a solid cylinder). Mass, centre of mass and the inertia
tensor about the centre of mass are *derived* from geometry and density, so
the dynamic model has a single source of truth instead of hand-copied numbers.

The inertia tensor follows the standard definition
``I = ∫ (|r|² E - r rᵀ) dm`` (so off-diagonal entries are ``-∫ x y dm`` etc.),
which is the form required by the Newton-Euler and Lagrange formulations.
"""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike

from .transforms import FloatArray


@dataclass(frozen=True)
class MassProperties:
    """Mass, centre of mass (in the link frame) and inertia about the CoM."""

    mass: float
    com: FloatArray
    inertia: FloatArray

    def __post_init__(self) -> None:
        if not np.isfinite(self.mass) or self.mass <= 0.0:
            raise ValueError(f"mass must be positive and finite, got {self.mass}")
        com = np.asarray(self.com, dtype=float).reshape(3)
        inertia = np.asarray(self.inertia, dtype=float).reshape(3, 3)
        object.__setattr__(self, "com", com)
        object.__setattr__(self, "inertia", inertia)
        check_physical_inertia(inertia)


def check_physical_inertia(inertia: ArrayLike, tol: float = 1e-12) -> None:
    """Raise ``ValueError`` if ``inertia`` is not a physically valid tensor.

    A rigid-body inertia tensor must be symmetric, positive semi-definite and
    its principal moments must satisfy the triangle inequality
    ``I_a + I_b >= I_c``.
    """
    I = np.asarray(inertia, dtype=float)
    if not np.allclose(I, I.T, atol=tol * max(1.0, np.abs(I).max())):
        raise ValueError("inertia tensor must be symmetric")
    principal = np.linalg.eigvalsh(I)
    scale = max(1.0, float(np.abs(principal).max()))
    if principal.min() < -tol * scale:
        raise ValueError(f"inertia tensor must be positive semi-definite, eig={principal}")
    a, b, c = np.sort(principal)
    if a + b < c - 1e-9 * scale:
        raise ValueError(f"principal moments violate the triangle inequality: {principal}")


def parallel_axis(inertia_com: ArrayLike, mass: float, offset: ArrayLike) -> FloatArray:
    """Steiner's theorem: inertia about a point displaced by ``offset`` from the CoM."""
    r = np.asarray(offset, dtype=float)
    return np.asarray(inertia_com, dtype=float) + mass * (float(r @ r) * np.eye(3) - np.outer(r, r))


@dataclass(frozen=True)
class CylinderSegment:
    """Straight (hollow) cylinder between two points of the link frame.

    Attributes
    ----------
    start, end:
        End points of the cylinder axis, in metres, in the link frame.
    outer_radius, inner_radius:
        Tube radii in metres (``inner_radius = 0`` for a solid bar).
    density:
        Material density in kg/m³.
    """

    start: tuple[float, float, float]
    end: tuple[float, float, float]
    outer_radius: float
    inner_radius: float
    density: float

    def __post_init__(self) -> None:
        if self.outer_radius <= 0.0:
            raise ValueError("outer_radius must be positive")
        if not 0.0 <= self.inner_radius < self.outer_radius:
            raise ValueError("inner_radius must satisfy 0 <= r_in < r_out")
        if self.density <= 0.0:
            raise ValueError("density must be positive")
        if self.length <= 0.0:
            raise ValueError("segment end points must differ")

    @property
    def length(self) -> float:
        return float(np.linalg.norm(np.subtract(self.end, self.start)))

    @property
    def axis(self) -> FloatArray:
        v = np.subtract(self.end, self.start).astype(float)
        return v / np.linalg.norm(v)

    def mass_properties(self) -> MassProperties:
        r2 = self.outer_radius**2 + self.inner_radius**2
        area = np.pi * (self.outer_radius**2 - self.inner_radius**2)
        mass = self.density * area * self.length
        axial = 0.5 * mass * r2
        transverse = mass * (3.0 * r2 + self.length**2) / 12.0
        u = self.axis
        inertia = transverse * np.eye(3) + (axial - transverse) * np.outer(u, u)
        com = 0.5 * (np.asarray(self.start, float) + np.asarray(self.end, float))
        return MassProperties(mass, com, inertia)


def combine(parts: Iterable[MassProperties]) -> MassProperties:
    """Combine rigidly attached bodies into one (all in the same frame)."""
    parts = list(parts)
    if not parts:
        raise ValueError("at least one body is required")
    mass = float(sum(p.mass for p in parts))
    com = np.sum([p.mass * p.com for p in parts], axis=0) / mass
    inertia = np.sum([parallel_axis(p.inertia, p.mass, p.com - com) for p in parts], axis=0)
    return MassProperties(mass, com, inertia)
