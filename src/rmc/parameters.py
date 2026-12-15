"""Robot parameters: the single source of truth for every model in the package.

All quantities are SI (m, kg, s, rad, N, N·m). Joint torques/forces are
expressed on the *joint* (load) side of the gearbox.

The default values reproduce the robot assigned in the original 2021/22
coursework (see ``legacy/matlab``). Values that could not be re-checked
against the original data sheet are flagged in ``docs/VALIDATION.md``.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np

from .inertia import CylinderSegment, MassProperties, combine
from .transforms import FloatArray


@dataclass(frozen=True)
class Dimensions:
    """Link lengths in metres (names follow the course figure)."""

    L0: float = 1.0  # base height (fixed)
    L1: float = 0.5  # joint 1 -> joint 2 offset
    L2: float = 1.0  # joint 2 -> joint 3
    L3A: float = 1.0  # prismatic link, segment along the sliding axis
    L3B: float = 0.5  # prismatic link, lateral segment
    L4: float = 1.5  # wrist (6-DOF model only)
    L5: float = 1.5  # wrist (6-DOF model only)
    L6: float = 0.5  # wrist (6-DOF model only)

    def __post_init__(self) -> None:
        for name, value in self.__dict__.items():
            if not np.isfinite(value) or value <= 0.0:
                raise ValueError(f"dimension {name} must be positive and finite, got {value}")

    @property
    def lateral_offset(self) -> float:
        """``A = L1 + L3B``: constant offset of the arm plane from the joint-1 axis."""
        return self.L1 + self.L3B


@dataclass(frozen=True)
class LinkMaterial:
    """Cross-section and density shared by every link (hollow circular tube)."""

    outer_radius: float = 0.10
    inner_radius: float = 0.08
    density: float = 5800.0


@dataclass(frozen=True)
class Drive:
    """Motor + gearbox of one joint, with motor-side parameters.

    Reflected to the joint side, the rotor adds inertia ``N² Jm`` and viscous
    friction ``N² Bm`` (``N`` = reduction ratio).
    """

    rotor_inertia: float  # Jm  [kg·m²]
    viscous_friction: float  # Bm  [N·m·s/rad]
    gear_ratio: float  # N   [-]

    def __post_init__(self) -> None:
        if self.rotor_inertia < 0 or self.viscous_friction < 0 or self.gear_ratio <= 0:
            raise ValueError("drive parameters must be non-negative (gear ratio positive)")

    @property
    def reflected_inertia(self) -> float:
        return self.gear_ratio**2 * self.rotor_inertia

    @property
    def reflected_friction(self) -> float:
        return self.gear_ratio**2 * self.viscous_friction


def _default_drives() -> tuple[Drive, Drive, Drive]:
    return (
        Drive(rotor_inertia=0.00267942, viscous_friction=0.00019901, gear_ratio=40.0),
        Drive(rotor_inertia=0.00288155, viscous_friction=0.000163655, gear_ratio=30.0),
        Drive(rotor_inertia=0.00315627, viscous_friction=0.000270787, gear_ratio=20.0),
    )


@dataclass(frozen=True)
class RobotParameters:
    """Complete parameter set of the 3-DOF RRP arm (plus 6-DOF wrist lengths)."""

    dimensions: Dimensions = field(default_factory=Dimensions)
    material: LinkMaterial = field(default_factory=LinkMaterial)
    drives: tuple[Drive, Drive, Drive] = field(default_factory=_default_drives)
    gravity: float = 9.81  # magnitude, acting along -z of the base frame

    def __post_init__(self) -> None:
        if len(self.drives) != 3:
            raise ValueError("exactly three drives are required")
        if self.gravity < 0:
            raise ValueError("gravity is a magnitude and must be non-negative")

    def with_dimensions(self, **kwargs: float) -> RobotParameters:
        return replace(self, dimensions=replace(self.dimensions, **kwargs))

    # ------------------------------------------------------------------
    # Link geometry in the DH frame of each link (see docs/MODEL.md)
    # ------------------------------------------------------------------
    def link_segments(self) -> tuple[list[CylinderSegment], ...]:
        """Cylindrical segments of links 1..3, in their own DH frames."""
        d, m = self.dimensions, self.material

        def seg(a: tuple[float, float, float], b: tuple[float, float, float]) -> CylinderSegment:
            return CylinderSegment(a, b, m.outer_radius, m.inner_radius, m.density)

        link1 = [seg((0.0, 0.0, 0.0), (0.0, 0.0, d.L1))]  # along +z1
        link2 = [seg((-d.L2, 0.0, 0.0), (0.0, 0.0, 0.0))]  # along x2, ends at frame 2
        link3 = [
            seg((d.L3B, 0.0, -d.L3A), (d.L3B, 0.0, 0.0)),  # sliding segment, along z3
            seg((d.L3B, 0.0, 0.0), (0.0, 0.0, 0.0)),  # lateral segment, along x3
        ]
        return link1, link2, link3

    def link_mass_properties(self) -> tuple[MassProperties, MassProperties, MassProperties]:
        l1, l2, l3 = self.link_segments()
        return (
            combine(s.mass_properties() for s in l1),
            combine(s.mass_properties() for s in l2),
            combine(s.mass_properties() for s in l3),
        )

    @property
    def reflected_inertia(self) -> FloatArray:
        return np.array([dr.reflected_inertia for dr in self.drives])

    @property
    def reflected_friction(self) -> FloatArray:
        return np.array([dr.reflected_friction for dr in self.drives])


def default_parameters() -> RobotParameters:
    """Parameters of the robot assigned in the original coursework."""
    return RobotParameters()
