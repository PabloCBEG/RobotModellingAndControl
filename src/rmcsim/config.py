"""Joint specification and simulator settings.

The repository documents *no* joint limits, velocity limits or torque limits
for the arm (``docs/VALIDATION.md``, open question 4). The values below are
therefore **provisional teaching defaults**; every one of them carries
``provisional=True`` and is shown as such in the user interface. They can be
overridden with a JSON file (``rmc-sim --config limits.json``) or live from the
UI, e.g.::

    {"joints": [{"lower": -2.6, "upper": 2.6, "vmax": 1.5}, {}, {"upper": 0.8}]}

Joint geometry (type, axis, positive direction, HOME) is *not* configurable
here: it comes from the DH table of :mod:`rmc.kinematics`.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path

from rmc.kinematics import ARM_JOINT_TYPES, JointType


@dataclass(frozen=True)
class JointSpec:
    name: str
    kind: str  # "R" revolute / "P" prismatic (from the DH table)
    unit: str  # "rad" | "m"
    lower: float
    upper: float
    vmax: float  # maximum joint speed [unit/s]
    home: float = 0.0
    provisional: bool = True  # limits not documented in the repository

    def contains(self, value: float, tol: float = 1e-9) -> bool:
        return self.lower - tol <= value <= self.upper + tol


def _default_joints() -> tuple[JointSpec, JointSpec, JointSpec]:
    kinds = [("R", "rad") if t is JointType.REVOLUTE else ("P", "m") for t in ARM_JOINT_TYPES]
    # q1, q2: one full turn (no mechanical stop is documented).
    # q3: [-0.9, 1.0] m is the sampling range the repository itself uses for
    # random configurations (rmc.kinematics.sample_configurations); it keeps
    # the slider away from the retracted singularity d = L3A + q3 = 0.
    lim = [(-math.pi, math.pi), (-math.pi, math.pi), (-0.9, 1.0)]
    vmax = [1.0, 1.0, 0.5]  # provisional: 1 rad/s, 1 rad/s, 0.5 m/s
    return tuple(  # type: ignore[return-value]
        JointSpec(f"q{i + 1}", k, u, lo, hi, v)
        for i, ((k, u), (lo, hi), v) in enumerate(zip(kinds, lim, vmax, strict=True))
    )


@dataclass(frozen=True)
class SimConfig:
    joints: tuple[JointSpec, JointSpec, JointSpec] = field(default_factory=_default_joints)
    #: Position tolerance used to accept an IK solution / reach a target [m].
    position_tol: float = 1e-4
    #: |det J| [m²] below which a configuration is flagged as (near) singular.
    singular_det_tol: float = 1e-2
    #: Sampling rate of planned timelines [Hz].
    sample_rate: float = 50.0
    #: Lower bound on the duration of any motion [s].
    min_duration: float = 0.2

    @property
    def lower(self) -> list[float]:
        return [j.lower for j in self.joints]

    @property
    def upper(self) -> list[float]:
        return [j.upper for j in self.joints]

    @property
    def vmax(self) -> list[float]:
        return [j.vmax for j in self.joints]

    @property
    def home(self) -> list[float]:
        return [j.home for j in self.joints]

    def violations(self, q: list[float] | tuple[float, ...], tol: float = 1e-9) -> list[dict]:
        out = []
        for j, v in zip(self.joints, q, strict=True):
            if not j.contains(float(v), tol):
                out.append({"joint": j.name, "value": float(v), "lower": j.lower, "upper": j.upper})
        return out

    def updated(self, data: dict) -> SimConfig:
        """Return a copy with the fields in ``data`` applied (validated)."""
        joints = list(self.joints)
        for i, patch in enumerate(data.get("joints", [])[:3]):
            allowed = {k: float(v) for k, v in patch.items() if k in ("lower", "upper", "vmax")}
            joints[i] = replace(joints[i], **allowed)  # type: ignore[arg-type]
            j = joints[i]
            if not (j.lower < j.upper) or j.vmax <= 0 or not math.isfinite(j.vmax):
                raise ValueError(f"invalid limits for {j.name}: {allowed}")
            if not j.contains(j.home):
                raise ValueError(f"HOME ({j.home}) must stay inside the limits of {j.name}")
            joints[i] = replace(j, provisional=True)
        scalars = {
            k: float(data[k])
            for k in ("position_tol", "singular_det_tol", "sample_rate", "min_duration")
            if k in data
        }
        return replace(self, joints=tuple(joints), **scalars)  # type: ignore[arg-type]

    def to_dict(self) -> dict:
        d = asdict(self)
        d["joints"] = [asdict(j) for j in self.joints]
        return d


def load_config(path: str | Path | None) -> SimConfig:
    cfg = SimConfig()
    if path:
        cfg = cfg.updated(json.loads(Path(path).read_text(encoding="utf-8")))
    return cfg
