"""Description of the arm sent to the 3D front end, and FK reports.

The visual model is **derived from the same objects as the maths**:

* the kinematic hierarchy is the DH table of :func:`rmc.kinematics.arm_chain`
  (the browser multiplies ``A_i(q_i)`` itself, but from *this* data);
* link geometry is :meth:`rmc.parameters.RobotParameters.link_segments`, the
  very cylinders from which the dynamic model derives mass and inertia;
* actuator housings (red cylinders in the course figure ``figRobot6gdl.fig``)
  are placed on the joint axes using the DH frames. Their dimensions
  (0.15 m long, r = 0.10 m; slider guide 0.50 m, r = 0.05 m) were read from
  that figure and are *visual only* (not used by any equation).
"""

from __future__ import annotations

from typing import Any

import numpy as np
from numpy.typing import ArrayLike

from rmc.dynamics import ArmDynamics
from rmc.kinematics import ArmKinematics, JointType
from rmc.parameters import RobotParameters
from rmc.transforms import matrix_to_euler_zxz

from .config import SimConfig

#: Visual-only dimensions taken from legacy/matlab/Enunciado/figRobot6gdl.fig.
ACTUATOR_LENGTH = 0.15
ACTUATOR_RADIUS = 0.10
GUIDE_LENGTH = 0.50
GUIDE_RADIUS = 0.05
BASE_PLATE = {"size": [1.0, 1.0, 0.1]}  # floor block of the figure, top face at z = 0
COLUMN_RADIUS = 0.05  # the figure draws L0 as a thin line; only its length is data

FRAME_NAMES = ["B (base)", "0 (cabeza de columna)", "1", "2", "3 (extremo)"]


def _flat(T: np.ndarray) -> list[float]:
    return np.asarray(T, dtype=float).reshape(-1).tolist()  # row-major


def model_description(
    params: RobotParameters, kin: ArmKinematics, cfg: SimConfig
) -> dict[str, Any]:
    chain = kin.chain
    d = params.dimensions
    segs = params.link_segments()
    mass = params.link_mass_properties()
    joints = []
    for i, (j, spec) in enumerate(zip(chain.joints, cfg.joints, strict=True)):
        joints.append(
            {
                "name": j.name,
                "type": "R" if j.joint_type is JointType.REVOLUTE else "P",
                "theta": j.theta,
                "d": j.d,
                "a": j.a,
                "alpha": j.alpha,
                "axis_frame": i,  # rotates/slides along z of frame i (DH: joint i+1 about z_i)
                "unit": spec.unit,
            }
        )
    links = [
        {
            "frame": i + 1,
            "mass": mass[i].mass,
            "com": mass[i].com.tolist(),
            "segments": [
                {
                    "a": list(s.start),
                    "b": list(s.end),
                    "r_outer": s.outer_radius,
                    "r_inner": s.inner_radius,
                }
                for s in seg_list
            ],
        }
        for i, seg_list in enumerate(segs)
    ]
    actuators = [
        {
            "frame": 0,
            "center": [0, 0, 0],
            "axis": [0, 0, 1],
            "length": ACTUATOR_LENGTH,
            "radius": ACTUATOR_RADIUS,
            "drives": "q1",
        },
        {
            "frame": 1,
            "center": [0, 0, d.L1],
            "axis": [0, 0, 1],
            "length": ACTUATOR_LENGTH,
            "radius": ACTUATOR_RADIUS,
            "drives": "q2",
        },
        {
            "frame": 2,
            "center": [0, 0, 0],
            "axis": [0, 0, 1],
            "length": ACTUATOR_LENGTH,
            "radius": ACTUATOR_RADIUS,
            "drives": "q3",
        },
        {
            "frame": 2,
            "center": [0, 0, 0],
            "axis": [0, 0, 1],
            "length": GUIDE_LENGTH,
            "radius": GUIDE_RADIUS,
            "drives": "q3",
            "guide": True,
        },
    ]
    drives = [
        {
            "gear_ratio": dr.gear_ratio,
            "rotor_inertia": dr.rotor_inertia,
            "viscous_friction": dr.viscous_friction,
        }
        for dr in params.drives
    ]
    return {
        "robot": "RRP (reducido de R-R-P-P-P-R), Fundamentos de Robótica, US 2021/22",
        "dh_convention": "estándar (distal): A_i = Rz(θ)·Tz(d)·Tx(a)·Rx(α)",
        "euler_convention": "ZXZ intrínseco: R = Rz(φ)·Rx(θ)·Rz(ψ)",
        "base": _flat(chain.base),
        "joints": joints,
        "frame_names": FRAME_NAMES,
        "links": links,
        "actuators": actuators,
        "drives": drives,
        "dimensions": {k: v for k, v in vars(d).items()},
        "column": {"height": d.L0, "radius": COLUMN_RADIUS},
        "base_plate": BASE_PLATE,
        "gravity": params.gravity,
        "config": cfg.to_dict(),
        "provenance": {
            "kinematics": "src/rmc/kinematics.py (arm_chain)",
            "links": "src/rmc/parameters.py (link_segments), same cylinders as the dynamic model",
            "actuators": "legacy/matlab/Enunciado/figRobot6gdl.fig (visual only)",
            "limits": "PROVISIONAL: the repository documents no joint/velocity limits",
        },
    }


def fk_report(
    kin: ArmKinematics, dyn: ArmDynamics, cfg: SimConfig, q: ArrayLike, with_dynamics: bool = False
) -> dict[str, Any]:
    """Everything the technical panel shows about configuration ``q``."""
    q = np.asarray(q, dtype=float).reshape(3)
    frames = kin.chain.frames(q)
    # relative transforms: B->0 (base) then A_i(q_i): the "transformations between links"
    rel = [kin.chain.base] + [j.transform(qi) for j, qi in zip(kin.chain.joints, q, strict=True)]
    pose = kin.forward(q)
    euler, lock = matrix_to_euler_zxz(pose.rotation)
    J = kin.jacobian(q)
    U, sv, _ = np.linalg.svd(J)
    out = {
        "q": q.tolist(),
        "frames": [_flat(f) for f in frames],
        "relative": [_flat(r) for r in rel],
        "position": pose.position.tolist(),
        "rotation": pose.rotation.reshape(-1).tolist(),
        "euler_zxz": euler.tolist(),
        "gimbal_lock": bool(lock),
        "jacobian": J.reshape(-1).tolist(),
        "det": kin.jacobian_determinant(q),
        "singular_values": sv.tolist(),
        "svd_u": U.reshape(-1).tolist(),  # columns = principal axes of the velocity ellipsoid
        "condition": float(sv[0] / sv[-1]) if sv[-1] > 0 else None,
        "singularities": kin.singularity(q),
        "near_singular": bool(abs(kin.jacobian_determinant(q)) < cfg.singular_det_tol),
        "violations": cfg.violations(q.tolist()),
    }
    if with_dynamics:
        out["mass_matrix"] = dyn.actuated_mass_matrix(q).reshape(-1).tolist()
        out["gravity_torque"] = dyn.gravity_torque(q).tolist()
    return out
