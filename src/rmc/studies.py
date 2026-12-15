"""Engineering studies reproducing (and correcting) the coursework tasks.

Each function returns plain data; plotting and printing live in
:mod:`rmc.plotting` and :mod:`rmc.cli`.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from numpy.typing import ArrayLike

from .control import (
    ComputedTorqueController,
    Controller,
    PDController,
    PIDController,
    computed_torque_gains,
    pd_gains,
    pid_gains,
)
from .dynamics import ArmDynamics
from .kinematics import ArmKinematics
from .parameters import RobotParameters
from .simulation import SimulationResult, simulate_closed_loop
from .trajectory import CartesianPath, JointQuintic, cartesian_increment_goal, ik_along_path
from .transforms import FloatArray

#: Cartesian increment from HOME requested by task D4 [m].
D4_INCREMENT = (-0.15, -0.15, 0.15)


@dataclass(frozen=True)
class CircleStudy:
    points: FloatArray  # (N, 3) Cartesian samples
    q: FloatArray  # (N, 3) joint values
    roundtrip_error: float  # max |FK(IK(p)) - p| [m]
    min_abs_det: float  # closest approach to a singularity along the path


def circle_study(
    kin: ArmKinematics | None = None,
    center: ArrayLike = (-1.5, -1.5, 2.0),
    radius: float = 0.5,
    n_points: int = 72,
    q_start: ArrayLike = (0.0, 0.0, 0.0),
) -> CircleStudy:
    """Task A5: joint trajectories for ``n_points`` equispaced points on a circle.

    The circle lies in a plane of constant ``z_B``. The first point's IK
    branch is the one nearest to ``q_start``; later points follow continuously.
    """
    if n_points < 3:
        raise ValueError("n_points must be >= 3")
    kin = kin or ArmKinematics()
    u = np.arange(n_points) / n_points  # equispaced, without repeating the first point
    points = CartesianPath.circle_xy(center, radius).position(u)
    q = ik_along_path(kin, points, q_start)
    err = float(np.max(np.linalg.norm(kin.position(q) - points, axis=1)))
    dets = np.array([abs(kin.jacobian_determinant(qi)) for qi in q])
    return CircleStudy(points, q, err, float(dets.min()))


@dataclass
class ControlStudy:
    q_start: FloatArray
    q_goal: FloatArray
    results: dict[tuple[str, float], SimulationResult] = field(default_factory=dict)

    def table(self) -> list[dict[str, object]]:
        rows = []
        for (name, duration), res in self.results.items():
            m = res.metrics()
            rows.append({"controller": name, "duration": duration, **m})
        return rows


def default_controllers(
    model: ArmDynamics, q_nominal: ArrayLike, wn: float = 10.0
) -> list[Controller]:
    """The four controllers compared in task D (same bandwidth ``wn``)."""
    pd = pd_gains(model, q_nominal, wn)
    pid = pid_gains(model, q_nominal, wn)
    kp, kd = computed_torque_gains(wn)
    return [
        PDController(pd.Kp, pd.Kd),
        PDController(pd.Kp, pd.Kd, gravity_model=model),
        PIDController(pid.Kp, pid.Ki, pid.Kd),
        ComputedTorqueController(model, kp, kd),
    ]


def control_study(
    params: RobotParameters | None = None,
    durations: tuple[float, ...] = (0.5, 1.0, 2.0, 4.0),
    wn: float = 10.0,
    settle_time: float = 2.0,
    model_params: RobotParameters | None = None,
    n_samples: int = 601,
) -> ControlStudy:
    """Task D4: move from HOME by ``D4_INCREMENT`` at several speeds.

    ``model_params`` (optional) is the parameter set the controllers *believe*;
    it defaults to the plant parameters (perfect model).
    """
    params = params or RobotParameters()
    plant = ArmDynamics(params)
    model = ArmDynamics(model_params) if model_params is not None else plant
    kin = ArmKinematics(params.dimensions)
    q0 = np.zeros(3)
    qf = cartesian_increment_goal(kin, q0, D4_INCREMENT)
    study = ControlStudy(q0, qf)
    for duration in durations:
        ref = JointQuintic(q0, qf, duration)
        for controller in default_controllers(model, q0, wn):
            res = simulate_closed_loop(
                plant,
                controller,
                ref,
                duration + settle_time,
                q0=q0,
                qd0=np.zeros(3),
                n_samples=n_samples,
            )
            study.results[(controller.name, duration)] = res
    return study
