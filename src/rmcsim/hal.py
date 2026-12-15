"""Hardware abstraction: what the robot logic needs from "a robot".

The repository contains no hardware interface (it is a coursework model of
the arm), so there is no real driver to wrap. This module defines the seam
where one would plug in: everything above it (:class:`Arm`, the planner, the
program API) talks only to an :class:`ArmDriver`.

* :class:`ArmDriver`      the protocol a real driver (servo bus, PLC, ROS...)
                          would implement.
* :class:`VirtualDriver`  the simulated implementation: ideal encoders and
                          position servos, with joint limits enforced.
* :class:`Arm`            hardware-independent robot logic (planner + driver).
"""

from __future__ import annotations

from typing import Protocol

import numpy as np
from numpy.typing import ArrayLike

from rmc.dynamics import ArmDynamics
from rmc.kinematics import ArmKinematics
from rmc.transforms import FloatArray

from .config import SimConfig
from .motion import MotionPlanner, Timeline


class JointLimitError(RuntimeError):
    """A setpoint outside the configured joint limits reached the driver."""


class ArmDriver(Protocol):
    """Minimal driver interface: encoders in, position setpoints out."""

    def read_joints(self) -> np.ndarray: ...

    def read_velocities(self) -> np.ndarray: ...

    def write_setpoint(self, q: np.ndarray, qd: np.ndarray, t: float) -> None: ...

    def stop(self) -> None: ...


class VirtualDriver:
    """Ideal simulated joints; the last written setpoint is the measured state."""

    def __init__(self, cfg: SimConfig, q0: ArrayLike | None = None) -> None:
        self.cfg = cfg
        self._q: FloatArray = np.array(cfg.home if q0 is None else q0, dtype=np.float64)
        self._qd: FloatArray = np.zeros(3)
        self.stopped = False

    def read_joints(self) -> np.ndarray:
        return self._q.copy()

    def read_velocities(self) -> np.ndarray:
        return self._qd.copy()

    def write_setpoint(self, q: np.ndarray, qd: np.ndarray, t: float) -> None:
        v = self.cfg.violations(np.asarray(q).tolist(), tol=1e-7)
        if v:
            raise JointLimitError(f"setpoint outside limits: {v}")
        self._q = np.array(q, dtype=np.float64)
        self._qd = np.array(qd, dtype=np.float64)

    def stop(self) -> None:
        self._qd = np.zeros(3)
        self.stopped = True


class Arm:
    """Robot logic shared by the virtual and (hypothetical) physical arm."""

    def __init__(
        self,
        kin: ArmKinematics,
        dyn: ArmDynamics,
        cfg: SimConfig,
        driver: ArmDriver | None = None,
    ) -> None:
        self.kin, self.dyn, self.cfg = kin, dyn, cfg
        self.driver: ArmDriver = driver or VirtualDriver(cfg)
        self.planner = MotionPlanner(kin, dyn, cfg)
        self.speed = 1.0
        self.mode = "kinematic"

    @property
    def q(self) -> np.ndarray:
        return self.driver.read_joints()

    def execute(self, timeline: Timeline) -> Timeline:
        """Stream a timeline to the driver (simulated time; no sleeping)."""
        for t, q, qd in zip(timeline.t, timeline.q, timeline.qd, strict=True):
            self.driver.write_setpoint(q, qd, float(t))
        return timeline

    def move_joints(self, q_target: ArrayLike, speed: float | None = None) -> Timeline:
        tl = self.planner.joint_move(self.q, q_target, speed or self.speed, self.mode)
        return self.execute(tl)

    def move_linear(self, p_target: ArrayLike, speed: float | None = None) -> Timeline:
        tl = self.planner.linear_move(self.q, p_target, speed or self.speed, self.mode)
        return self.execute(tl)

    def wait(self, seconds: float) -> Timeline:
        return self.execute(self.planner.wait(self.q, seconds))
