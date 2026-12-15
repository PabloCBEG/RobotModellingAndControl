"""Configurable serial-robot engine (generic model, kinematics, dynamics, I/O).

Independent of any viewer. See :mod:`rmc.robot.model` for the data model and
``docs/ROBOT_BUILDER.md`` for conventions.
"""

from .dynamics import Dynamics, dynamics_availability
from .kinematics import Chain
from .model import Inertial, Issue, Joint, Link, Origin, Robot, RobotModelError, Visual
from .templates import TEMPLATES, make_template, rrp_reference

__all__ = [
    "TEMPLATES",
    "Chain",
    "Dynamics",
    "Inertial",
    "Issue",
    "Joint",
    "Link",
    "Origin",
    "Robot",
    "RobotModelError",
    "Visual",
    "dynamics_availability",
    "make_template",
    "rrp_reference",
]
