"""rmc: modelling and control of a 3-DOF RRP robot arm.

Layers (each depends only on the ones above it):

* :mod:`rmc.transforms`  rigid-body maths (DH, Euler ZXZ)
* :mod:`rmc.parameters`, :mod:`rmc.inertia`  the robot's data, mass properties
* :mod:`rmc.kinematics`  FK, closed-form IK, Jacobian, singularities
* :mod:`rmc.dynamics`    Newton-Euler inverse/forward dynamics with drives
* :mod:`rmc.trajectory`, :mod:`rmc.control`, :mod:`rmc.simulation`
* :mod:`rmc.studies`     coursework tasks as reproducible studies
* :mod:`rmc.plotting`, :mod:`rmc.cli`  presentation
* :mod:`rmc.symbolic`    SymPy derivations used for verification (optional)
"""

from .dynamics import ArmDynamics
from .kinematics import ArmKinematics, SingularConfigurationError, WorkspaceError
from .parameters import RobotParameters, default_parameters

__all__ = [
    "ArmDynamics",
    "ArmKinematics",
    "RobotParameters",
    "SingularConfigurationError",
    "WorkspaceError",
    "default_parameters",
]
__version__ = "1.0.0"
