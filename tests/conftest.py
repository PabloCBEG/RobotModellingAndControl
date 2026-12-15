import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))  # for legacy_matlab helpers

from rmc import ArmDynamics, ArmKinematics, default_parameters  # noqa: E402


@pytest.fixture(scope="session")
def params():
    return default_parameters()


@pytest.fixture(scope="session")
def kin(params):
    return ArmKinematics(params.dimensions)


@pytest.fixture(scope="session")
def dyn(params):
    return ArmDynamics(params)


@pytest.fixture
def rng():
    return np.random.default_rng(20221212)
