"""Shared builders for the generic-robot tests."""

from __future__ import annotations

import numpy as np

from rmc.robot import Inertial, Robot
from rmc.robot.templates import SerialBuilder


def random_robot(
    seed: int, n: int | None = None, types: str = "RPH", dynamic: bool = False
) -> Robot:
    """A random serial robot: arbitrary axes, offsets, joint types (and optional inertias)."""
    rng = np.random.default_rng(seed)
    n = n or int(rng.integers(2, 7))
    b = SerialBuilder(f"random-{seed}")
    for i in range(n):
        t = str(rng.choice(list(types)))
        axis = rng.normal(size=3)
        b.joint(
            t,
            f"j{i}",
            xyz=rng.uniform(-0.5, 0.5, 3),
            rpy=rng.uniform(-3, 3, 3),
            axis=axis,
            pitch=float(rng.uniform(0.01, 0.1)) if t == "H" else None,
            lower=-3.0,
            upper=3.0,
        )
    b.tool(xyz=rng.uniform(-0.2, 0.2, 3))
    robot = b.build()
    if dynamic:
        for lk in robot.links[1:-1]:
            m = float(rng.uniform(0.5, 4))
            d = rng.uniform(0.03, 0.05, 3)  # always satisfies the triangle inequality
            lk.inertial = Inertial(
                mass=m,
                com=rng.uniform(-0.2, 0.2, 3).tolist(),
                inertia=[d[0], d[1], d[2], 0.0, 0.0, 0.0],
            )
    return robot
