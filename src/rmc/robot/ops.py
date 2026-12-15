"""Editing operations that keep a serial robot structurally valid.

Every function takes a robot, returns a **new** robot, and never produces a
branched, cyclic or disconnected chain (the UI uses these for structural edits;
free-form field edits are checked by :meth:`Robot.validate` instead).
A *segment* is a joint together with its child link.
"""

from __future__ import annotations

from typing import Any

import numpy as np

from ..transforms import homogeneous
from .kinematics import Chain, axis_angle_matrix
from .model import (
    JOINT_TYPES,
    Inertial,
    Joint,
    Link,
    Origin,
    Robot,
    RobotModelError,
    Visual,
    rpy_to_matrix,
)
from .templates import composite_joint


def unique_id(existing: set[str], stem: str) -> str:
    if stem not in existing:
        return stem
    k = 2
    while f"{stem}_{k}" in existing:
        k += 1
    return f"{stem}_{k}"


def _ids(robot: Robot) -> set[str]:
    return {x.id for x in robot.links} | {x.id for x in robot.joints}


def _segments(robot: Robot) -> list[tuple[Joint, Link]]:
    return [(j, robot.link(j.child)) for j in robot.ordered_joints()]


def _relink(robot: Robot, segs: list[tuple[Joint, Link]]) -> Robot:
    root = robot.ordered_links()[0]
    prev = root.id
    for j, lk in segs:
        j.parent, j.child = prev, lk.id
        prev = lk.id
    out = Robot.from_dict({**robot.to_dict(), "links": [], "joints": []})
    out.links = [root] + [lk for _, lk in segs]
    out.joints = [j for j, _ in segs]
    return out


def add_joint(
    robot: Robot,
    jtype: str,
    *,
    after: str | None = None,
    jid: str | None = None,
    axis: Any = (0, 0, 1),
    xyz: Any = (0, 0, 0),
    rpy: Any = (0, 0, 0),
    lower: float | None = None,
    upper: float | None = None,
    pitch: float | None = None,
    group: str | None = None,
) -> Robot:
    """Insert a new segment after link ``after`` (default: at the tip)."""
    spec = JOINT_TYPES.get(jtype)
    if spec is None or not spec[2]:
        raise RobotModelError(f"tipo de articulación no soportado como simple: {jtype!r}")
    out = robot.copy()
    segs = _segments(out)
    order = [out.ordered_links()[0].id] + [lk.id for _, lk in segs]
    pos = len(segs) if after is None else order.index(after)  # insert after order[pos]
    ids = _ids(out)
    jid = unique_id(ids, jid or f"{jtype.lower()}{len(segs) + 1}")
    lid = unique_id(ids | {jid}, f"link_{jid}")
    kind = "link"
    j = Joint(
        jid,
        jtype,
        "",
        lid,
        Origin(list(map(float, xyz)), list(map(float, rpy))),
        [float(a) for a in axis],
        pitch,
        lower,
        upper,
        group=group,
    )
    if jtype == "H" and not pitch:
        j.pitch = 0.01
    segs.insert(pos, (j, Link(lid, kind)))
    return _relink(out, segs)


def add_composite(
    robot: Robot,
    kind: str,
    *,
    after: str | None = None,
    jid: str | None = None,
    axis: Any = (0, 0, 1),
) -> Robot:
    """Add a cylindrical / spherical / planar joint as its expansion in simple joints."""
    jid = unique_id(_ids(robot), jid or kind.lower())
    out = robot
    anchor = after
    for part in composite_joint(kind, jid, axis=axis):
        out = add_joint(
            out, part["type"], after=anchor, jid=part["id"], axis=part["axis"], group=part["group"]
        )
        anchor = out.joints[[x.id for x in out.joints].index(part["id"])].child
    return out


def remove_joint(robot: Robot, jid: str) -> Robot:
    """Remove a segment; the next one absorbs its fixed offset so the home pose is unchanged."""
    out = robot.copy()
    segs = _segments(out)
    k = next((i for i, (j, _) in enumerate(segs) if j.id == jid), None)
    if k is None:
        raise RobotModelError(f"no existe la articulación '{jid}'")
    j, _ = segs[k]
    if k + 1 < len(segs):
        nxt = segs[k + 1][0]
        M = np.eye(4)
        if j.dof:
            q = j.home
            a = j.unit_axis()
            if j.type == "R":
                M = homogeneous(axis_angle_matrix(a, q), np.zeros(3))
            elif j.type == "P":
                M = homogeneous(np.eye(3), a * q)
            elif j.type == "H":
                M = homogeneous(axis_angle_matrix(a, q), a * (j.pitch or 0.0) * q)
        nxt.origin = Origin.from_matrix(j.origin.matrix() @ M @ nxt.origin.matrix())
    del segs[k]
    return _relink(out, segs)


def duplicate_joint(robot: Robot, jid: str) -> Robot:
    out = robot.copy()
    segs = _segments(out)
    k = next((i for i, (j, _) in enumerate(segs) if j.id == jid), None)
    if k is None:
        raise RobotModelError(f"no existe la articulación '{jid}'")
    j, lk = segs[k]
    ids = _ids(out)
    nj = Joint.from_dict(j.to_dict(), 0)
    nl = Link.from_dict(lk.to_dict(), 0)
    nj.id = unique_id(ids, j.id + "_copia")
    nl.id = unique_id(ids | {nj.id}, lk.id + "_copia")
    nl.kind = "link" if lk.kind == "tool" else lk.kind
    nj.group = None
    segs.insert(k + 1, (nj, nl))
    return _relink(out, segs)


def move_joint(robot: Robot, jid: str, direction: int) -> Robot:
    """Swap a segment with its neighbour (``direction`` = −1 towards the base, +1 towards the tip).

    Offsets stay attached to each segment, so reordering changes the geometry —
    which is exactly what reordering a kinematic chain means.
    """
    out = robot.copy()
    segs = _segments(out)
    k = next((i for i, (j, _) in enumerate(segs) if j.id == jid), None)
    if k is None:
        raise RobotModelError(f"no existe la articulación '{jid}'")
    t = k + (1 if direction > 0 else -1)
    if not 0 <= t < len(segs):
        raise RobotModelError("no se puede mover más allá del extremo de la cadena")
    segs[k], segs[t] = segs[t], segs[k]
    return _relink(out, segs)


def set_home_pose_origin(robot: Robot, jid: str, xyz: Any, rpy: Any) -> Robot:
    out = robot.copy()
    for j in out.joints:
        if j.id == jid:
            j.origin = Origin(list(map(float, xyz)), list(map(float, rpy)))
            return out
    raise RobotModelError(f"no existe la articulación '{jid}'")


# ------------------------------------------------------------------ inertial estimation
def _primitive_mass(v: Visual, density: float) -> tuple[float, np.ndarray]:
    """Mass and inertia tensor about the primitive's own centre (axes of the primitive)."""
    if v.shape == "box":
        x, y, z = v.size
        m = density * x * y * z
        return m, np.diag([y**2 + z**2, x**2 + z**2, x**2 + y**2]) * m / 12.0
    if v.shape == "sphere":
        r = v.size[0]
        m = density * 4.0 / 3.0 * np.pi * r**3
        return m, np.eye(3) * (2.0 / 5.0 * m * r**2)
    length, ro = v.size[0], v.size[1]
    ri = v.size[2] if len(v.size) > 2 else 0.0
    m = density * np.pi * (ro**2 - ri**2) * length
    iz = 0.5 * m * (ro**2 + ri**2)
    ixy = m * (3.0 * (ro**2 + ri**2) + length**2) / 12.0
    return m, np.diag([ixy, ixy, iz])


def estimate_inertial(
    robot: Robot, link_id: str, density: float, material: str | None = None
) -> Inertial:
    """Explicit mass/CoM/inertia estimate from a link's *visual* primitives.

    Assumptions (stored in the result, never hidden): uniform density chosen by
    the user, the visual geometry is the physical body, overlaps count twice,
    nothing inside (motors, wiring) is included.
    """
    if not density > 0 or not np.isfinite(density):
        raise RobotModelError("la densidad debe ser un número positivo (kg/m³)")
    lk = robot.link(link_id)
    if not lk.visual:
        raise RobotModelError(f"'{link_id}' no tiene geometría explícita: no se puede estimar masa")
    parts = []
    for v in lk.visual:
        m, I = _primitive_mass(v, density)
        R = rpy_to_matrix(v.origin.rpy)
        parts.append((m, np.asarray(v.origin.xyz, dtype=float), R @ I @ R.T))
    mass = float(sum(p[0] for p in parts))
    com = np.asarray(sum(p[0] * p[1] for p in parts), dtype=float) / mass
    I = np.zeros((3, 3))
    for m, c, Ic in parts:
        r = c - com
        I += Ic + m * (float(r @ r) * np.eye(3) - np.outer(r, r))
    return Inertial(
        mass=float(mass),
        com=com.tolist(),
        inertia=Inertial.pack(I),
        density=float(density),
        material=material,
        source="estimated",
        assumptions=[
            f"densidad uniforme {density:g} kg/m³ (valor elegido por el usuario)",
            "el cuerpo físico es la geometría de visualización; los solapes cuentan dos veces",
            "sin elementos interiores (motores, cables, reductores)",
            "estimación: no es una medición real",
        ],
    )


def validate_chain(robot: Robot) -> bool:
    """True when :class:`~rmc.robot.kinematics.Chain` can be built."""
    try:
        Chain(robot)
    except (ValueError, RobotModelError):
        return False
    return True
