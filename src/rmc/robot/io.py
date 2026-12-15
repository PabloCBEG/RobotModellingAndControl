"""Persistence and exchange: versioned JSON (native) and a URDF subset.

URDF support is **partial and tested only for what is listed here**:

* export/import of links (box / cylinder / sphere visuals, inertial),
  joints ``revolute``/``continuous``/``prismatic``/``fixed`` with ``origin``,
  ``axis`` and ``limit``;
* *not* supported: helical/composite joints, meshes, materials, transmissions,
  mimic joints, branched trees, closed loops (reported, never silently dropped);
* hollow cylinders lose their inner radius; ``home`` positions are not stored.
"""

from __future__ import annotations

import json
import math
import re
import xml.etree.ElementTree as ET  # noqa: S405 - input is pre-screened for DTD/entities

import numpy as np

from .model import (
    Inertial,
    Joint,
    Link,
    Origin,
    Robot,
    RobotModelError,
    Visual,
    matrix_to_rpy,
    rpy_to_matrix,
)

MAX_TEXT = 1_000_000


def to_json(robot: Robot) -> str:
    return json.dumps(robot.to_dict(), indent=2, ensure_ascii=False)


def from_json(text: str) -> Robot:
    if len(text) > MAX_TEXT:
        raise RobotModelError("archivo demasiado grande")
    try:
        data = json.loads(text)
    except json.JSONDecodeError as exc:
        raise RobotModelError(f"JSON inválido: {exc}") from exc
    return Robot.from_dict(data)


# ----------------------------------------------------------------------------- URDF export
def _f(x: float) -> str:
    return f"{x:.9g}"


def to_urdf(robot: Robot) -> tuple[str, list[str]]:
    """Return ``(xml, warnings)``. Raises if a joint type cannot be represented."""
    warnings: list[str] = []
    robot.ordered_joints()  # structural validity
    root = ET.Element("robot", name=re.sub(r"[^\w.-]", "_", robot.name) or "robot")
    for lk in robot.links:
        el = ET.SubElement(root, "link", name=lk.id)
        for v in lk.visual or []:
            ve = ET.SubElement(el, "visual")
            ET.SubElement(
                ve,
                "origin",
                xyz=" ".join(map(_f, v.origin.xyz)),
                rpy=" ".join(map(_f, v.origin.rpy)),
            )
            g = ET.SubElement(ve, "geometry")
            if v.shape == "box":
                ET.SubElement(g, "box", size=" ".join(map(_f, v.size)))
            elif v.shape == "sphere":
                ET.SubElement(g, "sphere", radius=_f(v.size[0]))
            else:
                ET.SubElement(g, "cylinder", length=_f(v.size[0]), radius=_f(v.size[1]))
                if len(v.size) > 2 and v.size[2]:
                    warnings.append(
                        f"'{lk.id}': el radio interior del cilindro no es representable en URDF"
                    )
        if lk.inertial.defined:
            ie = ET.SubElement(el, "inertial")
            assert (
                lk.inertial.com is not None and lk.inertial.mass is not None and lk.inertial.inertia
            )
            ET.SubElement(ie, "origin", xyz=" ".join(map(_f, lk.inertial.com)), rpy="0 0 0")
            ET.SubElement(ie, "mass", value=_f(lk.inertial.mass))
            ixx, iyy, izz, ixy, ixz, iyz = lk.inertial.inertia
            ET.SubElement(
                ie,
                "inertia",
                ixx=_f(ixx),
                ixy=_f(ixy),
                ixz=_f(ixz),
                iyy=_f(iyy),
                iyz=_f(iyz),
                izz=_f(izz),
            )
        elif not lk.inertial.empty:
            warnings.append(f"'{lk.id}': datos dinámicos incompletos, no se exportan")
    for j in robot.ordered_joints():
        if j.type == "H":
            raise RobotModelError(
                f"la articulación helicoidal '{j.id}' no es representable en URDF"
            )
        utype = {"R": "revolute", "P": "prismatic", "F": "fixed"}[j.type]
        if j.type == "R" and (j.lower is None or j.upper is None):
            utype = "continuous"
        je = ET.SubElement(root, "joint", name=j.id, type=utype)
        ET.SubElement(je, "parent", link=j.parent)
        ET.SubElement(je, "child", link=j.child)
        ET.SubElement(
            je, "origin", xyz=" ".join(map(_f, j.origin.xyz)), rpy=" ".join(map(_f, j.origin.rpy))
        )
        if j.type != "F":
            ET.SubElement(je, "axis", xyz=" ".join(map(_f, j.unit_axis())))
        if utype in ("revolute", "prismatic"):
            lim: dict[str, str] = {}
            for key, val in (
                ("lower", j.lower),
                ("upper", j.upper),
                ("velocity", j.vmax),
                ("effort", j.actuator.get("effort_max")),
            ):
                if val is not None:
                    lim[key] = _f(val)
            ET.SubElement(je, "limit", lim)
            missing = [k for k in ("lower", "upper", "velocity", "effort") if k not in lim]
            if missing:
                warnings.append(
                    f"'{j.id}': URDF exige {', '.join(missing)} en <limit>; no están definidos y no se inventan"
                )
        if j.dof and j.home:
            warnings.append(f"'{j.id}': la posición de referencia {j.home:g} no se guarda en URDF")
    ET.indent(root)
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode"), warnings


# ----------------------------------------------------------------------------- URDF import
def _floats(s: str | None, n: int, default: float = 0.0) -> list[float]:
    if s is None:
        return [default] * n
    vals = [float(x) for x in s.split()]
    if len(vals) != n:
        raise RobotModelError(f"se esperaban {n} números, recibidos '{s}'")
    if not all(math.isfinite(v) for v in vals):
        raise RobotModelError("valor no finito en URDF")
    return vals


def from_urdf(text: str) -> tuple[Robot, list[str]]:
    """Parse the supported URDF subset. Returns ``(robot, warnings)``."""
    if len(text) > MAX_TEXT:
        raise RobotModelError("archivo demasiado grande")
    if re.search(r"<!\s*(DOCTYPE|ENTITY)", text, re.IGNORECASE):
        raise RobotModelError("URDF rechazado: no se admiten DOCTYPE/ENTITY (seguridad)")
    try:
        root = ET.fromstring(text)  # noqa: S314 - DTD/entities rejected above
    except ET.ParseError as exc:
        raise RobotModelError(f"XML inválido: {exc}") from exc
    if root.tag != "robot":
        raise RobotModelError("el elemento raíz de URDF debe ser <robot>")
    warnings: list[str] = []
    robot = Robot(name=root.get("name", "robot"), description="Importado de URDF")
    robot.provenance = {"kind": "urdf-import"}
    for le in root.findall("link"):
        name = le.get("name")
        if not name:
            raise RobotModelError("<link> sin nombre")
        visuals: list[Visual] = []
        for ve in le.findall("visual"):
            geom = ve.find("geometry")
            oe = ve.find("origin")
            origin = Origin(
                _floats(oe.get("xyz") if oe is not None else None, 3),
                _floats(oe.get("rpy") if oe is not None else None, 3),
            )
            shape = next(iter(geom), None) if geom is not None else None
            if shape is None:
                continue
            if shape.tag == "box":
                visuals.append(Visual("box", _floats(shape.get("size"), 3), origin))
            elif shape.tag == "sphere":
                visuals.append(Visual("sphere", [float(shape.get("radius", "0"))], origin))
            elif shape.tag == "cylinder":
                visuals.append(
                    Visual(
                        "cylinder",
                        [float(shape.get("length", "0")), float(shape.get("radius", "0"))],
                        origin,
                    )
                )
            else:
                warnings.append(f"'{name}': geometría <{shape.tag}> no soportada (se omite)")
        iner = Inertial(source="user")
        ie = le.find("inertial")
        if ie is not None:
            oe = ie.find("origin")
            com = _floats(oe.get("xyz") if oe is not None else None, 3)
            rpy = _floats(oe.get("rpy") if oe is not None else None, 3)
            me, te = ie.find("mass"), ie.find("inertia")
            if me is not None and te is not None:
                T = np.array(
                    [
                        [float(te.get("ixx", 0)), float(te.get("ixy", 0)), float(te.get("ixz", 0))],
                        [float(te.get("ixy", 0)), float(te.get("iyy", 0)), float(te.get("iyz", 0))],
                        [float(te.get("ixz", 0)), float(te.get("iyz", 0)), float(te.get("izz", 0))],
                    ]
                )
                R = rpy_to_matrix(rpy)
                iner = Inertial(
                    mass=float(me.get("value", "0")),
                    com=com,
                    inertia=Inertial.pack(R @ T @ R.T),
                    source="user",
                )
        robot.links.append(Link(name, "link", visuals if visuals else None, iner))
    kinds = {"revolute": "R", "continuous": "R", "prismatic": "P", "fixed": "F"}
    for je in root.findall("joint"):
        name, jt = je.get("name"), je.get("type", "")
        if not name:
            raise RobotModelError("<joint> sin nombre")
        if jt not in kinds:
            raise RobotModelError(f"junta '{name}': tipo URDF '{jt}' no soportado")
        parent, child = je.find("parent"), je.find("child")
        if parent is None or child is None:
            raise RobotModelError(f"junta '{name}': faltan <parent>/<child>")
        oe, ae, lim_el = je.find("origin"), je.find("axis"), je.find("limit")
        lower = upper = vmax = None
        if lim_el is not None and jt != "continuous":
            lower = float(lim_el.attrib["lower"]) if "lower" in lim_el.attrib else None
            upper = float(lim_el.attrib["upper"]) if "upper" in lim_el.attrib else None
            vmax = float(lim_el.attrib["velocity"]) if "velocity" in lim_el.attrib else None
        if je.find("mimic") is not None:
            warnings.append(f"junta '{name}': <mimic> no soportado (se ignora)")
        home = 0.0
        if lower is not None and upper is not None and not lower <= 0.0 <= upper:
            home = lower
        robot.joints.append(
            Joint(
                id=name,
                type=kinds[jt],
                parent=parent.get("link", ""),
                child=child.get("link", ""),
                origin=Origin(
                    _floats(oe.get("xyz") if oe is not None else None, 3),
                    _floats(oe.get("rpy") if oe is not None else None, 3),
                ),
                axis=_floats(ae.get("xyz") if ae is not None else "0 0 1", 3),
                lower=lower,
                upper=upper,
                vmax=vmax,
                home=home,
            )
        )
    child_links = {j.child for j in robot.joints}
    parent_links = {j.parent for j in robot.joints}
    for lk in robot.links:
        if lk.id not in child_links:
            lk.kind = "base"
            break
    for lk in robot.links:  # a terminal link without dynamic data is the tool (zero load, reported)
        if lk.id in child_links and lk.id not in parent_links and lk.inertial.empty:
            lk.kind = "tool"
    return robot, warnings


__all__ = ["from_json", "from_urdf", "matrix_to_rpy", "to_json", "to_urdf"]
