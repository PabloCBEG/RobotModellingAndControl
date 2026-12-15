"""Data model of a configurable serial manipulator (schema ``rmc.robot`` v1).

This module only describes *what the robot is*. It has no dependency on the 3D
viewer and does no kinematics (see :mod:`rmc.robot.kinematics`).

Structure (URDF-like, so that exchange with URDF is natural)
------------------------------------------------------------
* A **link** is a rigid body with its own frame. Its ``visual`` geometry
  (what is drawn) is independent of its ``inertial`` data (what the dynamics
  uses); neither changes the kinematics.
* A **joint** connects ``parent`` link to ``child`` link. Its frame is placed
  relative to the parent link frame by ``origin`` (xyz + rpy, ``R = Rz(yaw)
  Ry(pitch) Rx(roll)``). The child frame is that frame displaced by the joint
  motion about/along ``axis`` (expressed in the joint frame)::

      T_parent→child(q) = Origin · Motion(axis, q)

  ``R`` rotates ``q`` rad about ``axis``; ``P`` translates ``q`` m along it;
  ``H`` (helical) does both, translating ``pitch`` m per rad; ``F`` is rigid.
* Anything the user has not defined is ``None`` ("unknown"). Nothing is
  invented to fill a gap: analyses declare which data they need
  (:func:`rmc.robot.dynamics.dynamics_availability`).

Serial restriction: exactly one root (the base), each link has at most one
child joint, no cycles, nothing disconnected. Trees/parallel robots are future
work; the schema (parent/child links) already allows them.
"""

from __future__ import annotations

import copy
import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from ..inertia import check_physical_inertia
from ..transforms import FloatArray, homogeneous, rot_x, rot_y, rot_z

SCHEMA = "rmc.robot"
VERSION = 1

#: Joint types: code -> (Spanish name, degrees of freedom, supported by the engine).
JOINT_TYPES: dict[str, tuple[str, int, bool]] = {
    "R": ("Revoluta", 1, True),
    "P": ("Prismática", 1, True),
    "H": ("Helicoidal", 1, True),
    "F": ("Fija", 0, True),
    # Declared so files/UI can name them, but they are *composites*: build them as
    # a chain of the simple joints above (rmc.robot.templates.composite_joint).
    "C": ("Cilíndrica (R+P coaxiales)", 2, False),
    "S": ("Esférica (3 R concurrentes)", 3, False),
    "PL": ("Plana (P+P+R)", 3, False),
}

LINK_KINDS = ("base", "link", "tool")
SHAPES = ("box", "cylinder", "sphere")


class RobotModelError(ValueError):
    """The robot description is malformed (not merely structurally invalid)."""


# --------------------------------------------------------------------------- helpers
def rpy_to_matrix(rpy: Any) -> FloatArray:
    """URDF convention: ``R = Rz(yaw) · Ry(pitch) · Rx(roll)``, ``rpy = (roll, pitch, yaw)``."""
    r, p, y = (float(v) for v in rpy)
    return rot_z(y) @ rot_y(p) @ rot_x(r)


def matrix_to_rpy(R: Any) -> list[float]:
    R = np.asarray(R, dtype=float)
    sp = -R[2, 0]
    pitch = math.asin(max(-1.0, min(1.0, sp)))
    if abs(abs(sp) - 1.0) > 1e-9:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:  # gimbal lock: only roll∓yaw is defined; assign it all to yaw (R = Rz(yaw)·Ry(±π/2))
        roll = 0.0
        yaw = math.atan2(-R[0, 1], R[1, 1])
    return [roll, pitch, yaw]


def _vec3(value: Any, name: str, default: tuple[float, float, float] | None = None) -> list[float]:
    if value is None and default is not None:
        return list(default)
    try:
        v = [float(x) for x in value]
    except (TypeError, ValueError) as exc:
        raise RobotModelError(f"{name}: se esperaba una lista de 3 números") from exc
    if len(v) != 3 or not all(math.isfinite(x) for x in v):
        raise RobotModelError(f"{name}: se esperaban 3 números finitos, recibido {value!r}")
    return v


def _opt_float(value: Any, name: str) -> float | None:
    if value is None:
        return None
    try:
        v = float(value)
    except (TypeError, ValueError) as exc:
        raise RobotModelError(f"{name}: no es un número ({value!r})") from exc
    if not math.isfinite(v):
        raise RobotModelError(f"{name}: debe ser finito")
    return v


# --------------------------------------------------------------------------- parts
@dataclass
class Origin:
    """Fixed transform ``xyz`` (m) + ``rpy`` (rad) relative to the parent frame."""

    xyz: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    rpy: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])

    def matrix(self) -> FloatArray:
        return homogeneous(rpy_to_matrix(self.rpy), self.xyz)

    @classmethod
    def from_matrix(cls, T: Any) -> Origin:
        T = np.asarray(T, dtype=float)
        return cls(xyz=T[:3, 3].tolist(), rpy=matrix_to_rpy(T[:3, :3]))

    @classmethod
    def from_dict(cls, d: Any, name: str = "origin") -> Origin:
        d = d or {}
        return cls(
            _vec3(d.get("xyz"), name + ".xyz", (0, 0, 0)),
            _vec3(d.get("rpy"), name + ".rpy", (0, 0, 0)),
        )

    def to_dict(self) -> dict:
        return {"xyz": list(self.xyz), "rpy": list(self.rpy)}


@dataclass
class Visual:
    """One drawn primitive of a link (does not affect kinematics or dynamics)."""

    shape: str  # box | cylinder | sphere
    size: list[float]  # box: [x, y, z]; cylinder: [length, radius, inner_radius]; sphere: [radius]
    origin: Origin = field(default_factory=Origin)  # in the link frame; cylinder axis = local z
    color: str | None = None

    @classmethod
    def from_dict(cls, d: Any, name: str) -> Visual:
        shape = d.get("shape")
        if shape not in SHAPES:
            raise RobotModelError(
                f"{name}: forma desconocida {shape!r} (válidas: {', '.join(SHAPES)})"
            )
        size = [float(x) for x in d.get("size", [])]
        need = {"box": 3, "cylinder": 2, "sphere": 1}[shape]
        if len(size) < need or len(size) > need + (1 if shape == "cylinder" else 0):
            raise RobotModelError(
                f"{name}: '{shape}' necesita {need} dimensiones, recibidas {len(size)}"
            )
        if not all(math.isfinite(x) and x >= 0 for x in size) or not all(
            x > 0 for x in size[:need]
        ):
            raise RobotModelError(f"{name}: las dimensiones deben ser finitas y positivas")
        col = d.get("color")
        return cls(
            shape,
            size,
            Origin.from_dict(d.get("origin"), name + ".origin"),
            col if isinstance(col, str) else None,
        )

    def to_dict(self) -> dict:
        out: dict[str, Any] = {
            "shape": self.shape,
            "size": list(self.size),
            "origin": self.origin.to_dict(),
        }
        if self.color:
            out["color"] = self.color
        return out


INERTIA_KEYS = ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")


@dataclass
class Inertial:
    """Dynamic data of a link. ``None`` = unknown (never silently defaulted).

    ``com`` is in the link frame; ``inertia`` is the tensor *about the CoM* with the
    axes parallel to the link frame, as ``[ixx, iyy, izz, ixy, ixz, iyz]``.
    ``source`` records where the numbers come from so the UI can label them.
    """

    mass: float | None = None
    com: list[float] | None = None
    inertia: list[float] | None = None
    density: float | None = None  # kg/m^3, only used by the explicit estimation tool
    material: str | None = None
    source: str = "user"  # user | estimated | repo
    assumptions: list[str] = field(default_factory=list)

    @property
    def defined(self) -> bool:
        return self.mass is not None and self.com is not None and self.inertia is not None

    @property
    def empty(self) -> bool:
        return self.mass is None and self.com is None and self.inertia is None

    def tensor(self) -> FloatArray:
        i = self.inertia
        assert i is not None
        ixx, iyy, izz, ixy, ixz, iyz = i
        return np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])

    @staticmethod
    def pack(tensor: Any) -> list[float]:
        t = np.asarray(tensor, dtype=float)
        return [t[0, 0], t[1, 1], t[2, 2], t[0, 1], t[0, 2], t[1, 2]]

    @classmethod
    def from_dict(cls, d: Any, name: str) -> Inertial:
        d = d or {}
        inertia = d.get("inertia")
        if isinstance(inertia, dict):
            inertia = [inertia.get(k) for k in INERTIA_KEYS]
        if inertia is not None:
            inertia = [float(x) for x in inertia]
            if len(inertia) != 6:
                raise RobotModelError(f"{name}.inertia: se esperaban 6 valores {INERTIA_KEYS}")
        com = d.get("com")
        return cls(
            mass=_opt_float(d.get("mass"), name + ".mass"),
            com=None if com is None else _vec3(com, name + ".com"),
            inertia=inertia,
            density=_opt_float(d.get("density"), name + ".density"),
            material=d.get("material"),
            source=str(d.get("source", "user")),
            assumptions=[str(a) for a in d.get("assumptions", [])],
        )

    def to_dict(self) -> dict:
        return {
            "mass": self.mass,
            "com": self.com,
            "inertia": self.inertia,
            "density": self.density,
            "material": self.material,
            "source": self.source,
            "assumptions": list(self.assumptions),
        }


@dataclass
class Link:
    id: str
    kind: str = "link"  # base | link | tool
    visual: list[Visual] | None = None  # None = auto ("skeleton") visual derived by the viewer
    inertial: Inertial = field(default_factory=Inertial)
    color: str | None = None

    @classmethod
    def from_dict(cls, d: Any, idx: int) -> Link:
        name = f"links[{idx}]"
        if not isinstance(d, dict) or not isinstance(d.get("id"), str) or not d["id"]:
            raise RobotModelError(f"{name}: falta 'id' (texto no vacío)")
        vis = d.get("visual")
        return cls(
            id=d["id"],
            kind=str(d.get("kind", "link")),
            visual=None
            if vis is None
            else [Visual.from_dict(v, f"{name}.visual[{i}]") for i, v in enumerate(vis)],
            inertial=Inertial.from_dict(d.get("inertial"), name + ".inertial"),
            color=d.get("color"),
        )

    def to_dict(self) -> dict:
        return {
            "id": self.id,
            "kind": self.kind,
            "visual": None if self.visual is None else [v.to_dict() for v in self.visual],
            "inertial": self.inertial.to_dict(),
            "color": self.color,
        }


ACTUATOR_KEYS = (
    "gear_ratio",
    "rotor_inertia",
    "viscous_friction",
    "coulomb_friction",
    "effort_max",
)


@dataclass
class Joint:
    id: str
    type: str
    parent: str
    child: str
    origin: Origin = field(default_factory=Origin)
    axis: list[float] = field(default_factory=lambda: [0.0, 0.0, 1.0])
    pitch: float | None = None  # helical: m per rad
    lower: float | None = None  # unit: rad (R, H) or m (P). None = not defined
    upper: float | None = None
    vmax: float | None = None
    amax: float | None = None
    home: float = 0.0
    group: str | None = None  # joints expanded from one composite share a group
    #: Actuator data (stored; the engine does not use it yet, see docs).
    actuator: dict[str, float | None] = field(default_factory=lambda: dict.fromkeys(ACTUATOR_KEYS))

    @property
    def dof(self) -> int:
        return JOINT_TYPES.get(self.type, ("", 0, False))[1]

    @property
    def unit(self) -> str:
        return "m" if self.type == "P" else "rad" if self.type in ("R", "H") else ""

    def unit_axis(self) -> FloatArray:
        a = np.asarray(self.axis, dtype=float)
        return a / np.linalg.norm(a)

    @classmethod
    def from_dict(cls, d: Any, idx: int) -> Joint:
        name = f"joints[{idx}]"
        if not isinstance(d, dict):
            raise RobotModelError(f"{name}: debe ser un objeto")
        for key in ("id", "type", "parent", "child"):
            if not isinstance(d.get(key), str) or not d[key]:
                raise RobotModelError(f"{name}: falta '{key}'")
        act = dict.fromkeys(ACTUATOR_KEYS)
        for k, v in (d.get("actuator") or {}).items():
            if k in act:
                act[k] = _opt_float(v, f"{name}.actuator.{k}")
        return cls(
            id=d["id"],
            type=d["type"],
            parent=d["parent"],
            child=d["child"],
            origin=Origin.from_dict(d.get("origin"), name + ".origin"),
            axis=_vec3(d.get("axis"), name + ".axis", (0, 0, 1)),
            pitch=_opt_float(d.get("pitch"), name + ".pitch"),
            lower=_opt_float(d.get("lower"), name + ".lower"),
            upper=_opt_float(d.get("upper"), name + ".upper"),
            vmax=_opt_float(d.get("vmax"), name + ".vmax"),
            amax=_opt_float(d.get("amax"), name + ".amax"),
            home=_opt_float(d.get("home", 0.0), name + ".home") or 0.0,
            group=d.get("group"),
            actuator=act,
        )

    def to_dict(self) -> dict:
        return {
            "id": self.id,
            "type": self.type,
            "parent": self.parent,
            "child": self.child,
            "origin": self.origin.to_dict(),
            "axis": list(self.axis),
            "pitch": self.pitch,
            "lower": self.lower,
            "upper": self.upper,
            "vmax": self.vmax,
            "amax": self.amax,
            "home": self.home,
            "group": self.group,
            "actuator": dict(self.actuator),
        }


@dataclass(frozen=True)
class Issue:
    """A finding of :meth:`Robot.validate`."""

    level: str  # error | warning | info
    code: str
    message: str
    ref: str | None = None  # id of the offending link/joint

    def to_dict(self) -> dict:
        return {"level": self.level, "code": self.code, "message": self.message, "ref": self.ref}


@dataclass
class Robot:
    name: str = "Robot"
    description: str = ""
    links: list[Link] = field(default_factory=list)
    joints: list[Joint] = field(default_factory=list)
    gravity: list[float] = field(default_factory=lambda: [0.0, 0.0, -9.81])
    appearance: dict[str, Any] = field(default_factory=dict)
    provenance: dict[str, Any] = field(default_factory=dict)

    # ---------------------------------------------------------------- serialisation
    @classmethod
    def from_dict(cls, d: Any) -> Robot:
        if not isinstance(d, dict):
            raise RobotModelError("el robot debe ser un objeto JSON")
        if d.get("schema", SCHEMA) != SCHEMA:
            raise RobotModelError(
                f"esquema desconocido {d.get('schema')!r} (se esperaba '{SCHEMA}')"
            )
        version = d.get("version", VERSION)
        if not isinstance(version, int) or version > VERSION or version < 1:
            raise RobotModelError(
                f"versión de esquema no soportada: {version!r} (máxima {VERSION})"
            )
        links = d.get("links", [])
        joints = d.get("joints", [])
        if not isinstance(links, list) or not isinstance(joints, list):
            raise RobotModelError("'links' y 'joints' deben ser listas")
        if len(links) > 64 or len(joints) > 64:
            raise RobotModelError("demasiados componentes (máximo 64 enlaces y 64 articulaciones)")
        return cls(
            name=str(d.get("name", "Robot"))[:120],
            description=str(d.get("description", ""))[:2000],
            links=[Link.from_dict(x, i) for i, x in enumerate(links)],
            joints=[Joint.from_dict(x, i) for i, x in enumerate(joints)],
            gravity=_vec3(d.get("gravity"), "gravity", (0, 0, -9.81)),
            appearance=copy.deepcopy(d.get("appearance") or {}),
            provenance=copy.deepcopy(d.get("provenance") or {}),
        )

    def to_dict(self) -> dict:
        return {
            "schema": SCHEMA,
            "version": VERSION,
            "name": self.name,
            "description": self.description,
            "units": {"length": "m", "angle": "rad", "mass": "kg", "time": "s"},
            "conventions": {
                "rpy": "R = Rz(yaw)·Ry(pitch)·Rx(roll)",
                "joint": "T_parent→child(q) = Origin · Motion(axis, q)",
                "inertia": "[ixx, iyy, izz, ixy, ixz, iyz] about the CoM, axes parallel to the link frame",
            },
            "gravity": list(self.gravity),
            "links": [x.to_dict() for x in self.links],
            "joints": [x.to_dict() for x in self.joints],
            "appearance": copy.deepcopy(self.appearance),
            "provenance": copy.deepcopy(self.provenance),
        }

    def copy(self) -> Robot:
        return Robot.from_dict(self.to_dict())

    # ---------------------------------------------------------------- structure
    def link(self, link_id: str) -> Link:
        for lk in self.links:
            if lk.id == link_id:
                return lk
        raise KeyError(link_id)

    def validate(self) -> list[Issue]:
        """Structural + data checks. Never raises; ``error`` issues forbid analysis."""
        out: list[Issue] = []

        def err(code: str, msg: str, ref: str | None = None) -> None:
            out.append(Issue("error", code, msg, ref))

        def warn(code: str, msg: str, ref: str | None = None) -> None:
            out.append(Issue("warning", code, msg, ref))

        link_ids = [lk.id for lk in self.links]
        joint_ids = [j.id for j in self.joints]
        for what, ids in (("enlace", link_ids), ("articulación", joint_ids)):
            for dup in sorted({i for i in ids if ids.count(i) > 1}):
                err("duplicate_id", f"El identificador de {what} '{dup}' está repetido.", dup)
        if set(link_ids) & set(joint_ids):
            err("id_clash", "Un enlace y una articulación no pueden compartir identificador.")
        if not self.links:
            err("no_links", "El robot no tiene enlaces: añade al menos la base.")
            return out

        by_id = {lk.id: lk for lk in self.links}
        for lk in self.links:
            if lk.kind not in LINK_KINDS:
                err("bad_kind", f"Tipo de enlace desconocido '{lk.kind}'.", lk.id)
            self._check_inertial(lk, err, warn)

        parent_of: dict[str, list[Joint]] = {}
        children_of: dict[str, list[Joint]] = {}
        for j in self.joints:
            spec = JOINT_TYPES.get(j.type)
            if spec is None:
                err("bad_type", f"Tipo de articulación desconocido '{j.type}'.", j.id)
            elif not spec[2]:
                err(
                    "unsupported_type",
                    f"El tipo {j.type} ({spec[0]}) es compuesto: constrúyelo con articulaciones R/P/F "
                    "(ver 'Articulación compuesta').",
                    j.id,
                )
            for end, role in ((j.parent, "padre"), (j.child, "hijo")):
                if end not in by_id:
                    err(
                        "dangling",
                        f"La articulación '{j.id}' apunta a un enlace {role} inexistente: '{end}'.",
                        j.id,
                    )
            if j.parent == j.child:
                err("self_loop", f"La articulación '{j.id}' conecta un enlace consigo mismo.", j.id)
            parent_of.setdefault(j.child, []).append(j)
            children_of.setdefault(j.parent, []).append(j)
            self._check_joint(j, err, warn)

        for lid, js in parent_of.items():
            if len(js) > 1:
                err(
                    "multiple_parents",
                    f"El enlace '{lid}' tiene {len(js)} articulaciones de entrada "
                    f"({', '.join(x.id for x in js)}): sería un lazo cerrado (robot paralelo, no soportado).",
                    lid,
                )
        for lid, js in children_of.items():
            if len(js) > 1:
                err(
                    "branching",
                    f"El enlace '{lid}' tiene {len(js)} articulaciones de salida "
                    f"({', '.join(x.id for x in js)}): las cadenas seriales no se ramifican.",
                    lid,
                )

        roots = [lk for lk in self.links if lk.id not in parent_of]
        if len(roots) == 0:
            err("cycle", "No hay enlace raíz: la cadena forma un ciclo.")
        elif len(roots) > 1:
            err(
                "disconnected",
                "Hay componentes desconectados; enlaces sin articulación de entrada: "
                + ", ".join(f"'{r.id}'" for r in roots)
                + ". Conéctalos con una articulación o elimínalos.",
                roots[1].id,
            )
        if roots and not any(
            e.level == "error" and e.code in ("multiple_parents", "branching") for e in out
        ):
            # walk from the root; anything unreachable is disconnected or in a cycle
            seen: set[str] = set()
            cur: str | None = roots[0].id
            while cur is not None and cur not in seen:
                seen.add(cur)
                nxt = [j for j in children_of.get(cur, []) if j.child in by_id]
                cur = nxt[0].child if nxt else None
            for lk in self.links:
                if lk.id not in seen and not (len(roots) > 1 and lk.id in {r.id for r in roots}):
                    err(
                        "cycle_or_island",
                        f"El enlace '{lk.id}' no es alcanzable desde la base (ciclo o isla).",
                        lk.id,
                    )
            if roots[0].kind != "base" and not any(e.level == "error" for e in out):
                warn(
                    "root_not_base",
                    f"La raíz '{roots[0].id}' no está marcada como 'base'.",
                    roots[0].id,
                )
        if not any(j.dof > 0 for j in self.joints) and not any(e.level == "error" for e in out):
            warn("no_dof", "El robot no tiene articulaciones móviles (0 grados de libertad).")
        return out

    @staticmethod
    def _check_joint(j: Joint, err: Any, warn: Any) -> None:
        a = np.asarray(j.axis, dtype=float)
        if j.type != "F" and (not np.all(np.isfinite(a)) or np.linalg.norm(a) < 1e-9):
            err("zero_axis", f"El eje de '{j.id}' es nulo: define una dirección.", j.id)
        if j.type == "H" and (j.pitch is None or j.pitch == 0.0):
            err(
                "no_pitch",
                f"La articulación helicoidal '{j.id}' necesita un paso distinto de 0 (m/rad).",
                j.id,
            )
        if j.type in ("F",):
            return
        if j.lower is not None and j.upper is not None and not j.lower < j.upper:
            err(
                "bad_limits",
                f"Límites incoherentes en '{j.id}': inferior ({j.lower}) ≥ superior ({j.upper}).",
                j.id,
            )
        if (
            j.lower is not None
            and j.home < j.lower - 1e-12
            or j.upper is not None
            and j.home > j.upper + 1e-12
        ):
            err(
                "home_outside",
                f"La posición de referencia de '{j.id}' ({j.home}) está fuera de sus límites.",
                j.id,
            )
        for name in ("vmax", "amax"):
            v = getattr(j, name)
            if v is not None and v <= 0:
                err("bad_rate", f"{name} de '{j.id}' debe ser positivo.", j.id)
        if j.lower is None or j.upper is None:
            warn(
                "limits_unknown",
                f"'{j.id}': límites articulares no definidos (se tratan como desconocidos).",
                j.id,
            )

    @staticmethod
    def _check_inertial(lk: Link, err: Any, warn: Any) -> None:
        iner = lk.inertial
        if iner.empty:
            return
        if iner.mass is not None and not iner.mass > 0:
            err("bad_mass", f"La masa de '{lk.id}' debe ser positiva.", lk.id)
        if iner.inertia is not None:
            try:
                check_physical_inertia(iner.tensor())
            except ValueError as exc:
                err("bad_inertia", f"Tensor de inercia no físico en '{lk.id}': {exc}", lk.id)
        if not iner.defined:
            warn(
                "inertial_partial",
                f"Datos dinámicos incompletos en '{lk.id}': faltan masa, CoM o inercia.",
                lk.id,
            )

    def is_valid(self) -> bool:
        return not any(i.level == "error" for i in self.validate())

    def ordered_joints(self) -> list[Joint]:
        """Joints from base to tip. Raises :class:`RobotModelError` if invalid."""
        errors = [i for i in self.validate() if i.level == "error"]
        if errors:
            raise RobotModelError("; ".join(e.message for e in errors))
        children = {j.parent: j for j in self.joints}
        root = next(lk for lk in self.links if lk.id not in {j.child for j in self.joints})
        out: list[Joint] = []
        cur = root.id
        while cur in children:
            out.append(children[cur])
            cur = children[cur].child
        return out

    def ordered_links(self) -> list[Link]:
        """Links from base to tip (the base first)."""
        joints = self.ordered_joints()
        root = next(lk for lk in self.links if lk.id not in {j.child for j in self.joints})
        return [root] + [self.link(j.child) for j in joints]

    def moving_joints(self) -> list[Joint]:
        return [j for j in self.ordered_joints() if j.dof > 0]

    @property
    def dof(self) -> int:
        return sum(j.dof for j in self.joints)

    def type_string(self) -> str:
        try:
            return "".join(j.type for j in self.moving_joints())
        except RobotModelError:
            return ""
