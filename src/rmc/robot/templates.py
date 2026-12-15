"""Predefined robots, generated with the *same* structures as hand-built ones.

Every template is a function returning a :class:`~rmc.robot.model.Robot`; there is
no per-topology code in the engine. All of them go through :class:`SerialBuilder`,
which is also what the editor operations use.

* ``rrp_reference`` is built from the repository's own data (DH table, link
  cylinders, masses, inertias of :mod:`rmc.kinematics` / :mod:`rmc.parameters`).
* The other templates are **teaching examples**: their dimensions and strokes are
  parameters chosen by the caller (defaults are round example numbers, *not* a real
  robot). Their dynamic data is left undefined.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import Any

import numpy as np

from ..kinematics import ArmKinematics, JointType
from ..parameters import RobotParameters, default_parameters
from ..transforms import FloatArray, homogeneous
from .model import Inertial, Joint, Link, Origin, Robot, Visual, matrix_to_rpy


def rod(
    a: Any, b: Any, radius: float, inner: float | None = None, color: str | None = None
) -> Visual:
    """Cylinder primitive spanning points ``a``→``b`` (link-frame coordinates)."""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    v = b - a
    length = float(np.linalg.norm(v))
    if length < 1e-9:
        raise ValueError("rod: los extremos coinciden")
    z = v / length
    helper = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    x = np.cross(helper, z)
    x /= np.linalg.norm(x)
    R = np.column_stack([x, np.cross(z, x), z])
    size = [length, radius] + ([inner] if inner else [])
    return Visual("cylinder", size, Origin(((a + b) / 2).tolist(), matrix_to_rpy(R)), color)


class SerialBuilder:
    """Fluent construction of a serial robot (base → joints/links)."""

    def __init__(self, name: str, description: str = "") -> None:
        self.robot = Robot(name=name, description=description)
        self.robot.links.append(Link("base", kind="base"))
        self._tip = "base"

    def joint(
        self,
        jtype: str,
        jid: str,
        *,
        xyz: Any = (0, 0, 0),
        rpy: Any = (0, 0, 0),
        axis: Any = (0, 0, 1),
        lower: float | None = None,
        upper: float | None = None,
        vmax: float | None = None,
        home: float = 0.0,
        pitch: float | None = None,
        link: str | None = None,
        kind: str = "link",
        visual: list[Visual] | None = None,
        group: str | None = None,
    ) -> SerialBuilder:
        lid = link or f"link_{jid}"
        self.robot.joints.append(
            Joint(
                id=jid,
                type=jtype,
                parent=self._tip,
                child=lid,
                origin=Origin([float(x) for x in xyz], [float(x) for x in rpy]),
                axis=[float(x) for x in axis],
                pitch=pitch,
                lower=lower,
                upper=upper,
                vmax=vmax,
                home=home,
                group=group,
            )
        )
        self.robot.links.append(Link(lid, kind=kind, visual=visual))
        self._tip = lid
        return self

    def tool(
        self, xyz: Any = (0, 0, 0), rpy: Any = (0, 0, 0), jid: str = "tool_mount"
    ) -> SerialBuilder:
        return self.joint("F", jid, xyz=xyz, rpy=rpy, link="tool", kind="tool")

    def set_visual(self, link_id: str, visual: list[Visual] | None) -> SerialBuilder:
        self.robot.link(link_id).visual = visual
        return self

    def build(self) -> Robot:
        return self.robot


# ----------------------------------------------------------------------------- composites
def composite_joint(kind: str, jid: str, *, axis: Any = (0, 0, 1)) -> list[dict[str, Any]]:
    """Expansion of C / S / PL joints into simple joints (for ``add_segment``).

    * ``C``  cylindrical: R and P about/along the same axis.
    * ``S``  spherical: three concurrent R about z, y, x (intrinsic ZYX; singular at pitch ±π/2).
    * ``PL`` planar: P along x, P along y, R about z.
    """
    if kind == "C":
        return [
            {"type": "R", "id": f"{jid}_r", "axis": list(axis), "group": jid},
            {"type": "P", "id": f"{jid}_p", "axis": list(axis), "group": jid},
        ]
    if kind == "S":
        return [
            {"type": "R", "id": f"{jid}_z", "axis": [0, 0, 1], "group": jid},
            {"type": "R", "id": f"{jid}_y", "axis": [0, 1, 0], "group": jid},
            {"type": "R", "id": f"{jid}_x", "axis": [1, 0, 0], "group": jid},
        ]
    if kind == "PL":
        return [
            {"type": "P", "id": f"{jid}_x", "axis": [1, 0, 0], "group": jid},
            {"type": "P", "id": f"{jid}_y", "axis": [0, 1, 0], "group": jid},
            {"type": "R", "id": f"{jid}_z", "axis": [0, 0, 1], "group": jid},
        ]
    raise ValueError(f"articulación compuesta desconocida: {kind!r}")


# ----------------------------------------------------------------------------- templates
EXAMPLE_NOTE = (
    "Plantilla didáctica: las dimensiones y los recorridos son parámetros de ejemplo, "
    "no corresponden a un robot real. Los datos dinámicos están sin definir."
)
_PROV = {"kind": "template", "note": EXAMPLE_NOTE}


def _base_visual(h: float = 0.0, r: float = 0.12) -> list[Visual]:
    out = [Visual("box", [0.5, 0.5, 0.06], Origin([0, 0, -0.03], [0, 0, 0]))]
    if h > 0:
        out.append(rod([0, 0, 0], [0, 0, h], r * 0.5))
    return out


def cartesian(sx: float = 1.0, sy: float = 1.0, sz: float = 0.8, h: float = 0.2) -> Robot:
    """PPP gantry: ``p = (x0 + q1, y0 + q2, h + q3)``."""
    b = SerialBuilder("Cartesiano PPP", "Tres prismáticas ortogonales (pórtico).")
    b.robot.link("base").visual = _base_visual()
    b.joint(
        "P",
        "x",
        xyz=(0, 0, h),
        axis=(1, 0, 0),
        lower=0.0,
        upper=sx,
        visual=[rod([0, 0, 0], [0.2, 0, 0], 0.03)],
    )
    b.joint(
        "P", "y", axis=(0, 1, 0), lower=0.0, upper=sy, visual=[rod([0, 0, 0], [0, 0.2, 0], 0.03)]
    )
    b.joint(
        "P", "z", axis=(0, 0, 1), lower=0.0, upper=sz, visual=[rod([0, 0, 0], [0, 0, -0.3], 0.03)]
    )
    b.tool(xyz=(0, 0, -0.3))
    b.robot.provenance = dict(_PROV)
    return b.build()


def cylindrical(h: float = 0.4, lift: float = 0.6, reach: float = 0.8) -> Robot:
    """RPP: ``p = (r cos q1, r sin q1, h + z)`` with ``z = q2`` and ``r = q3``."""
    b = SerialBuilder("Cilíndrico RPP", "Giro de base, elevación vertical y extensión radial.")
    b.robot.link("base").visual = _base_visual(h)
    b.joint(
        "R",
        "theta",
        xyz=(0, 0, h),
        axis=(0, 0, 1),
        lower=-math.pi,
        upper=math.pi,
        visual=[Visual("cylinder", [0.1, 0.14], Origin([0, 0, 0.05], [0, 0, 0]))],
    )
    b.joint(
        "P", "z", axis=(0, 0, 1), lower=0.0, upper=lift, visual=[rod([0, 0, 0], [0, 0, 0.25], 0.05)]
    )
    b.joint(
        "P", "r", axis=(1, 0, 0), lower=0.0, upper=reach, visual=[rod([0, 0, 0], [0.3, 0, 0], 0.03)]
    )
    b.tool(xyz=(0.1, 0, 0))
    b.robot.provenance = dict(_PROV)
    return b.build()


def spherical(h: float = 0.4, reach: float = 0.8) -> Robot:
    """RRP polar: ``p = (r cosφ cosθ, r cosφ sinθ, h + r sinφ)``; φ>0 raises the arm."""
    b = SerialBuilder("Esférico (polar) RRP", "Giro, elevación y extensión radial.")
    b.robot.link("base").visual = _base_visual(h)
    b.joint(
        "R",
        "theta",
        xyz=(0, 0, h),
        axis=(0, 0, 1),
        lower=-math.pi,
        upper=math.pi,
        visual=[Visual("cylinder", [0.1, 0.14], Origin([0, 0, 0.05], [0, 0, 0]))],
    )
    b.joint(
        "R",
        "phi",
        axis=(0, -1, 0),
        lower=-math.pi / 2,
        upper=math.pi / 2,
        visual=[Visual("sphere", [0.09], Origin([0, 0, 0], [0, 0, 0]))],
    )
    b.joint(
        "P",
        "r",
        axis=(1, 0, 0),
        lower=0.2,
        upper=reach,
        home=0.2,
        visual=[rod([0, 0, 0], [0.3, 0, 0], 0.035)],
    )
    b.tool(xyz=(0.1, 0, 0))
    b.robot.provenance = dict(_PROV)
    return b.build()


def scara(a1: float = 0.4, a2: float = 0.3, h: float = 0.5, stroke: float = 0.2) -> Robot:
    """RRPR: ``p = (a1 c1 + a2 c12, a1 s1 + a2 s12, h − q3)``; q3 > 0 moves down."""
    b = SerialBuilder(
        "SCARA RRPR", "Dos giros verticales, descenso prismático y giro de herramienta."
    )
    b.robot.link("base").visual = _base_visual(h)
    b.joint(
        "R",
        "q1",
        xyz=(0, 0, h),
        axis=(0, 0, 1),
        lower=-2.4,
        upper=2.4,
        visual=[rod([0, 0, 0], [a1, 0, 0], 0.04)],
    )
    b.joint(
        "R",
        "q2",
        xyz=(a1, 0, 0),
        axis=(0, 0, 1),
        lower=-2.4,
        upper=2.4,
        visual=[rod([0, 0, 0], [a2, 0, 0], 0.035)],
    )
    b.joint(
        "P",
        "q3",
        xyz=(a2, 0, 0),
        axis=(0, 0, -1),
        lower=0.0,
        upper=stroke,
        visual=[rod([0, 0, 0], [0, 0, -0.25], 0.02)],
    )
    b.joint(
        "R",
        "q4",
        xyz=(0, 0, -0.25),
        axis=(0, 0, 1),
        lower=-math.pi,
        upper=math.pi,
        visual=[Visual("cylinder", [0.05, 0.03], Origin([0, 0, -0.025], [0, 0, 0]))],
    )
    b.tool(xyz=(0, 0, -0.05))
    b.robot.provenance = dict(_PROV)
    return b.build()


def articulated(h: float = 0.4, a2: float = 0.5, a3: float = 0.4, wrist: bool = False) -> Robot:
    """Anthropomorphic RRR (optionally with a 3R spherical wrist → 6R).

    ``p = Rz(q1)·(a2 c2 + a3 c23, 0, h + a2 s2 + a3 s23)``; positive q2/q3 raise the arm.
    """
    b = SerialBuilder(
        "Articulado " + ("6R" if wrist else "RRR"), "Brazo antropomórfico de revolutas."
    )
    b.robot.link("base").visual = _base_visual(h)
    b.joint(
        "R",
        "q1",
        xyz=(0, 0, h),
        axis=(0, 0, 1),
        lower=-math.pi,
        upper=math.pi,
        visual=[Visual("cylinder", [0.12, 0.09], Origin([0, 0, 0.06], [0, 0, 0]))],
    )
    b.joint(
        "R",
        "q2",
        axis=(0, -1, 0),
        lower=-math.pi / 2,
        upper=math.pi,
        visual=[rod([0, 0, 0], [a2, 0, 0], 0.04)],
    )
    b.joint(
        "R",
        "q3",
        xyz=(a2, 0, 0),
        axis=(0, -1, 0),
        lower=-2.6,
        upper=2.6,
        visual=[rod([0, 0, 0], [a3, 0, 0], 0.033)],
    )
    if wrist:
        b.joint(
            "R",
            "q4",
            xyz=(a3, 0, 0),
            axis=(1, 0, 0),
            lower=-math.pi,
            upper=math.pi,
            visual=[Visual("cylinder", [0.08, 0.03], Origin([0.04, 0, 0], [0, math.pi / 2, 0]))],
        )
        b.joint(
            "R",
            "q5",
            axis=(0, -1, 0),
            lower=-2.0,
            upper=2.0,
            visual=[Visual("sphere", [0.04], Origin([0, 0, 0], [0, 0, 0]))],
        )
        b.joint(
            "R",
            "q6",
            axis=(1, 0, 0),
            lower=-math.pi,
            upper=math.pi,
            visual=[Visual("cylinder", [0.05, 0.025], Origin([0.025, 0, 0], [0, math.pi / 2, 0]))],
        )
        b.tool(xyz=(0.05, 0, 0))
    else:
        b.tool(xyz=(a3, 0, 0))
    b.robot.provenance = dict(_PROV)
    return b.build()


def planar_2r(a1: float = 0.5, a2: float = 0.4) -> Robot:
    """Planar 2R in the xy plane: classic textbook case (singular at q2 = 0, π)."""
    b = SerialBuilder("Planar 2R", "Dos revolutas verticales (caso de libro).")
    b.robot.link("base").visual = _base_visual(0.2)
    b.joint(
        "R",
        "q1",
        xyz=(0, 0, 0.2),
        axis=(0, 0, 1),
        lower=-math.pi,
        upper=math.pi,
        visual=[rod([0, 0, 0], [a1, 0, 0], 0.04)],
    )
    b.joint(
        "R",
        "q2",
        xyz=(a1, 0, 0),
        axis=(0, 0, 1),
        lower=-2.8,
        upper=2.8,
        visual=[rod([0, 0, 0], [a2, 0, 0], 0.035)],
    )
    b.tool(xyz=(a2, 0, 0))
    b.robot.provenance = dict(_PROV)
    return b.build()


# ----------------------------------------------------------------------------- RRP reference
def _a0(dh_joint: Any) -> FloatArray:
    """``A_i(0)``: DH transform at q = 0 (``A_i(q) = Motion(q) · A_i(0)``)."""
    return np.asarray(dh_joint.transform(0.0), dtype=float)


def rrp_reference(
    params: RobotParameters | None = None, limits: list[tuple[float, float]] | None = None
) -> Robot:
    """The repository's 3-DOF R-R-P arm, expressed in the generic model.

    ``T = B0 · M1 · A1(0) · M2 · A2(0) · M3 · A3(0)`` where ``A_i(q) = M_i(q) · A_i(0)``
    and ``M_i`` is a rotation/translation along ``z`` of the previous frame. The
    DH frame *i* is therefore the frame of a fixed child of joint *i*; here link *i*
    keeps the moving frame and its geometry/inertia are re-expressed with ``A_i(0)``.
    Joint limits are **not** in the repository: pass ``limits`` (provisional values
    from :mod:`rmcsim.config`) or leave them undefined.
    """
    params = params or default_parameters()
    kin = ArmKinematics(params.dimensions)
    chain = kin.chain
    segs = params.link_segments()
    mass = params.link_mass_properties()
    d = params.dimensions

    robot = Robot(
        name="RRP de referencia (Fundamentos de Robótica)",
        description="Brazo R-R-P reducido del robot R-R-P-P-P-R del curso. Datos del repositorio.",
        gravity=[0.0, 0.0, -params.gravity],
        provenance={
            "kind": "repo",
            "source": "src/rmc/kinematics.py (arm_chain), src/rmc/parameters.py",
            "limits": "PROVISIONAL (no documentados en el repositorio)"
            if limits
            else "no definidos",
        },
    )
    base_vis = [
        Visual("box", [1.0, 1.0, 0.1], Origin([0, 0, -0.05], [0, 0, 0])),
        rod([0, 0, 0], [0, 0, d.L0], 0.05),
    ]
    robot.links.append(Link("base", "base", base_vis))
    parent = "base"
    for i, dj in enumerate(chain.joints):
        X = _a0(dj)
        Rx_ = X[:3, :3]
        origin = chain.base if i == 0 else _a0(chain.joints[i - 1])
        visual = [
            rod(
                (X @ np.append(s.start, 1.0))[:3],
                (X @ np.append(s.end, 1.0))[:3],
                s.outer_radius,
                s.inner_radius or None,
            )
            for s in segs[i]
        ]
        mp = mass[i]
        inertial = Inertial(
            mass=float(mp.mass),
            com=(X @ np.append(mp.com, 1.0))[:3].tolist(),
            inertia=Inertial.pack(Rx_ @ mp.inertia @ Rx_.T),
            material="del repositorio (cilindros huecos)",
            source="repo",
            assumptions=[
                "Masas/inercias de rmc.parameters (cilindros huecos de aluminio, sin motores)"
            ],
        )
        lo, hi = limits[i] if limits else (None, None)
        robot.joints.append(
            Joint(
                id=dj.name or f"q{i + 1}",
                type="R" if dj.joint_type is JointType.REVOLUTE else "P",
                parent=parent,
                child=f"link{i + 1}",
                origin=Origin.from_matrix(origin),
                axis=[0.0, 0.0, 1.0],
                lower=lo,
                upper=hi,
            )
        )
        robot.links.append(Link(f"link{i + 1}", "link", visual, inertial))
        parent = f"link{i + 1}"
    robot.joints.append(
        Joint("tool_mount", "F", parent, "tool", Origin.from_matrix(_a0(chain.joints[-1])))
    )
    robot.links.append(Link("tool", "tool"))
    return robot


TEMPLATES: dict[str, tuple[str, Callable[..., Robot]]] = {
    "rrp": ("RRP de referencia (repositorio)", rrp_reference),
    "cartesian": ("Cartesiano PPP", cartesian),
    "cylindrical": ("Cilíndrico RPP", cylindrical),
    "spherical": ("Esférico (polar) RRP", spherical),
    "scara": ("SCARA RRPR", scara),
    "articulated": ("Articulado RRR", articulated),
    "articulated6": ("Articulado 6R (con muñeca)", lambda **kw: articulated(wrist=True, **kw)),
    "planar2r": ("Planar 2R", planar_2r),
    "empty": ("Cadena vacía (solo la base)", lambda **_: SerialBuilder("Robot nuevo").build()),
}


def make_template(key: str, **params: float) -> Robot:
    if key not in TEMPLATES:
        raise KeyError(f"plantilla desconocida: {key!r}")
    return TEMPLATES[key][1](**params)


# silence "unused import" for helpers used by callers building on this module
__all__ = [
    "TEMPLATES",
    "SerialBuilder",
    "articulated",
    "cartesian",
    "composite_joint",
    "cylindrical",
    "homogeneous",
    "make_template",
    "planar_2r",
    "rod",
    "rrp_reference",
    "scara",
    "spherical",
]
