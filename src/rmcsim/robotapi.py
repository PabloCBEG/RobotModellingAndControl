"""Stateless JSON service for the generic robot builder (``/api/robot/*``).

Every call carries the robot description; the server keeps no model state. All
numbers come from :mod:`rmc.robot` (kinematics, dynamics, validation); the
browser only draws them.
"""

from __future__ import annotations

import threading
from typing import Any

import numpy as np

from rmc.robot import Chain, Dynamics, Robot, RobotModelError, dynamics_availability, ops
from rmc.robot import io as robot_io
from rmc.robot.motion import MotionError, RobotPlanner
from rmc.robot.templates import TEMPLATES, make_template, rrp_reference
from rmc.transforms import matrix_to_euler_zxz

from .config import SimConfig
from .robotprogram import generic_examples, run_robot_program

MAX_SAMPLES = 40000
CONVENTIONS = {
    "joint": "T_padre→hijo(q) = Origen · Movimiento(eje, q);  R: giro q rad, P: traslación q m, H: ambos (paso m/rad), F: rígida",
    "rpy": "R = Rz(yaw)·Ry(pitch)·Rx(roll) (convención URDF)",
    "jacobian": "J = [v; ω] (6×n) del origen del sistema de la punta, expresado en el mundo",
    "euler": "ZXZ intrínseco R = Rz(φ)·Rx(θ)·Rz(ψ), θ∈[0,π]",
    "units": "m, rad, kg, N, N·m, s",
}


def _flat(T: Any) -> list[float]:
    return np.asarray(T, dtype=float).reshape(-1).tolist()


def _robot(body: dict) -> Robot:
    return Robot.from_dict(body["robot"])


def _fail(exc: Exception) -> dict[str, Any]:
    return {"ok": False, "message": str(exc)}


class RobotService:
    def __init__(self, cfg: SimConfig | None = None) -> None:
        self.cfg = cfg or SimConfig()
        self.lock = threading.Lock()

    # ------------------------------------------------------------------ library
    def templates(self) -> list[dict[str, str]]:
        return [{"key": k, "name": name} for k, (name, _) in TEMPLATES.items()]

    def template(self, body: dict) -> dict[str, Any]:
        key = str(body["key"])
        params = {k: float(v) for k, v in (body.get("params") or {}).items()}
        if key == "rrp":
            limits = [(j.lower, j.upper) for j in self.cfg.joints]
            robot = rrp_reference(limits=limits)
            for j, spec in zip(robot.joints[:3], self.cfg.joints, strict=True):
                j.vmax = spec.vmax
        else:
            robot = make_template(key, **params)
        return self._with_issues(robot)

    @staticmethod
    def _with_issues(robot: Robot) -> dict[str, Any]:
        return {
            "ok": True,
            "robot": robot.to_dict(),
            "issues": [i.to_dict() for i in robot.validate()],
        }

    # ------------------------------------------------------------------ validation
    def validate(self, body: dict) -> dict[str, Any]:
        try:
            robot = _robot(body)
        except RobotModelError as exc:
            return {
                "ok": False,
                "valid": False,
                "message": str(exc),
                "issues": [
                    {"level": "error", "code": "malformed", "message": str(exc), "ref": None}
                ],
            }
        issues = robot.validate()
        valid = not any(i.level == "error" for i in issues)
        return {
            "ok": True,
            "valid": valid,
            "issues": [i.to_dict() for i in issues],
            "dof": robot.dof if valid else None,
            "type": robot.type_string() if valid else None,
            "availability": dynamics_availability(robot),
        }

    # ------------------------------------------------------------------ editing
    def edit(self, body: dict) -> dict[str, Any]:
        try:
            robot = _robot(body)
            op, a = str(body["op"]), body.get("args") or {}
            if op == "add_joint":
                out = ops.add_joint(
                    robot,
                    a["type"],
                    after=a.get("after"),
                    jid=a.get("id"),
                    axis=a.get("axis", (0, 0, 1)),
                    xyz=a.get("xyz", (0, 0, 0)),
                    rpy=a.get("rpy", (0, 0, 0)),
                    lower=a.get("lower"),
                    upper=a.get("upper"),
                    pitch=a.get("pitch"),
                )
            elif op == "add_composite":
                out = ops.add_composite(
                    robot,
                    a["kind"],
                    after=a.get("after"),
                    jid=a.get("id"),
                    axis=a.get("axis", (0, 0, 1)),
                )
            elif op == "remove_joint":
                out = ops.remove_joint(robot, a["id"])
            elif op == "duplicate_joint":
                out = ops.duplicate_joint(robot, a["id"])
            elif op == "move_joint":
                out = ops.move_joint(robot, a["id"], int(a["direction"]))
            else:
                return {"ok": False, "message": f"operación desconocida: {op!r}"}
        except (RobotModelError, KeyError, ValueError) as exc:
            return _fail(exc)
        return self._with_issues(out)

    def estimate(self, body: dict) -> dict[str, Any]:
        try:
            robot = _robot(body)
            iner = ops.estimate_inertial(
                robot, str(body["link"]), float(body["density"]), body.get("material")
            )
        except (RobotModelError, KeyError, ValueError) as exc:
            return _fail(exc)
        return {"ok": True, "inertial": iner.to_dict()}

    # ------------------------------------------------------------------ analysis
    def analyze(self, body: dict) -> dict[str, Any]:
        try:
            robot = _robot(body)
        except RobotModelError as exc:
            return {
                "ok": False,
                "valid": False,
                "message": str(exc),
                "issues": [
                    {"level": "error", "code": "malformed", "message": str(exc), "ref": None}
                ],
            }
        issues = robot.validate()
        out: dict[str, Any] = {
            "ok": True,
            "issues": [i.to_dict() for i in issues],
            "conventions": CONVENTIONS,
        }
        if any(i.level == "error" for i in issues):
            out.update(valid=False, availability=dynamics_availability(robot))
            return out
        chain = Chain(robot)
        q = np.asarray(body["q"], dtype=float) if body.get("q") is not None else chain.home
        try:
            q = chain.check_q(q)
        except ValueError as exc:
            return _fail(exc)
        pre, post = chain.frames(q)
        links = robot.ordered_links()
        frames = [np.eye(4)] + [post[i] for i in range(len(post))]
        tip = frames[-1]
        euler, lock = matrix_to_euler_zxz(tip[:3, :3])
        J = chain.jacobian(q)
        sing = chain.singularity(q)
        axes = chain.joint_axes_world(q)
        joints = []
        for i, info in enumerate(chain.info):
            j = chain.joints[i]
            joints.append(
                {
                    "id": j.id,
                    "type": j.type,
                    "index": info.index,
                    "unit": info.unit,
                    "parent": j.parent,
                    "child": j.child,
                    "group": j.group,
                    "q": None if info.index is None else float(q[info.index]),
                    "lower": j.lower,
                    "upper": j.upper,
                    "home": j.home,
                    "pitch": j.pitch,
                    "pre": _flat(pre[i]),
                    "axis_local": j.unit_axis().tolist() if j.dof else [0, 0, 1],
                    "axis_world": axes[i]["axis"],
                    "origin_world": axes[i]["origin"],
                }
            )
        availability = dynamics_availability(robot)
        out.update(
            valid=True,
            type=robot.type_string(),
            dof=chain.n,
            q=q.tolist(),
            links=[
                {
                    "id": lk.id,
                    "kind": lk.kind,
                    "T": _flat(frames[k]),
                    "visual": self._visual(lk),
                    "inertial": lk.inertial.to_dict(),
                    "auto_to": chain.joints[k].origin.xyz if k < len(chain.joints) else None,
                    "color": lk.color,
                }
                for k, lk in enumerate(links)
            ],
            joints=joints,
            appearance=robot.appearance,
            name=robot.name,
            tip={
                "T": _flat(tip),
                "position": tip[:3, 3].tolist(),
                "rotation": _flat(tip[:3, :3]),
                "euler_zxz": euler.tolist(),
                "gimbal_lock": bool(lock),
            },
            jacobian={"rows": 6, "cols": chain.n, "data": _flat(J)},
            singularity=sing,
            violations=chain.violations(q),
            availability=availability,
            status={
                "geometric": "calculado",
                "kinematic": "calculado",
                "dynamic": availability["status"],
            },
        )
        if body.get("dynamics") and availability["dynamics"]:
            dyn = Dynamics(robot)
            out["dynamics"] = {
                "status": availability["status"],
                "gravity_torque": dyn.gravity_torque(q).tolist(),
                "mass_matrix": _flat(dyn.mass_matrix(q)),
                "potential_energy": dyn.potential_energy(q),
                "hypotheses": availability["hypotheses"],
            }
        return out

    @staticmethod
    def _visual(lk: Any) -> list[dict[str, Any]] | None:
        if lk.visual is None:
            return None
        return [
            {"shape": v.shape, "size": v.size, "matrix": _flat(v.origin.matrix()), "color": v.color}
            for v in lk.visual
        ]

    def ik(self, body: dict) -> dict[str, Any]:
        try:
            robot = _robot(body)
            chain = Chain(robot)
            rot = body.get("rotation")
            res = chain.inverse(
                body["p"],
                body.get("q_ref"),
                target_rotation=None if rot is None else np.asarray(rot).reshape(3, 3),
                restarts=min(int(body.get("restarts", 24)), 100),
                seed=int(body.get("seed", 0)),
            )
        except (RobotModelError, ValueError, KeyError) as exc:
            return _fail(exc)
        return {"ok": True, **res}

    def workspace(self, body: dict) -> dict[str, Any]:
        try:
            chain = Chain(_robot(body))
            res = chain.sample_workspace(
                min(int(body.get("n", 8000)), MAX_SAMPLES), int(body.get("seed", 0))
            )
        except (RobotModelError, ValueError, KeyError) as exc:
            return _fail(exc)
        return {"ok": True, **res}

    def dynamics(self, body: dict) -> dict[str, Any]:
        try:
            robot = _robot(body)
            avail = dynamics_availability(robot)
            if not avail["dynamics"]:
                return {"ok": True, "available": False, **avail}
            dyn = Dynamics(robot)
            q = dyn.chain.check_q(body["q"])
            qd = np.asarray(body.get("qd", np.zeros(dyn.chain.n)), dtype=float)
            qdd = np.asarray(body.get("qdd", np.zeros(dyn.chain.n)), dtype=float)
            return {
                "ok": True,
                "available": True,
                **avail,
                "tau": dyn.inverse(q, qd, qdd).tolist(),
                "gravity_torque": dyn.gravity_torque(q).tolist(),
                "bias": dyn.bias(q, qd).tolist(),
                "mass_matrix": _flat(dyn.mass_matrix(q)),
                "potential_energy": dyn.potential_energy(q),
            }
        except (RobotModelError, ValueError, KeyError) as exc:
            return _fail(exc)

    # ------------------------------------------------------------------ motion & programs
    def move(self, body: dict) -> dict[str, Any]:
        """One planned move: ``kind`` = joint | to | linear (see :mod:`rmc.robot.motion`)."""
        try:
            robot = _robot(body)
            chain = Chain(robot)
            planner = RobotPlanner(chain)
            q0 = chain.check_q(body["q0"])
            speed = float(body.get("speed", 1.0))
            duration = None if body.get("duration") is None else float(body["duration"])
            dyn = bool(body.get("dynamics"))
            kind = body["kind"]
            if kind == "joint":
                tl = planner.joint_move(q0, body["target"], speed, duration, dyn)
            elif kind == "to":
                tl = planner.joint_move_to_point(q0, body["target"], speed, duration, dyn)
            elif kind == "linear":
                tl = planner.linear_move(q0, body["target"], speed, duration, dyn)
            else:
                return {
                    "ok": False,
                    "category": "request",
                    "message": f"movimiento desconocido: {kind!r}",
                }
        except MotionError as exc:
            return {
                "ok": False,
                "category": exc.category,
                "message": str(exc),
                "violations": exc.info.get("violations", []),
            }
        except (RobotModelError, ValueError, KeyError) as exc:
            return {"ok": False, "category": "request", "message": str(exc)}
        return {"ok": True, "timeline": tl.to_json(5)}

    def program(self, body: dict) -> dict[str, Any]:
        try:
            robot = _robot(body)
            with self.lock:
                res = run_robot_program(str(body["code"]), robot, body.get("q0"))
        except (RobotModelError, ValueError) as exc:
            return _fail(exc)
        return {"ok_request": True, **res}

    def examples(self) -> list[dict[str, str]]:
        return generic_examples()

    def compare(self, body: dict) -> dict[str, Any]:
        rows = []
        for raw in list(body.get("robots", []))[:6]:
            try:
                robot = Robot.from_dict(raw)
                issues = robot.validate()
                valid = not any(i.level == "error" for i in issues)
                row: dict[str, Any] = {"name": robot.name, "valid": valid}
                if valid:
                    chain = Chain(robot)
                    av = dynamics_availability(robot)
                    row.update(
                        dof=chain.n,
                        type=robot.type_string(),
                        dynamics=av["status"],
                        tip_home=chain.position(chain.home).tolist(),
                    )
                    masses = [
                        lk.inertial.mass for lk in robot.ordered_links()[1:] if lk.kind != "tool"
                    ]
                    row["mass_total"] = (
                        sum(masses) if masses and all(m is not None for m in masses) else None
                    )  # type: ignore[arg-type]
                    try:
                        ws = chain.sample_workspace(1500)
                        row["max_radius"] = ws["max_radius"]
                        row["bbox_min"], row["bbox_max"] = ws["bbox_min"], ws["bbox_max"]
                    except ValueError as exc:
                        row["workspace"] = str(exc)
                rows.append(row)
            except RobotModelError as exc:
                rows.append({"name": "?", "valid": False, "error": str(exc)})
        return {"ok": True, "rows": rows}

    # ------------------------------------------------------------------ import / export
    def import_(self, body: dict) -> dict[str, Any]:
        fmt, text = str(body.get("format", "json")), str(body.get("text", ""))
        warnings: list[str] = []
        try:
            if fmt == "json":
                robot = robot_io.from_json(text)
            elif fmt == "urdf":
                robot, warnings = robot_io.from_urdf(text)
            else:
                return {"ok": False, "message": f"formato desconocido: {fmt!r}"}
        except RobotModelError as exc:
            return _fail(exc)
        return {**self._with_issues(robot), "warnings": warnings}

    def export(self, body: dict) -> dict[str, Any]:
        fmt = str(body.get("format", "json"))
        try:
            robot = _robot(body)
            if fmt == "json":
                return {
                    "ok": True,
                    "text": robot_io.to_json(robot),
                    "warnings": [],
                    "filename": _slug(robot.name) + ".rmc.json",
                }
            if fmt == "urdf":
                xml, warnings = robot_io.to_urdf(robot)
                return {
                    "ok": True,
                    "text": xml,
                    "warnings": warnings,
                    "filename": _slug(robot.name) + ".urdf",
                }
        except RobotModelError as exc:
            return _fail(exc)
        return {"ok": False, "message": f"formato desconocido: {fmt!r}"}


def _slug(name: str) -> str:
    import re

    return re.sub(r"[^A-Za-z0-9._-]+", "_", name).strip("_") or "robot"
