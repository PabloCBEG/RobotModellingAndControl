"""Generic rigid-body dynamics (recursive Newton-Euler) for any serial robot.

Formulation: world-frame Newton-Euler recursion, valid for ``R``, ``P``, ``H`` and
``F`` joints with arbitrary axes and offsets. Outputs are the joint efforts
``τ = M(q) q̈ + C(q, q̇) q̇ + g(q)`` (N·m for R/H, N for P; for H the effort is the
torque *conjugate to q*: ``τ = n·z + pitch·f·z``).

Hypotheses (always shown to the user): rigid links, ideal joints, **no friction,
no rotor/gear inertia, no actuator model, no external loads** (those fields are
stored in the model but not yet used). Results are only produced when *every
moving link* has mass, CoM and a physical inertia tensor defined; data flagged
``source="estimated"`` makes the result "estimado", never "validado".
"""

from __future__ import annotations

from typing import Any

import numpy as np
from numpy.typing import ArrayLike

from ..transforms import FloatArray
from .kinematics import Chain
from .model import Robot


def dynamics_availability(robot: Robot) -> dict[str, Any]:
    """Which analyses the *currently defined* data supports, and what is missing."""
    try:
        chain = Chain(robot)
    except ValueError as exc:
        return {
            "status": "no_disponible",
            "level": "geometric",
            "missing": [str(exc)],
            "kinematics": False,
            "dynamics": False,
            "estimated": False,
        }
    missing: list[str] = []
    estimated = False
    moving_after = False
    tool_massless = False
    # Every link that moves relative to the base needs full inertial data.
    links = robot.ordered_links()
    first_moving = next((i for i, j in enumerate(chain.joints) if j.dof > 0), None)
    for k, lk in enumerate(links[1:], start=0):
        if first_moving is None or k < first_moving:
            continue  # rigidly attached to the base
        moving_after = True
        iner = lk.inertial
        if lk.kind == "tool" and iner.empty:
            tool_massless = (
                True  # an unspecified tool is an explicit, reported zero-load assumption
            )
            continue
        if iner.mass is None:
            missing.append(f"masa de '{lk.id}'")
        if iner.com is None:
            missing.append(f"centro de masas de '{lk.id}'")
        if iner.inertia is None:
            missing.append(f"tensor de inercia de '{lk.id}'")
        if iner.source == "estimated" and iner.defined:
            estimated = True
    ok = moving_after and not missing
    return {
        "kinematics": True,
        "dynamics": bool(ok),
        "estimated": bool(ok and estimated),
        "level": ("dynamic" if ok else "kinematic") if chain.n else "geometric",
        "status": "no_disponible" if not ok else ("estimado" if estimated else "calculado"),
        "missing": missing,
        "unused_data": [
            "fricción, inercia de rotor/reductor y modelo de actuador (se guardan, no se usan aún)",
            "cargas externas (no implementadas)",
        ],
        "hypotheses": [
            "sólidos rígidos, articulaciones ideales, sin fricción ni actuadores",
            "gravedad = vector del modelo (m/s²)",
            *(["herramienta sin masa definida: se trata como carga nula"] if tool_massless else []),
        ],
    }


class Dynamics:
    """Recursive Newton-Euler for a valid, dynamically complete robot."""

    def __init__(self, robot: Robot) -> None:
        avail = dynamics_availability(robot)
        if not avail["dynamics"]:
            raise ValueError(
                "dinámica no disponible; faltan: "
                + ", ".join(avail["missing"] or ["articulaciones móviles"])
            )
        self.robot = robot
        self.chain = Chain(robot)
        self.gravity = np.asarray(robot.gravity, dtype=float)
        links = robot.ordered_links()[1:]  # link i is the child of joint i
        self._mass: list[float] = []
        self._com: list[FloatArray] = []
        self._inertia: list[FloatArray] = []
        for lk in links:
            iner = lk.inertial
            if iner.defined:
                assert iner.mass is not None and iner.com is not None
                self._mass.append(float(iner.mass))
                self._com.append(np.asarray(iner.com, dtype=float))
                self._inertia.append(iner.tensor())
            else:  # link rigidly fixed to the base side: contributes nothing that moves
                self._mass.append(0.0)
                self._com.append(np.zeros(3))
                self._inertia.append(np.zeros((3, 3)))

    def _rnea(self, q: FloatArray, qd: FloatArray, qdd: FloatArray, gravity: bool) -> FloatArray:
        ch = self.chain
        pre, post = ch.frames(q)
        m = len(ch.joints)
        zero = np.zeros(3)
        omega: FloatArray = zero.copy()
        alpha: FloatArray = zero.copy()
        # base acceleration trick: accelerating the base by −g is equivalent to gravity
        acc: FloatArray = -self.gravity if gravity else zero.copy()
        p_prev: FloatArray = zero.copy()  # origin of the previous body frame (world)
        omegas, alphas, acc_c, o_pre, c_world, I_world = [], [], [], [], [], []
        for i in range(m):
            info = ch.info[i]
            j = ch.joints[i]
            o = pre[i, :3, 3]
            R_pre = pre[i, :3, :3]
            z = R_pre @ ch._axis[i]
            r_o = o - p_prev
            a_o = acc + np.cross(alpha, r_o) + np.cross(omega, np.cross(omega, r_o))
            p_i = post[i, :3, 3]
            if info.index is None:  # fixed
                acc = a_o
            else:
                k = info.index
                w_rel = z * qd[k] if j.type in ("R", "H") else zero
                al_rel = z * qdd[k] if j.type in ("R", "H") else zero
                new_alpha = alpha + al_rel + np.cross(omega, w_rel)
                if j.type in ("P", "H"):
                    h = 1.0 if j.type == "P" else (j.pitch or 0.0)
                    s = p_i - o  # relative displacement of the frame origin along z
                    v_rel = z * (h * qd[k])
                    a_rel = z * (h * qdd[k])
                    acc = (
                        a_o
                        + np.cross(alpha, s)
                        + np.cross(omega, np.cross(omega, s))
                        + 2.0 * np.cross(omega, v_rel)
                        + a_rel
                    )
                else:
                    acc = a_o
                omega = omega + w_rel
                alpha = new_alpha
            R_i = post[i, :3, :3]
            c = p_i + R_i @ self._com[i]
            rc = c - p_i
            acc_c.append(acc + np.cross(alpha, rc) + np.cross(omega, np.cross(omega, rc)))
            omegas.append(omega)
            alphas.append(alpha)
            o_pre.append(o)
            c_world.append(c)
            I_world.append(R_i @ self._inertia[i] @ R_i.T)
            p_prev = p_i
        tau = np.zeros(ch.n)
        f_next: FloatArray = zero.copy()
        n_next: FloatArray = zero.copy()
        o_next: FloatArray = zero.copy()
        for i in reversed(range(m)):
            F = self._mass[i] * acc_c[i]
            f = f_next + F
            n = (
                n_next
                + np.cross(o_next - o_pre[i], f_next)
                + np.cross(c_world[i] - o_pre[i], F)
                + I_world[i] @ alphas[i]
                + np.cross(omegas[i], I_world[i] @ omegas[i])
            )
            info = ch.info[i]
            if info.index is not None:
                z = pre[i, :3, :3] @ ch._axis[i]
                t = info.type
                if t == "R":
                    tau[info.index] = float(n @ z)
                elif t == "P":
                    tau[info.index] = float(f @ z)
                else:
                    tau[info.index] = float(n @ z + (ch.joints[i].pitch or 0.0) * (f @ z))
            f_next, n_next, o_next = f, n, o_pre[i]
        return tau

    # ------------------------------------------------------------------ public API
    def inverse(self, q: ArrayLike, qd: ArrayLike, qdd: ArrayLike) -> FloatArray:
        """Joint efforts for the given motion (gravity included)."""
        q = self.chain.check_q(q)
        return self._rnea(q, self.chain.check_q(qd), self.chain.check_q(qdd), True)

    def gravity_torque(self, q: ArrayLike) -> FloatArray:
        z = np.zeros(self.chain.n)
        return self._rnea(self.chain.check_q(q), z, z, True)

    def bias(self, q: ArrayLike, qd: ArrayLike) -> FloatArray:
        """``C(q,q̇)q̇`` (Coriolis + centrifugal), without gravity."""
        z = np.zeros(self.chain.n)
        return self._rnea(self.chain.check_q(q), self.chain.check_q(qd), z, False)

    def mass_matrix(self, q: ArrayLike) -> FloatArray:
        q = self.chain.check_q(q)
        n = self.chain.n
        z = np.zeros(n)
        M = np.zeros((n, n))
        for k in range(n):
            e = np.zeros(n)
            e[k] = 1.0
            M[:, k] = self._rnea(q, z, e, False)
        return 0.5 * (M + M.T)

    def forward(self, q: ArrayLike, qd: ArrayLike, tau: ArrayLike) -> FloatArray:
        """Joint accelerations ``q̈ = M⁻¹ (τ − C q̇ − g)``."""
        q = self.chain.check_q(q)
        rhs = self.chain.check_q(tau) - self._rnea(
            q, self.chain.check_q(qd), np.zeros(self.chain.n), True
        )
        return np.asarray(np.linalg.solve(self.mass_matrix(q), rhs), dtype=np.float64)

    def potential_energy(self, q: ArrayLike) -> float:
        links = self.chain.link_frames(q)
        U = 0.0
        for i, (mass, com) in enumerate(zip(self._mass, self._com, strict=True)):
            c = (links[i + 1] @ np.append(com, 1.0))[:3]
            U -= mass * float(self.gravity @ c)
        return U
