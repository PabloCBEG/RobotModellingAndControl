"""Faithful Python ports of the legacy MATLAB deliverables (``legacy/matlab``).

Used only by the test-suite to (a) cross-check results that the legacy code
got right and (b) pin down, as regression tests, the defects it had.
The ports intentionally keep the original logic, including its bugs.
"""

from __future__ import annotations

import re
from pathlib import Path

import numpy as np

LEGACY_DIR = Path(__file__).resolve().parents[1] / "legacy" / "matlab"
L0, L1, L2, L3A, L3B = 1.0, 0.5, 1.0, 1.0, 0.5


def fk(q):
    """Entrega/A/CinematicaDirecta.m (position and Euler ZXZ)."""
    q1, q2, q3 = q
    s1, c1, s2, c2 = np.sin(q1), np.cos(q1), np.sin(q2), np.cos(q2)
    x = -c2 * (L3A + q3) - L2 * s2
    y = s1 * s2 * (L3A + q3) - L3B * c1 - L1 * c1 - L2 * c2 * s1
    z = L0 - L1 * s1 - L3B * s1 - c1 * s2 * (L3A + q3) + L2 * c1 * c2
    with np.errstate(invalid="ignore", divide="ignore"):
        theta = np.arctan2(np.sqrt(s1**2 + (-c1 * c2) ** 2), -c1 * s2)
        st = np.sin(theta)
        phi = np.arctan2(-c2 / st, -s1 * s2 / st)
        psi = np.arctan2(s1 / st, -c1 * c2 / st)
    return np.array([x, y, z]), np.array([phi, theta, psi])


def ik(p):
    """Entrega/A/CinematicaInversa.m, ported line by line (bugs included).

    Returns a (3, 4) array like the MATLAB function (columns = solutions).
    Printing of error messages is replaced by silently continuing, exactly
    as the original continued after printing.
    """
    x, y, z = p
    A = L1 + L3B
    R = np.sqrt((L0 - z) ** 2 + y**2)
    disc = 4 * x**2 * L2**2 - 4 * (x**2 + (R**2 - A**2)) * (L2**2 - (R**2 - A**2))
    with np.errstate(invalid="ignore", divide="ignore"):
        sq = np.sqrt(disc) if disc >= 0 else np.nan
        s2a = (-2 * x * L2 + sq) / (2 * (x**2 + (R**2 - A**2)))
        s2b = (-2 * x * L2 - sq) / (2 * (x**2 + (R**2 - A**2)))

    def clamp(s):
        if abs(s) < 1e-12:
            return 0.0
        if abs(s) > 1:
            return 0.0
        return s

    s2a, s2b = clamp(s2a), clamp(s2b)
    c2 = [np.sqrt(1 - s2a**2), -np.sqrt(1 - s2a**2), np.sqrt(1 - s2b**2), -np.sqrt(1 - s2b**2)]
    c2 = [0.0 if abs(c) < 1e-12 else c for c in c2]
    s2 = [s2a, s2a, s2b, s2b]
    q2 = np.array([np.arctan2(s, c) for s, c in zip(s2, c2, strict=True)])
    with np.errstate(invalid="ignore", divide="ignore"):
        q3 = (-x - L2 * np.sin(q2)) / np.cos(q2) - L3A
    q1 = np.zeros(4)
    for i in range(4):
        with np.errstate(invalid="ignore", divide="ignore"):
            if q2[i] == 0:
                c1 = (-y + np.sqrt(y**2 - ((z - 1) ** 2 + y**2) * (1 - (z - 1) ** 2))) / (
                    (z - 1) ** 2 + y**2
                )
                if abs(c1) > 1:
                    c1 = 0.0
                s1 = np.sqrt(1 - c1**2)
            else:
                c1 = (
                    L3A + q3[i] + x * np.cos(q2[i]) + ((y * np.sin(q2[i])) / (z - L0)) * (L3B + L1)
                ) / ((L0 - z) * np.sin(q2[i]) - (y**2 * np.sin(q2[i])) / (z - L0))
                if abs(c1) > 1:
                    c1 = 0.0
                s1 = (-L3B - L1 - y * c1) / (z - L0)
            q1[i] = np.arctan2(s1, c1)
    return np.vstack([q1, q2, q3])


def _matlab_expr_to_python(expr: str) -> str:
    expr = expr.replace("^", "**")
    expr = re.sub(r"\.\*\*", "**", expr)
    return expr


def _extract_matrix(source: str, name: str) -> list[list[str]]:
    m = re.search(rf"^\s*{name}\s*=\s*\[(.*?)\];", source, re.S | re.M)
    if m is None:
        raise ValueError(f"{name} not found in legacy dynamic model")
    body = m.group(1)
    rows = [r for r in re.split(r";", body) if r.strip()]
    out = []
    for row in rows:
        # split on commas at bracket depth 0
        depth, cur, cells = 0, "", []
        for ch in row:
            if ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
            if ch == "," and depth == 0:
                cells.append(cur)
                cur = ""
            else:
                cur += ch
        cells.append(cur)
        out.append([_matlab_expr_to_python(c.strip()) for c in cells])
    return out


def dynamic_model():
    """Evaluate ``Ma``, ``Va``, ``Ga`` from Entrega/B/ModeloDinamico_R3GDL.m."""
    path = LEGACY_DIR / "Entrega" / "B" / "ModeloDinamico_R3GDL.m"
    src = path.read_text(encoding="latin-1")
    Ma, Va, Ga = (_extract_matrix(src, n) for n in ("Ma", "Va", "Ga"))

    def evaluate(cells, q, qd):
        env = {
            "sin": np.sin,
            "cos": np.cos,
            "q1": q[0],
            "q2": q[1],
            "q3": q[2],
            "qd1": qd[0],
            "qd2": qd[1],
            "qd3": qd[2],
            "g": 9.81,
        }
        return np.array([[float(eval(c, {"__builtins__": {}}, env)) for c in row] for row in cells])

    return (
        lambda q: evaluate(Ma, q, np.zeros(3)),
        lambda q, qd: evaluate(Va, q, qd).ravel(),
        lambda q: evaluate(Ga, q, np.zeros(3)).ravel(),
    )
