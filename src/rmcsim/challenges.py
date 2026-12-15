"""Educational challenges with automatic checking.

Each challenge has an objective, instructions, success conditions and three
progressive hints. **Solutions are never returned**: ``check`` only reports
whether the conditions hold and how far the student is (an error magnitude),
never the answer. Hidden targets are generated from the repository's own
``ArmKinematics`` so they are always reachable by construction.

State sent by the client for checking::

    {"q": [...], "q_min": [...], "q_max": [...],      # extremes visited this session
     "trace": [[x, y, z], ...],                       # end-point positions visited
     "marks": [{"label": "A", "p": [x, y, z]}],       # arm.mark(...) calls
     "answers": {...}}                                # free answers (quizzes)
"""

from __future__ import annotations

import itertools
import math
from typing import Any

import numpy as np

from rmc.kinematics import ArmKinematics

from . import targets
from .config import SimConfig

Q_HIDDEN_PLACE = (0.45, -0.35, 0.25)
Q_HIDDEN_FKIK = (0.5, 0.3, 0.2)
WAYPOINTS_SEQ = {  # reach in order (challenge 7)
    "P1": (0.30, 0.20, 0.10),
    "P2": (-0.30, 0.25, 0.30),
    "P3": (-0.40, -0.30, 0.00),
    "P4": (0.20, -0.40, -0.20),
}
CIRCLE_CENTER = (-1.3, -1.3, 2.0)  # plane z = const
CIRCLE_RADIUS = 0.3
CIRCLE = {"center": CIRCLE_CENTER, "radius": CIRCLE_RADIUS}
HOME_TOL = 0.02


def _pt(kin: ArmKinematics, q) -> list[float]:
    return kin.position(np.asarray(q, float)).round(4).tolist()


def public_catalog(kin: ArmKinematics) -> list[dict[str, Any]]:
    """The challenge list as shown to students (no solutions)."""
    pl = _pt(kin, Q_HIDDEN_PLACE)
    seq = {k: _pt(kin, q) for k, q in WAYPOINTS_SEQ.items()}
    return [
        {
            "id": 1,
            "level": "basic",
            "title": "Identificar las articulaciones",
            "goal": "Averiguar de qué tipo es cada articulación y qué eje usa.",
            "instructions": [
                "Mueve q1, q2 y q3 con los deslizadores, una por una.",
                "Observa si la articulación gira o desliza.",
                "Responde en el cuadro: R (revoluta) o P (prismática) para cada una.",
            ],
            "success": "Has movido cada articulación y has clasificado las tres correctamente.",
            "hints": [
                "Fíjate en las unidades de cada deslizador: rad o m.",
                "Activa los ejes de referencia: una articulación prismática desplaza el sistema siguiente sin girarlo.",
                "Compara cómo cambia la orientación del efector al mover cada articulación.",
            ],
            "answer": {"type": "joint_types"},
        },
        {
            "id": 2,
            "level": "basic",
            "title": "Mover cada articulación por separado",
            "goal": "Comprobar el efecto aislado de cada articulación.",
            "instructions": [
                "Desde HOME, mueve cada articulación dejando las demás quietas.",
                "Recorre al menos 0,5 rad en q1 y q2 y 0,3 m en q3.",
            ],
            "success": "Cada articulación ha recorrido el rango mínimo exigido.",
            "hints": [
                "Usa los botones de incremento para moverte paso a paso.",
                "Los límites se muestran junto a cada deslizador.",
                "Pulsa «Traza» para ver el camino del efector.",
            ],
        },
        {
            "id": 3,
            "level": "basic",
            "title": "Colocar el efector en un punto",
            "goal": f"Llevar el efector al punto objetivo {pl} m usando solo las articulaciones.",
            "instructions": [
                "Activa el objetivo en el panel cartesiano.",
                "Ajusta q1, q2, q3 hasta que el error sea menor que 2 cm.",
            ],
            "success": "Error de posición < 2 cm.",
            "hints": [
                "Mueve primero q3 y q2 para acertar x; q1 reparte y y z.",
                "El error cartesiano se muestra en tiempo real.",
                "Prueba el modo cartesiano (cinemática inversa) y compara con tu solución manual.",
            ],
            "target": pl,
        },
        {
            "id": 4,
            "level": "engineering",
            "title": "Comparar cinemática directa e inversa",
            "goal": "Para q = (0,5; 0,3; 0,2) calcula la posición con la cinemática directa y cuenta cuántas soluciones tiene la inversa para ese punto.",
            "instructions": [
                "Introduce q en la cinemática directa y anota x, y, z.",
                "Pide la cinemática inversa para ese punto.",
                "Responde con la posición (±1 mm) y el número de soluciones.",
            ],
            "success": "Posición y número de soluciones correctos.",
            "hints": [
                "La posición sale del panel técnico, vector p.",
                "Algunas soluciones pueden violar los límites: cuenta las matemáticas, no solo las admisibles.",
                "En general hay hasta 4 ramas (signo de w y de d).",
            ],
            "answer": {"type": "fk_ik"},
        },
        {
            "id": 5,
            "level": "programming",
            "title": "Programar una secuencia de movimientos",
            "goal": "Escribir un programa que vaya de HOME a A y a B y vuelva a HOME.",
            "instructions": [
                "A = HOME + (0,2; 0; -0,1) m y B = HOME + (0; 0,2; 0) m.",
                "Usa arm.move_l o arm.move_to y arm.mark('A'), arm.mark('B').",
                "Termina con arm.home().",
            ],
            "success": "El efector pasa por A y B (±2 cm), marcadas, y el programa termina en HOME.",
            "hints": [
                "p = arm.position() te da el punto de partida.",
                "Suma vectores con np.array([dx, dy, dz]).",
                "Llama a arm.mark('A') justo después de llegar a A.",
            ],
        },
        {
            "id": 6,
            "level": "programming",
            "title": "Dibujar una trayectoria en el espacio",
            "goal": f"Dibujar una circunferencia de radio {CIRCLE_RADIUS} m centrada en {list(CIRCLE_CENTER)} en el plano z = {CIRCLE_CENTER[2]} m.",
            "instructions": [
                "Genera puntos con math.cos y math.sin.",
                "Recórrelos con arm.move_path(..., linear=True).",
                "Activa la traza para ver el dibujo.",
            ],
            "success": "≥ 90 % de la traza a < 2 cm de la circunferencia y cubre ≥ 90 % de los ángulos.",
            "hints": [
                "Empieza con arm.move_to(punto_inicial) para llegar al borde del círculo.",
                "36 puntos suelen bastar con interpolación lineal entre ellos.",
                "Si el programa falla, el mensaje indica qué punto es inalcanzable.",
            ],
        },
        {
            "id": 7,
            "level": "programming",
            "title": "Alcanzar una serie de puntos consecutivos",
            "goal": "Visitar P1, P2, P3 y P4 en este orden (±3 cm).",
            "instructions": [f"{k} = {v} m" for k, v in seq.items()]
            + ["Marca cada punto con arm.mark('P1'), ..."],
            "success": "Los cuatro puntos se visitan en orden.",
            "hints": [
                "Guarda los puntos en una lista y recórrela con un bucle for.",
                "arm.check(p) te dice si un punto es alcanzable antes de moverte.",
                "Si un movimiento lineal falla, prueba arm.move_to (interpolación articular).",
            ],
            "points": seq,
        },
        {
            "id": 8,
            "level": "engineering",
            "title": "Investigar posiciones inaccesibles",
            "goal": "Encontrar tres puntos que el brazo no puede alcanzar.",
            "instructions": [
                "Usa el espacio de trabajo y las rebanadas por planos.",
                "Introduce tres puntos (separados ≥ 0,5 m) en el cuadro de respuestas.",
            ],
            "success": "Los tres puntos son inalcanzables (sin solución, fuera de límites o singulares).",
            "hints": [
                "Hay un cilindro alrededor del eje de q1 donde no se puede llegar.",
                "El alcance máximo está limitado por la carrera de q3.",
                "Los puntos justo en el borde de una región pueden ser singulares.",
            ],
            "answer": {"type": "points", "count": 3},
        },
        {
            "id": 9,
            "level": "engineering",
            "title": "Identificar configuraciones singulares",
            "goal": "Encontrar dos configuraciones singulares de distinto tipo.",
            "instructions": [
                "Observa det J en el panel técnico.",
                "Introduce dos configuraciones q cuyo |det J| sea ≈ 0 de tipos distintos.",
            ],
            "success": "Dos configuraciones con |det J| < 1e-3 y tipos de singularidad distintos.",
            "hints": [
                "det J = −d·w: el producto de dos factores.",
                "d depende solo de q3; w depende de q2 y q3.",
                "Un factor se anula cuando q3 retrae por completo el eslabón; el otro, en el borde interior.",
            ],
            "answer": {"type": "configs", "count": 2},
        },
        {
            "id": 10,
            "level": "programming",
            "title": "Optimizar una trayectoria",
            "goal": "Visitar P1..P4 (±3 cm) en cualquier orden con el recorrido del efector lo más corto posible.",
            "instructions": [
                "Los mismos puntos del reto 7.",
                "Reordénalos para acortar el camino y usa movimientos lineales.",
            ],
            "success": "Recorrido ≤ 1,15 × el mínimo posible visitando todos los puntos con rectas.",
            "hints": [
                "La longitud se mide en la traza del efector.",
                "Con 4 puntos solo hay 24 órdenes: puedes calcularlos todos en el programa.",
                "Empieza desde HOME: cuenta el tramo inicial.",
            ],
            "points": seq,
        },
    ]


def _min_dist_to_trace(trace: np.ndarray, p) -> float:
    return float(np.min(np.linalg.norm(trace - np.asarray(p), axis=1))) if len(trace) else math.inf


def _visit_order(trace: np.ndarray, pts: list[np.ndarray], tol: float) -> list[int] | None:
    """Indices of ``pts`` in the order first reached along the trace (None if some is missed)."""
    order = []
    for idx, p in enumerate(pts):
        hit = np.nonzero(np.linalg.norm(trace - p, axis=1) <= tol)[0]
        if hit.size == 0:
            return None
        order.append((int(hit[0]), idx))
    return [i for _, i in sorted(order)]


def check_challenge(
    cid: int, state: dict[str, Any], kin: ArmKinematics, cfg: SimConfig
) -> dict[str, Any]:
    q = np.asarray(state.get("q", cfg.home), dtype=float)
    trace = np.asarray(state.get("trace") or [kin.position(q).tolist()], dtype=float).reshape(-1, 3)
    ans = state.get("answers") or {}
    fail = lambda msg, **d: {"passed": False, "message": msg, "details": d}  # noqa: E731
    ok = lambda msg, **d: {"passed": True, "message": msg, "details": d}  # noqa: E731

    if cid == 1:
        qmin, qmax = np.asarray(state.get("q_min", q)), np.asarray(state.get("q_max", q))
        moved = (qmax - qmin) > np.array([0.05, 0.05, 0.02])
        if not moved.all():
            return fail("Todavía no has movido todas las articulaciones.", moved=moved.tolist())
        truth = ["R" if j.kind == "R" else "P" for j in cfg.joints]
        given = [str(x).upper() for x in ans.get("types", [])]
        if given != truth:
            n = sum(a == b for a, b in zip(given, truth, strict=True)) if len(given) == 3 else 0
            return fail(f"{n} de 3 clasificaciones correctas. Observa mejor cada movimiento.")
        return ok("¡Correcto! Dos articulaciones de rotación y una prismática.")
    if cid == 2:
        span = np.asarray(state.get("q_max", q)) - np.asarray(state.get("q_min", q))
        need = np.array([0.5, 0.5, 0.3])
        if (span >= need).all():
            return ok("Cada articulación ha recorrido el rango pedido.")
        return fail(
            "Aún falta recorrido en alguna articulación.",
            progress=np.minimum(span / need, 1).round(2).tolist(),
        )
    if cid == 3:
        target = kin.position(Q_HIDDEN_PLACE)
        err = float(np.linalg.norm(kin.position(q) - target))
        return (
            ok(f"Error {err * 100:.2f} cm.", error=err)
            if err < 0.02
            else fail(f"Error actual {err * 100:.1f} cm (se pide < 2 cm).", error=err)
        )
    if cid == 4:
        p_true = kin.position(Q_HIDDEN_FKIK)
        n_true = int(kin.inverse(p_true).shape[0])
        p = np.asarray(ans.get("position", [math.nan] * 3), dtype=float)
        if p.shape != (3,) or not np.all(np.isfinite(p)) or np.linalg.norm(p - p_true) > 1e-3:
            return fail("La posición no coincide (tolerancia 1 mm). Revisa la cinemática directa.")
        if int(ans.get("n_solutions", -1)) != n_true:
            return fail("La posición es correcta, pero el número de soluciones de la inversa no.")
        return ok("Correcto: la cinemática directa y la inversa son coherentes.")
    if cid == 5:
        home = np.asarray(cfg.home)
        a = kin.position(home) + [0.2, 0.0, -0.1]
        b = kin.position(home) + [0.0, 0.2, 0.0]
        marks = {m["label"]: np.asarray(m["p"]) for m in state.get("marks", [])}
        missing = [
            n
            for n, p in (("A", a), ("B", b))
            if n not in marks or np.linalg.norm(marks[n] - p) > 0.02
        ]
        if missing:
            return fail(f"Faltan o no coinciden las marcas: {', '.join(missing)}.")
        if np.linalg.norm(kin.position(q) - kin.position(home)) > HOME_TOL:
            return fail("El programa debe terminar en HOME.")
        return ok("Secuencia correcta.")
    if cid == 6:
        c, r = np.asarray(CIRCLE["center"]), CIRCLE["radius"]
        if len(trace) < 10:
            return fail("Todavía no hay traza suficiente.")
        rel = trace - c
        radial = np.hypot(rel[:, 0], rel[:, 1])
        dist = np.sqrt((radial - r) ** 2 + rel[:, 2] ** 2)
        near = dist < 0.02
        ang = np.arctan2(rel[near, 1], rel[near, 0]) if near.any() else np.array([])
        bins = np.zeros(36, dtype=bool)
        if ang.size:
            bins[((ang + np.pi) / (2 * np.pi) * 36).astype(int) % 36] = True
        cover = bins.mean()
        n_near = int(near.sum())
        # the traza includes the approach to the circle: judge the part that is on it
        if cover >= 0.9 and n_near >= 36:
            return ok(f"Circunferencia dibujada (cobertura {cover * 100:.0f} %).", coverage=cover)
        return fail(
            f"Cobertura angular {cover * 100:.0f} % (se pide ≥ 90 %).",
            coverage=cover,
            on_circle=n_near,
        )
    if cid in (7, 10):
        pts = [kin.position(qq) for qq in WAYPOINTS_SEQ.values()]
        order = _visit_order(trace, pts, 0.03)
        if order is None:
            return fail("Algún punto no ha sido visitado (±3 cm).")
        if cid == 7:
            return (
                ok("Puntos visitados en orden.")
                if order == [0, 1, 2, 3]
                else fail(
                    "Se visitan todos, pero no en el orden P1→P4.", order=[i + 1 for i in order]
                )
            )
        start = kin.position(np.asarray(cfg.home))
        best = min(
            sum(np.linalg.norm(b - a) for a, b in zip([start, *perm], perm, strict=False))
            for perm in itertools.permutations(pts)
        )
        length = float(np.sum(np.linalg.norm(np.diff(trace, axis=0), axis=1)))
        if length <= 1.15 * best:
            return ok(f"Recorrido {length:.2f} m (mínimo ≈ {best:.2f} m).", length=length)
        return fail(f"Recorrido {length:.2f} m: todavía se puede acortar.", length=length)
    if cid == 8:
        pts = [np.asarray(p, dtype=float) for p in ans.get("points", [])]
        if len(pts) < 3:
            return fail("Introduce tres puntos.")
        for i, j in itertools.combinations(range(len(pts)), 2):
            if np.linalg.norm(pts[i] - pts[j]) < 0.5:
                return fail("Los puntos deben estar separados al menos 0,5 m.")
        status = [targets.classify_target(kin, cfg, p)["status"] for p in pts]
        bad = [i + 1 for i, s in enumerate(status) if s == targets.REACHABLE]
        if bad:
            return fail(f"El brazo sí puede alcanzar el punto {', '.join(map(str, bad))}.")
        return ok("Los tres puntos son inaccesibles.", status=status)
    if cid == 9:
        cfgs = [np.asarray(c, dtype=float) for c in ans.get("configs", [])]
        if len(cfgs) < 2:
            return fail("Introduce dos configuraciones.")
        kinds = []
        for c in cfgs[:2]:
            if np.abs(kin.jacobian_determinant(c)) >= 1e-3:
                return fail(f"|det J| = {abs(kin.jacobian_determinant(c)):.3g}: no es singular.")
            kinds.append(tuple(kin.singularity(c, tol=1e-3)))
        if not kinds[0] or not kinds[1] or set(kinds[0]) == set(kinds[1]):
            return fail("Las dos configuraciones deben ser singulares de tipo distinto.")
        return ok(
            "Dos tipos distintos de singularidad encontrados.", kinds=[list(k) for k in kinds]
        )
    return fail("Reto desconocido.")
