"""Local HTTP server: JSON API over :mod:`rmc` + the static 3D front end.

Standard library only (no web framework). Binds to ``127.0.0.1`` by default
and rejects requests whose ``Host``/``Origin`` are not local, because the
program endpoint executes student code (see :mod:`rmcsim.program`).
"""

from __future__ import annotations

import argparse
import json
import mimetypes
import threading
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

import numpy as np

from rmc.dynamics import ArmDynamics
from rmc.kinematics import ArmKinematics
from rmc.parameters import RobotParameters, default_parameters

from . import challenges, scene, targets
from .config import SimConfig, load_config
from .motion import MotionPlanner
from .program import run_program
from .robotapi import RobotService
from .targets import TargetError

WEB_DIR = Path(__file__).parent / "web"
EXAMPLES_DIR = Path(__file__).parent / "examples"
MAX_BODY = 1_000_000


class Simulator:
    """State shared by all requests: parameters, kinematics, dynamics, config."""

    def __init__(self, cfg: SimConfig | None = None, params: RobotParameters | None = None) -> None:
        self.params = params or default_parameters()
        self.kin = ArmKinematics(self.params.dimensions)
        self.dyn = ArmDynamics(self.params)
        self.cfg = cfg or SimConfig()
        self.lock = threading.Lock()
        self.robots = RobotService(self.cfg)

    # -- API methods (pure functions of the request body) ----------------------
    def model(self) -> dict[str, Any]:
        return scene.model_description(self.params, self.kin, self.cfg)

    def fk(self, body: dict) -> dict:
        return scene.fk_report(self.kin, self.dyn, self.cfg, body["q"], bool(body.get("dynamics")))

    def ik(self, body: dict) -> dict:
        return targets.classify_target(self.kin, self.cfg, body["p"], body.get("q_ref"))

    def ik_iterative(self, body: dict) -> dict:
        return targets.iterative_ik(
            self.kin,
            self.cfg,
            body["p"],
            body["q0"],
            body.get("method", "dls"),
            float(body.get("damping", 0.05)),
            int(body.get("max_iter", 100)),
        )

    def move(self, body: dict) -> dict:
        planner = MotionPlanner(self.kin, self.dyn, self.cfg)
        q0 = np.asarray(body["q0"], dtype=float)
        speed = float(body.get("speed", 1.0))
        mode = body.get("mode", "kinematic")
        kind = body["kind"]
        try:
            if kind == "joint":
                tl = planner.joint_move(q0, body["target"], speed, mode)
            elif kind == "linear":
                tl = planner.linear_move(q0, body["target"], speed, mode)
            elif kind == "to":  # Cartesian target, joint interpolation
                q1, _ = targets.best_joint_solution(self.kin, self.cfg, body["target"], q0)
                tl = planner.joint_move(q0, q1, speed, mode)
            else:
                return {
                    "ok": False,
                    "category": "request",
                    "message": f"unknown move kind {kind!r}",
                }
        except TargetError as exc:
            return {
                "ok": False,
                "category": exc.category,
                "message": str(exc),
                "violations": exc.info.get("violations", []) if isinstance(exc.info, dict) else [],
            }
        return {"ok": True, "timeline": tl.to_json(5)}

    def workspace(self, body: dict) -> dict:
        n = min(int(body.get("n", 12000)), 60000)
        return targets.sample_workspace(self.kin, self.cfg, n, int(body.get("seed", 0)))

    def slice(self, body: dict) -> dict:
        return targets.workspace_slice(
            self.kin,
            self.cfg,
            body.get("axis", "z"),
            float(body.get("value", 2.0)),
            float(body.get("half", 3.0)),
            min(int(body.get("n", 41)), 81),
        )

    def program(self, body: dict) -> dict:
        with self.lock:
            return run_program(str(body["code"]), self.kin, self.dyn, self.cfg, body.get("q0"))

    def get_config(self) -> dict:
        return self.cfg.to_dict()

    def set_config(self, body: dict) -> dict:
        self.cfg = self.cfg.updated(body)
        return self.cfg.to_dict()

    def challenge_catalog(self) -> list:
        return challenges.public_catalog(self.kin)

    def challenge_check(self, body: dict) -> dict:
        return challenges.check_challenge(
            int(body["id"]), body.get("state", {}), self.kin, self.cfg
        )

    def examples(self) -> list[dict[str, str]]:
        out = []
        for path in sorted(EXAMPLES_DIR.glob("*.py")):
            text = path.read_text(encoding="utf-8")
            title = text.splitlines()[0].lstrip("# ").strip() if text else path.stem
            out.append({"id": path.stem, "title": title, "code": text})
        return out


class _Json(json.JSONEncoder):
    def default(self, o):  # numpy scalars / arrays
        if isinstance(o, np.integer):
            return int(o)
        if isinstance(o, np.floating):
            return float(o)
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, np.bool_):
            return bool(o)
        return super().default(o)


def _clean(obj: Any) -> Any:
    """Replace non-finite floats by ``None`` so the output is valid JSON."""
    if isinstance(obj, float):
        return obj if np.isfinite(obj) else None
    if isinstance(obj, dict):
        return {k: _clean(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_clean(v) for v in obj]
    return obj


def build_routes(sim: Simulator) -> tuple[dict[str, Any], dict[str, Any]]:
    gets = {
        "/api/model": lambda: sim.model(),
        "/api/config": lambda: sim.get_config(),
        "/api/challenges": lambda: sim.challenge_catalog(),
        "/api/examples": lambda: sim.examples(),
        "/api/robot/templates": lambda: sim.robots.templates(),
        "/api/robot/examples": lambda: sim.robots.examples(),
    }
    posts = {
        "/api/fk": sim.fk,
        "/api/ik": sim.ik,
        "/api/ik_iterative": sim.ik_iterative,
        "/api/move": sim.move,
        "/api/workspace": sim.workspace,
        "/api/slice": sim.slice,
        "/api/program": sim.program,
        "/api/config": sim.set_config,
        "/api/challenge/check": sim.challenge_check,
        "/api/robot/template": lambda b: sim.robots.template(b),
        "/api/robot/validate": lambda b: sim.robots.validate(b),
        "/api/robot/analyze": lambda b: sim.robots.analyze(b),
        "/api/robot/edit": lambda b: sim.robots.edit(b),
        "/api/robot/estimate": lambda b: sim.robots.estimate(b),
        "/api/robot/ik": lambda b: sim.robots.ik(b),
        "/api/robot/workspace": lambda b: sim.robots.workspace(b),
        "/api/robot/dynamics": lambda b: sim.robots.dynamics(b),
        "/api/robot/compare": lambda b: sim.robots.compare(b),
        "/api/robot/move": lambda b: sim.robots.move(b),
        "/api/robot/program": lambda b: sim.robots.program(b),
        "/api/robot/import": lambda b: sim.robots.import_(b),
        "/api/robot/export": lambda b: sim.robots.export(b),
    }
    return gets, posts


def handle_api(
    routes: tuple[dict[str, Any], dict[str, Any]], method: str, path: str, raw_body: bytes | str
) -> tuple[int, str]:
    """Transport-independent request handling: ``(status, json_text)``.

    Used by the HTTP handler below and, unchanged, by the in-browser (Pyodide) build.
    """
    gets, posts = routes
    try:
        if method == "GET":
            fn = gets.get(path)
            if fn is None:
                return 404, json.dumps({"error": "not found"})
            return 200, json.dumps(_clean(fn()), cls=_Json, allow_nan=False)
        fn = posts.get(path)
        if fn is None:
            return 404, json.dumps({"error": "not found"})
        if len(raw_body) > MAX_BODY:
            return 413, json.dumps({"error": "body too large"})
        body = json.loads(raw_body or b"{}")
        return 200, json.dumps(_clean(fn(body)), cls=_Json, allow_nan=False)
    except (KeyError, ValueError, TypeError) as exc:
        if method == "GET":
            return 500, json.dumps({"error": f"{type(exc).__name__}: {exc}"})
        return 400, json.dumps({"error": f"{type(exc).__name__}: {exc}"})
    except Exception as exc:  # noqa: BLE001
        return 500, json.dumps({"error": f"{type(exc).__name__}: {exc}"})


def make_handler(sim: Simulator, allowed_hosts: set[str]):
    routes = build_routes(sim)
    gets, _posts = routes

    class Handler(BaseHTTPRequestHandler):
        server_version = "rmcsim"

        def log_message(self, fmt, *args):  # quiet
            pass

        def _local_only(self) -> bool:
            host = (self.headers.get("Host") or "").lower()
            if host not in allowed_hosts:
                return False
            origin = self.headers.get("Origin")
            return origin is None or urlparse(origin).netloc.lower() in allowed_hosts

        def _send(self, status: int, payload: bytes, ctype: str) -> None:
            self.send_response(status)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(payload)

        def _json(self, status: int, obj: Any) -> None:
            body = json.dumps(_clean(obj), cls=_Json, allow_nan=False).encode()
            self._send(status, body, "application/json; charset=utf-8")

        def do_GET(self):  # noqa: N802
            if not self._local_only():
                return self._json(HTTPStatus.FORBIDDEN, {"error": "forbidden host"})
            path = urlparse(self.path).path
            if path in gets:
                try:
                    return self._json(200, gets[path]())
                except Exception as exc:  # noqa: BLE001
                    return self._json(500, {"error": f"{type(exc).__name__}: {exc}"})
            rel = "index.html" if path in ("", "/") else path.lstrip("/")
            target = (WEB_DIR / rel).resolve()
            if WEB_DIR.resolve() not in target.parents or not target.is_file():
                return self._json(404, {"error": "not found"})
            ctype = mimetypes.guess_type(target.name)[0] or "application/octet-stream"
            if target.suffix == ".js":
                ctype = "text/javascript"
            self._send(
                200,
                target.read_bytes(),
                ctype + ("; charset=utf-8" if ctype.startswith("text") else ""),
            )

        def do_POST(self):  # noqa: N802
            if not self._local_only():
                return self._json(HTTPStatus.FORBIDDEN, {"error": "forbidden host"})
            path = urlparse(self.path).path
            length = int(self.headers.get("Content-Length") or 0)
            if length > MAX_BODY:
                return self._json(413, {"error": "body too large"})
            status, text = handle_api(routes, "POST", path, self.rfile.read(length))
            self._send(status, text.encode(), "application/json; charset=utf-8")

    return Handler


def create_server(host: str = "127.0.0.1", port: int = 8765, cfg: SimConfig | None = None):
    """Create (but do not start) the server; ``port=0`` picks a free port."""
    sim = Simulator(cfg)
    allowed: set[str] = set()
    server = ThreadingHTTPServer((host, port), make_handler(sim, allowed))
    bound = server.server_address[1]
    names = (
        {"localhost", "127.0.0.1", "[::1]"} if host in ("127.0.0.1", "localhost", "::1") else {host}
    )
    allowed.update(f"{n}:{bound}" for n in names)
    return server, sim


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="rmc-sim", description="Simulador 3D didáctico del brazo RRP")
    ap.add_argument(
        "--host", default="127.0.0.1", help="solo 127.0.0.1 es seguro (ejecuta código de alumnos)"
    )
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--config", help="JSON con límites articulares (ver rmcsim.config)")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args(argv)
    if args.host not in ("127.0.0.1", "localhost", "::1"):
        print(
            "AVISO: el servidor ejecuta código Python de los alumnos; "
            "no lo expongas en una red no confiable."
        )
    server, _ = create_server(args.host, args.port, load_config(args.config))
    port = server.server_address[1]
    url = f"http://127.0.0.1:{port}/"
    print(f"Simulador RRP en {url}  (Ctrl+C para salir)")
    if not args.no_browser:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0
