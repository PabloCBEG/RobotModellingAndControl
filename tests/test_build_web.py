"""Static (Pyodide) build: contains the backend sources, the shim, and no server-only files."""

from __future__ import annotations

import importlib.util
import json
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _load():
    spec = importlib.util.spec_from_file_location("build_web", ROOT / "scripts" / "build_web.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_static_build_layout(tmp_path):
    out = tmp_path / "dist"
    _load().build(out)
    for html in ("index.html", "builder.html"):
        text = (out / html).read_text(encoding="utf-8")
        assert text.index("static-shim.js") < text.index('type="module"')
    names = set(zipfile.ZipFile(out / "py" / "rmc_src.zip").namelist())
    assert {
        "rmc/robot/motion.py",
        "rmcsim/server.py",
        "rmcsim/examples_generic/01_mover_articulaciones.py",
    } <= names
    assert not any(n.startswith("rmcsim/web/") for n in names)
    assert (out / "js" / "pyworker.js").is_file()


def test_vercel_config_points_to_the_build():
    cfg = json.loads((ROOT / "vercel.json").read_text())
    assert cfg["outputDirectory"] == "dist" and "build_web.py" in cfg["buildCommand"]


def test_handle_api_is_transport_independent():
    from rmcsim.server import Simulator, build_routes, handle_api

    routes = build_routes(Simulator())
    status, text = handle_api(routes, "GET", "/api/robot/templates", "")
    assert status == 200 and len(json.loads(text)) >= 8
    status, _ = handle_api(routes, "POST", "/api/nope", "{}")
    assert status == 404
    status, _ = handle_api(routes, "POST", "/api/fk", "{}")
    assert status == 400
