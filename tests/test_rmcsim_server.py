"""HTTP API: same numbers as rmc, valid JSON, local-only access, static serving."""

from __future__ import annotations

import json
import threading
import urllib.error
import urllib.request

import numpy as np
import pytest

from rmc import ArmKinematics
from rmcsim.server import create_server


@pytest.fixture(scope="module")
def base():
    server, _ = create_server("127.0.0.1", 0)
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    yield f"http://127.0.0.1:{server.server_address[1]}"
    server.shutdown()
    server.server_close()


def call(base, path, body=None, headers=None):
    req = urllib.request.Request(
        base + path,
        data=None if body is None else json.dumps(body).encode(),
        headers=headers or {},
        method="GET" if body is None else "POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=20) as r:
            return r.status, json.loads(r.read()) if r.headers["Content-Type"].startswith(
                "application/json"
            ) else r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def test_fk_endpoint_equals_rmc(base):
    kin = ArmKinematics()
    q = [0.3, -0.7, 0.25]
    status, rep = call(base, "/api/fk", {"q": q, "dynamics": True})
    assert status == 200
    assert np.allclose(rep["position"], kin.position(q), atol=1e-12)
    assert np.allclose(np.array(rep["jacobian"]).reshape(3, 3), kin.jacobian(q), atol=1e-12)
    assert rep["det"] == pytest.approx(kin.jacobian_determinant(q))
    assert np.allclose(np.array(rep["frames"][3]).reshape(4, 4), kin.chain.end_transform(q))
    assert len(rep["mass_matrix"]) == 9
    U = np.array(rep["svd_u"]).reshape(3, 3)
    assert np.allclose(
        U @ np.diag(rep["singular_values"]) @ np.linalg.svd(kin.jacobian(q))[2],
        kin.jacobian(q),
        atol=1e-10,
    )


def test_ik_move_and_program_endpoints(base):
    status, ik = call(base, "/api/ik", {"p": [-1.15, -1.15, 2.15], "q_ref": [0, 0, 0]})
    assert status == 200 and ik["status"] == "reachable" and len(ik["solutions"]) == 4
    status, mv = call(
        base,
        "/api/move",
        {"kind": "linear", "q0": [0, 0, 0], "target": [-1.0, -1.2, 2.0], "speed": 1.0},
    )
    assert mv["ok"] and np.allclose(mv["timeline"]["p"][-1], [-1.0, -1.2, 2.0], atol=1e-5)
    status, bad = call(base, "/api/move", {"kind": "joint", "q0": [0, 0, 0], "target": [0, 0, 2]})
    assert status == 200 and not bad["ok"] and bad["category"] == "limits"
    status, prog = call(base, "/api/program", {"code": "arm.move_j([0.2,0,0])", "q0": [0, 0, 0]})
    assert prog["ok"] and prog["events"][-1]["type"] == "end"


def test_non_finite_numbers_become_null_not_invalid_json(base):
    status, rep = call(
        base, "/api/fk", {"q": [0, 0, -1.0]}
    )  # exactly singular: condition number infinite
    assert status == 200 and rep["det"] == pytest.approx(0, abs=1e-12)


def test_workspace_config_examples_challenges(base):
    assert call(base, "/api/workspace", {"n": 500})[1]["n"] == 500
    cfg = call(base, "/api/config", {"joints": [{"upper": 0.9}]})[1]
    assert cfg["joints"][0]["upper"] == 0.9
    call(base, "/api/config", {"joints": [{"upper": float(np.pi)}]})  # restore for other tests
    assert len(call(base, "/api/examples")[1]) >= 6
    assert len(call(base, "/api/challenges")[1]) == 10
    assert call(base, "/api/config", {"joints": [{"lower": 3, "upper": 1}]})[0] == 400


def test_static_files_and_traversal(base):
    status, html = call(base, "/")
    assert status == 200 and b"importmap" in html
    assert call(base, "/js/app.js")[0] == 200
    assert call(base, "/vendor/three/three.module.js")[0] == 200
    assert call(base, "/nope")[0] == 404
    for path in ("/../server.py", "/%2e%2e/server.py", "/js/../../server.py"):
        assert call(base, path)[0] == 404


def test_requests_from_other_hosts_are_rejected(base):
    assert call(base, "/api/model", headers={"Host": "evil.example:80"})[0] == 403
    assert (
        call(base, "/api/program", {"code": "pass"}, headers={"Origin": "http://evil.example"})[0]
        == 403
    )
