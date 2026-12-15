"""/api/robot/*: same numbers as rmc.robot, structural errors explained, local-only."""

from __future__ import annotations

import json
import threading
import urllib.error
import urllib.request

import numpy as np
import pytest

from rmc import ArmDynamics, ArmKinematics
from rmc.robot import Chain, Robot
from rmcsim.server import create_server


@pytest.fixture(scope="module")
def base():
    server, _ = create_server("127.0.0.1", 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()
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
        with urllib.request.urlopen(req, timeout=30) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"{}")


def template(base, key):
    return call(base, "/api/robot/template", {"key": key})[1]["robot"]


def test_template_list_covers_the_required_typologies(base):
    _, tpl = call(base, "/api/robot/templates")
    keys = {t["key"] for t in tpl}
    assert {"rrp", "cartesian", "cylindrical", "spherical", "scara", "articulated"} <= keys


def test_rrp_analysis_equals_the_original_model(base):
    robot = template(base, "rrp")
    kin, dyn = ArmKinematics(), ArmDynamics()
    q = [0.3, -0.7, 0.25]
    _, a = call(base, "/api/robot/analyze", {"robot": robot, "q": q, "dynamics": True})
    assert a["valid"] and a["type"] == "RRP" and a["dof"] == 3
    assert np.allclose(a["tip"]["position"], kin.position(q), atol=1e-12)
    J = np.array(a["jacobian"]["data"]).reshape(6, 3)
    assert np.allclose(J[:3], kin.jacobian(q), atol=1e-12)
    assert np.allclose(a["dynamics"]["gravity_torque"], dyn.gravity_torque(q), atol=1e-8)
    assert a["status"]["dynamic"] == "calculado"
    # the HTTP frames are what the viewer draws: links are base + 3 + tool
    assert [lk["id"] for lk in a["links"]] == ["base", "link1", "link2", "link3", "tool"]


def test_rrp_provisional_limits_are_flagged_in_provenance(base):
    robot = template(base, "rrp")
    assert "PROVISIONAL" in robot["provenance"]["limits"]
    assert template(base, "scara")["joints"][0]["vmax"] is None  # nothing invented


def test_dynamics_not_available_for_templates_without_physical_data(base):
    robot = template(base, "scara")
    _, a = call(base, "/api/robot/analyze", {"robot": robot, "dynamics": True})
    assert a["status"]["dynamic"] == "no_disponible" and "dynamics" not in a
    _, d = call(base, "/api/robot/dynamics", {"robot": robot, "q": [0, 0, 0, 0]})
    assert d["available"] is False and d["missing"]


def test_invalid_structures_are_explained_and_not_analysed(base):
    robot = template(base, "planar2r")
    robot["links"].append({"id": "orphan"})
    _, a = call(base, "/api/robot/analyze", {"robot": robot})
    assert a["valid"] is False and "tip" not in a
    assert any("desconectados" in i["message"] for i in a["issues"])
    _, v = call(base, "/api/robot/validate", {"robot": {"schema": "nope"}})
    assert v["valid"] is False and v["issues"][0]["code"] == "malformed"


def test_edit_operations_keep_the_structure_valid(base):
    robot = template(base, "scara")
    _, r = call(
        base,
        "/api/robot/edit",
        {"robot": robot, "op": "add_joint", "args": {"type": "R", "after": "link_q2"}},
    )
    assert r["ok"] and not [i for i in r["issues"] if i["level"] == "error"]
    _, r2 = call(
        base,
        "/api/robot/edit",
        {"robot": r["robot"], "op": "move_joint", "args": {"id": "q1", "direction": 1}},
    )
    assert r2["ok"] and Robot.from_dict(r2["robot"]).is_valid()
    _, bad = call(
        base, "/api/robot/edit", {"robot": robot, "op": "remove_joint", "args": {"id": "ghost"}}
    )
    assert bad["ok"] is False and "ghost" in bad["message"]
    _, unk = call(base, "/api/robot/edit", {"robot": robot, "op": "explode"})
    assert unk["ok"] is False


def test_ik_workspace_and_compare(base):
    robot = template(base, "articulated")
    chain = Chain(Robot.from_dict(robot))
    p = chain.position([0.3, 0.5, -0.4])
    _, ik = call(base, "/api/robot/ik", {"robot": robot, "p": p.tolist(), "q_ref": [0, 0, 0]})
    assert ik["status"] == "reachable"
    _, ws = call(base, "/api/robot/workspace", {"robot": robot, "n": 300})
    assert ws["ok"] and ws["n"] == 300
    robot["joints"][0]["lower"] = None  # revolute unknown -> sampled over ±π and reported
    _, ws2 = call(base, "/api/robot/workspace", {"robot": robot, "n": 100})
    assert ws2["assumed_sampling"] == ["q1"]
    _, cmp_ = call(
        base, "/api/robot/compare", {"robots": [template(base, "rrp"), template(base, "scara")]}
    )
    assert (
        [r["dof"] for r in cmp_["rows"]] == [3, 4]
        and cmp_["rows"][0]["mass_total"] > 0
        and cmp_["rows"][1]["mass_total"] is None
    )


def test_estimate_import_export(base):
    robot = template(base, "planar2r")
    _, est = call(base, "/api/robot/estimate", {"robot": robot, "link": "link_q1", "density": 2700})
    assert est["inertial"]["source"] == "estimated" and est["inertial"]["assumptions"]
    robot["links"][0]["visual"] = None  # no explicit geometry -> nothing to estimate from
    _, bad = call(base, "/api/robot/estimate", {"robot": robot, "link": "base", "density": 2700})
    assert bad["ok"] is False
    for fmt in ("json", "urdf"):
        _, ex = call(base, "/api/robot/export", {"robot": robot, "format": fmt})
        _, im = call(base, "/api/robot/import", {"format": fmt, "text": ex["text"]})
        assert im["ok"] and Chain(Robot.from_dict(im["robot"])).n == 2
    _, hostile = call(
        base,
        "/api/robot/import",
        {"format": "urdf", "text": '<!DOCTYPE a [<!ENTITY x "y">]><robot/>'},
    )
    assert hostile["ok"] is False


def test_robot_endpoints_are_local_only(base):
    status, _ = call(base, "/api/robot/templates", headers={"Host": "evil.example"})
    assert status == 403
    status, _ = call(
        base, "/api/robot/analyze", {"robot": {}}, headers={"Origin": "http://evil.example"}
    )
    assert status == 403


def test_builder_page_is_served(base):
    req = urllib.request.urlopen(base + "/builder.html")
    assert b"Constructor de robots" in req.read()


def test_move_endpoint_plans_and_rejects(base):
    robot = template(base, "scara")
    ok = call(
        base,
        "/api/robot/move",
        {"robot": robot, "q0": [0, 0, 0, 0], "kind": "joint", "target": [0.3, 0.2, 0.0, 0.1]},
    )[1]
    assert ok["ok"] and len(ok["timeline"]["t"]) > 5
    assert len(ok["timeline"]["frames"][0]) % 16 == 0
    bad = call(
        base,
        "/api/robot/move",
        {"robot": robot, "q0": [0, 0, 0, 0], "kind": "joint", "target": [99, 0, 0, 0]},
    )[1]
    assert bad["ok"] is False and bad["category"] == "limits"
    unknown = call(base, "/api/robot/move", {"robot": robot, "q0": [0] * 4, "kind": "x"})[1]
    assert unknown["ok"] is False and unknown["category"] == "request"


def test_program_endpoint_and_examples(base):
    ex = call(base, "/api/robot/examples")[1]
    assert len(ex) >= 4
    robot = template(base, "articulated6")
    res = call(base, "/api/robot/program", {"robot": robot, "code": ex[0]["code"]})[1]
    assert res["events"][-1]["type"] == "end"


def test_program_endpoint_is_local_only(base):
    robot = template(base, "scara")
    code, _ = call(
        base,
        "/api/robot/program",
        {"robot": robot, "code": "pass"},
        headers={"Host": "evil.example"},
    )
    assert code in (400, 403)
