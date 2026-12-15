"""Persistence and exchange formats."""

from __future__ import annotations

import json

import numpy as np
import pytest

from rmc.robot import Chain, Dynamics, Robot, RobotModelError, make_template, rrp_reference
from rmc.robot import io as rio
from rmc.robot.templates import TEMPLATES


@pytest.mark.parametrize("key", sorted(TEMPLATES))
def test_json_roundtrip_preserves_kinematics(key):
    r = make_template(key)
    back = rio.from_json(rio.to_json(r))
    assert back.to_dict() == r.to_dict()
    if r.moving_joints():
        q = np.linspace(0.1, 0.4, Chain(r).n)
        assert np.allclose(Chain(back).forward(q), Chain(r).forward(q), atol=0)


def test_json_roundtrip_preserves_dynamics_and_unknowns():
    r = rrp_reference()
    back = rio.from_json(rio.to_json(r))
    q = np.array([0.2, 0.3, 0.1])
    assert np.allclose(Dynamics(back).gravity_torque(q), Dynamics(r).gravity_torque(q), atol=0)
    s = make_template("scara")
    assert rio.from_json(rio.to_json(s)).links[1].inertial.mass is None  # unknown stays unknown


def test_schema_is_versioned_and_documented_in_the_file():
    d = json.loads(rio.to_json(make_template("scara")))
    assert (
        d["schema"] == "rmc.robot"
        and d["version"] == 1
        and "conventions" in d
        and d["units"]["length"] == "m"
    )


def test_bad_json_is_rejected_with_a_message():
    with pytest.raises(RobotModelError, match="JSON"):
        rio.from_json("{nope")
    with pytest.raises(RobotModelError):
        rio.from_json("[]")
    with pytest.raises(RobotModelError, match="grande"):
        rio.from_json(" " * 2_000_000)


@pytest.mark.parametrize(
    "key", ["cartesian", "cylindrical", "scara", "articulated6", "planar2r", "spherical"]
)
def test_urdf_roundtrip_preserves_forward_kinematics(key):
    r = make_template(key)
    xml, warnings = rio.to_urdf(r)
    back, w2 = rio.from_urdf(xml)
    assert back.is_valid() and back.type_string() == r.type_string()
    rng = np.random.default_rng(0)
    c0, c1 = Chain(r), Chain(back)
    for _ in range(10):
        q = np.clip(rng.uniform(-1, 1, c0.n), c0.lower, c0.upper)
        assert np.allclose(c0.forward(q), c1.forward(q), atol=1e-8)
    assert any(
        "velocity" in w for w in warnings
    )  # required-by-URDF fields we do not invent are reported


def test_urdf_roundtrip_preserves_inertial_and_limits():
    r = rrp_reference(limits=[(-3.0, 3.0), (-3.0, 3.0), (-0.9, 1.0)])
    xml, _ = rio.to_urdf(r)
    back, _ = rio.from_urdf(xml)
    assert back.joints[2].lower == pytest.approx(-0.9) and back.joints[2].upper == pytest.approx(
        1.0
    )
    q = np.array([0.1, -0.2, 0.3])
    assert np.allclose(Dynamics(back).gravity_torque(q), Dynamics(r).gravity_torque(q), rtol=1e-6)


def test_urdf_unrepresentable_things_are_reported_not_dropped():
    from rmc.robot import ops

    h = ops.add_joint(make_template("empty"), "H", pitch=0.01)
    with pytest.raises(RobotModelError, match="helicoidal"):
        rio.to_urdf(h)
    _, w = rio.to_urdf(rrp_reference())
    assert any("radio interior" in x for x in w)


def test_urdf_import_rejects_unsupported_and_hostile_input():
    base = '<robot name="r"><link name="a"/><link name="b"/>{}</robot>'
    joint = '<joint name="j" type="{}"><parent link="a"/><child link="b"/></joint>'
    with pytest.raises(RobotModelError, match="floating"):
        rio.from_urdf(base.format(joint.format("floating")))
    with pytest.raises(RobotModelError, match="DOCTYPE"):
        rio.from_urdf('<?xml version="1.0"?><!DOCTYPE x [<!ENTITY a "aaaa">]>' + base.format(""))
    with pytest.raises(RobotModelError, match="XML"):
        rio.from_urdf("<robot>")
    with pytest.raises(RobotModelError, match="robot"):
        rio.from_urdf("<foo/>")
    r, w = rio.from_urdf(
        '<robot name="m"><link name="a"><visual><geometry><mesh filename="x.stl"/></geometry></visual></link>'
        '<link name="b"/><joint name="j" type="revolute"><parent link="a"/><child link="b"/><axis xyz="0 1 0"/>'
        '<limit lower="-1" upper="1" effort="3" velocity="2"/></joint></robot>'
    )
    assert any("mesh" in x for x in w) and r.joints[0].vmax == 2.0 and r.is_valid()


def test_urdf_branched_tree_is_flagged_as_not_serial():
    xml = (
        '<robot name="t"><link name="a"/><link name="b"/><link name="c"/>'
        '<joint name="j1" type="fixed"><parent link="a"/><child link="b"/></joint>'
        '<joint name="j2" type="fixed"><parent link="a"/><child link="c"/></joint></robot>'
    )
    r, _ = rio.from_urdf(xml)
    assert "branching" in {i.code for i in r.validate()}
    assert isinstance(Robot.from_dict(r.to_dict()), Robot)
