"""Data model, structural validation and editing operations of the generic robot."""

from __future__ import annotations

import numpy as np
import pytest
from robot_helpers import random_robot  # noqa: I001

from rmc.robot import Chain, Robot, RobotModelError, make_template, ops
from rmc.robot.model import Joint, Link, matrix_to_rpy, rpy_to_matrix
from rmc.robot.templates import TEMPLATES, composite_joint


def codes(robot: Robot) -> set[str]:
    return {i.code for i in robot.validate() if i.level == "error"}


@pytest.mark.parametrize("key", sorted(TEMPLATES))
def test_every_template_is_valid_and_roundtrips(key):
    r = make_template(key)
    assert not [i for i in r.validate() if i.level == "error"]
    again = Robot.from_dict(r.to_dict())
    assert again.to_dict() == r.to_dict()


def test_rpy_roundtrip_including_gimbal_lock():
    rng = np.random.default_rng(0)
    for rpy in [*rng.uniform(-3, 3, (20, 3)), [0.3, np.pi / 2, 0.2], [0.0, -np.pi / 2, 1.0]]:
        R = rpy_to_matrix(rpy)
        assert np.allclose(rpy_to_matrix(matrix_to_rpy(R)), R, atol=1e-12)


def test_disconnected_component_is_detected():
    r = make_template("planar2r")
    r.links.append(Link("orphan"))
    assert "disconnected" in codes(r)
    with pytest.raises(RobotModelError):
        Chain(r)


def test_cycle_is_detected():
    r = make_template("planar2r")
    r.joints[0].parent = r.joints[-1].child  # base→link1 becomes tool→link1
    assert codes(r) & {"cycle", "cycle_or_island", "disconnected"}
    r2 = make_template("planar2r")
    r2.joints.append(Joint("back", "R", r2.joints[-1].child, "base"))
    assert codes(r2)  # a loop back to the base is never a valid serial chain


def test_branching_and_closed_loops_are_rejected_with_explanation():
    r = make_template("planar2r")
    r.links.append(Link("extra"))
    r.joints.append(Joint("branch", "R", "link_q1", "extra"))
    assert "branching" in codes(r)
    msg = next(i.message for i in r.validate() if i.code == "branching")
    assert "ramifican" in msg
    r2 = make_template("planar2r")
    r2.joints.append(Joint("loop", "R", "base", "link_q2"))
    assert "multiple_parents" in codes(r2)


@pytest.mark.parametrize(
    "mutate, code",
    [
        (lambda r: setattr(r.joints[0], "axis", [0, 0, 0]), "zero_axis"),
        (lambda r: setattr(r.joints[0], "lower", 9.0), "bad_limits"),
        (lambda r: setattr(r.joints[0], "home", 99.0), "home_outside"),
        (lambda r: setattr(r.joints[0], "type", "X"), "bad_type"),
        (lambda r: setattr(r.joints[0], "type", "S"), "unsupported_type"),
        (lambda r: setattr(r.joints[0], "child", "ghost"), "dangling"),
        (lambda r: setattr(r.joints[0], "vmax", -1.0), "bad_rate"),
        (lambda r: r.links.append(Link("base")), "duplicate_id"),
    ],
)
def test_validation_errors(mutate, code):
    r = make_template("planar2r")
    mutate(r)
    assert code in codes(r)


def test_nonphysical_inertia_is_an_error():
    r = make_template("planar2r")
    r.links[1].inertial.mass = 1.0
    r.links[1].inertial.com = [0, 0, 0]
    r.links[1].inertial.inertia = [1.0, 1.0, 10.0, 0, 0, 0]  # violates the triangle inequality
    assert "bad_inertia" in codes(r)
    r.links[1].inertial.mass = -1.0
    assert "bad_mass" in codes(r)


def test_unknown_limits_stay_unknown_and_are_reported():
    r = Robot.from_dict(make_template("planar2r").to_dict())
    r.joints[0].lower = r.joints[0].upper = None
    issues = r.validate()
    assert any(i.code == "limits_unknown" for i in issues)
    assert np.isnan(Chain(r).lower[0])  # never defaulted to a number
    assert r.to_dict()["joints"][0]["lower"] is None


def test_malformed_input_raises_clear_errors():
    with pytest.raises(RobotModelError, match="esquema"):
        Robot.from_dict({"schema": "other"})
    with pytest.raises(RobotModelError, match="versión"):
        Robot.from_dict({"schema": "rmc.robot", "version": 99})
    with pytest.raises(RobotModelError, match="axis"):
        Robot.from_dict(
            {
                "links": [{"id": "b"}],
                "joints": [
                    {"id": "j", "type": "R", "parent": "b", "child": "c", "axis": [1, "x", 0]}
                ],
            }
        )
    with pytest.raises(RobotModelError, match="demasiados"):
        Robot.from_dict({"links": [{"id": str(i)} for i in range(70)]})


# ------------------------------------------------------------------------------ editing operations
def test_add_remove_duplicate_move_keep_validity():
    r = make_template("scara")
    for out in (
        ops.add_joint(r, "R", after="link_q2"),
        ops.add_joint(r, "P"),
        ops.add_composite(r, "C"),
        ops.duplicate_joint(r, "q2"),
        ops.move_joint(r, "q2", -1),
        ops.remove_joint(r, "q2"),
        ops.remove_joint(r, "q4"),
    ):
        assert out.is_valid(), [i.message for i in out.validate()]
    assert ops.add_composite(make_template("empty"), "PL").type_string() == "PPR"
    assert ops.add_composite(make_template("empty"), "S").type_string() == "RRR"
    assert {k: [p["type"] for p in composite_joint(k, "x")] for k in ("C", "S", "PL")} == {
        "C": ["R", "P"],
        "S": ["R", "R", "R"],
        "PL": ["P", "P", "R"],
    }


def test_inserting_a_joint_does_not_move_the_robot_at_home():
    r = make_template("articulated")
    q = Chain(r).home
    before = Chain(r).forward(q)
    out = ops.add_joint(r, "R", after="link_q2", jid="extra")
    q2 = Chain(out).home
    assert np.allclose(Chain(out).forward(q2), before)


def test_removing_a_joint_preserves_the_remaining_geometry_at_home():
    r = make_template("scara")
    out = ops.remove_joint(r, "q3")  # prismatic with home 0: downstream offsets absorb its origin
    q = np.array([0.4, -0.3, 0.2])
    full = np.array([0.4, -0.3, 0.0, 0.2])
    assert np.allclose(Chain(out).forward(q), Chain(r).forward(full), atol=1e-12)


def test_remove_absorbs_nonzero_home():
    r = make_template("cylindrical")
    r.joints[1].home = 0.25  # prismatic z at 0.25 m
    out = ops.remove_joint(r, "z")
    q = np.array([0.6, 0.3])
    assert np.allclose(
        Chain(out).forward(q), Chain(r).forward(np.array([0.6, 0.25, 0.3])), atol=1e-12
    )


def test_ops_reject_bad_requests():
    r = make_template("planar2r")
    with pytest.raises(RobotModelError):
        ops.remove_joint(r, "nope")
    with pytest.raises(RobotModelError):
        ops.move_joint(r, "q1", -1)
    with pytest.raises(RobotModelError):
        ops.add_joint(r, "C")  # composite as a simple joint


def test_unique_ids_on_repeated_adds():
    r = make_template("empty")
    for _ in range(5):
        r = ops.add_joint(r, "R")
    ids = [x.id for x in r.joints] + [x.id for x in r.links]
    assert len(ids) == len(set(ids)) and r.is_valid()


def test_random_robots_are_valid_chains():
    for seed in range(20):
        r = random_robot(seed)
        assert r.is_valid() and Chain(r).n == len(r.moving_joints())
