"""The 3D model must describe exactly the arm of the maths (and of the course figure)."""

from __future__ import annotations

import numpy as np
import pytest

from rmc import ArmKinematics, default_parameters
from rmcsim import scene
from rmcsim.config import SimConfig

# World coordinates at HOME read from legacy/matlab/Enunciado/figRobot6gdl.fig
# (the course figure of the 6-DOF robot): axis end points of the first three links ...
FIG_LINKS = [
    ((0, 0, 1), (0, -0.5, 1)),  # L1
    ((0, -0.5, 1), (0, -0.5, 2)),  # L2
    ((0, -0.5, 2), (-1, -0.5, 2)),  # L3A
    ((-1, -0.5, 2), (-1, -1, 2)),  # L3B
]
# ... and the red actuator cylinders of joints 1-3: (centre, axis direction up to sign, length, radius)
FIG_ACTUATORS = {
    "q1": ((0, 0, 1), (1, 0, 0), 0.15, 0.10),
    "q2": ((0, -0.5, 1), (0, 1, 0), 0.15, 0.10),
    "q3": ((0, -0.5, 2), (1, 0, 0), 0.15, 0.10),
}
FIG_GUIDE = ((0, -0.5, 2), (1, 0, 0), 0.50, 0.05)


@pytest.fixture(scope="module")
def setup():
    params = default_parameters()
    kin = ArmKinematics(params.dimensions)
    model = scene.model_description(params, kin, SimConfig())
    return params, kin, model


def world_points(kin, model, q):
    F = kin.chain.frames(q)

    def to_world(frame, p):
        return F[frame][:3, :3] @ np.asarray(p, float) + F[frame][:3, 3]

    return F, to_world


def test_link_segments_coincide_with_course_figure_at_home(setup):
    _, kin, model = setup
    _, to_world = world_points(kin, model, [0, 0, 0])
    got = []
    for link in model["links"]:
        for s in link["segments"]:
            got.append((to_world(link["frame"], s["a"]), to_world(link["frame"], s["b"])))
    assert len(got) == len(FIG_LINKS)
    for (a, b), (fa, fb) in zip(got, FIG_LINKS, strict=True):
        assert np.allclose(a, fa, atol=1e-12) and np.allclose(b, fb, atol=1e-12)


def test_actuators_sit_on_the_joint_axes_like_the_figure(setup):
    _, kin, model = setup
    F, to_world = world_points(kin, model, [0, 0, 0])
    for ac in model["actuators"]:
        centre = to_world(ac["frame"], ac["center"])
        axis = F[ac["frame"]][:3, :3] @ np.asarray(ac["axis"], float)
        if ac.get("guide"):
            fc, fa, fl, fr = FIG_GUIDE
        else:
            fc, fa, fl, fr = FIG_ACTUATORS[ac["drives"]]
        assert np.allclose(centre, fc, atol=1e-12), ac
        assert abs(abs(axis @ np.asarray(fa)) - 1.0) < 1e-12, ac  # parallel up to sign
        assert ac["length"] == pytest.approx(fl) and ac["radius"] == pytest.approx(fr)


def test_each_actuator_axis_is_its_joint_axis_for_any_configuration(setup):
    """Motor i is rigidly attached to the frame whose z axis is joint i's axis."""
    _, kin, model = setup
    rng = np.random.default_rng(1)
    for _ in range(20):
        q = rng.uniform([-3, -3, -0.9], [3, 3, 1.0])
        F = kin.chain.frames(q)
        for ac in model["actuators"]:
            j = int(ac["drives"][1:]) - 1
            axis_world = F[ac["frame"]][:3, :3] @ np.asarray(ac["axis"], float)
            joint_axis = F[model["joints"][j]["axis_frame"]][:3, 2]
            assert np.allclose(axis_world, joint_axis, atol=1e-12)


def test_dh_table_exported_to_the_browser_reproduces_rmc_kinematics(setup):
    """Independent DH product from the JSON (what the browser evaluates) vs rmc closed form."""
    _, kin, model = setup

    def dh(theta, d, a, alpha):
        ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
        return np.array(
            [
                [ct, -st * ca, st * sa, a * ct],
                [st, ct * ca, -ct * sa, a * st],
                [0, sa, ca, d],
                [0, 0, 0, 1.0],
            ]
        )

    rng = np.random.default_rng(2)
    for _ in range(200):
        q = rng.uniform([-3.1, -3.1, -0.9], [3.1, 3.1, 1.0])
        T = np.array(model["base"]).reshape(4, 4)
        for j, qi in zip(model["joints"], q, strict=True):
            th, d = (
                j["theta"] + (qi if j["type"] == "R" else 0),
                j["d"] + (qi if j["type"] == "P" else 0),
            )
            T = T @ dh(th, d, j["a"], j["alpha"])
        assert np.allclose(T[:3, 3], kin.position(q), atol=1e-12)
        assert np.allclose(T, kin.chain.end_transform(q), atol=1e-12)


def test_link_masses_in_the_model_are_those_of_the_dynamic_model(setup):
    params, _, model = setup
    for link, mp in zip(model["links"], params.link_mass_properties(), strict=True):
        assert link["mass"] == pytest.approx(mp.mass)


def test_lateral_segment_end_is_the_end_point_for_any_q(setup):
    _, kin, model = setup
    rng = np.random.default_rng(3)
    for _ in range(50):
        q = rng.uniform([-3, -3, -0.9], [3, 3, 1.0])
        F = kin.chain.frames(q)
        end_local = model["links"][2]["segments"][1]["b"]  # (0,0,0) in frame 3
        assert np.allclose(F[3][:3, :3] @ end_local + F[3][:3, 3], kin.position(q), atol=1e-12)


def test_joint_types_and_positive_directions(setup):
    _, kin, model = setup
    assert [j["type"] for j in model["joints"]] == ["R", "R", "P"]
    F = kin.chain.frames([0, 0, 0])
    # positive q1 rotates about +z0 = +x_B (right-hand rule)
    assert np.allclose(F[model["joints"][0]["axis_frame"]][:3, 2], [1, 0, 0])
    q = np.array([0.1, 0, 0])
    p0, p1 = kin.position([0, 0, 0]), kin.position(q)
    w = np.cross(
        [1, 0, 0], p0 - np.array([0, 0, 1.0])
    )  # velocity direction for +rotation about x_B
    assert (p1 - p0) @ w > 0


def test_provenance_flags_limits_as_provisional(setup):
    _, _, model = setup
    assert "PROVISIONAL" in model["provenance"]["limits"]
    assert all(j["provisional"] for j in model["config"]["joints"])
