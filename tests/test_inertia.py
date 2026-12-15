import numpy as np
import pytest

from rmc.inertia import (
    CylinderSegment,
    MassProperties,
    check_physical_inertia,
    combine,
    parallel_axis,
)


def test_solid_cylinder_matches_textbook():
    r, L, rho = 0.05, 2.0, 7800.0
    m = rho * np.pi * r**2 * L
    mp = CylinderSegment((0, 0, 0), (0, 0, L), r, 0.0, rho).mass_properties()
    assert mp.mass == pytest.approx(m)
    np.testing.assert_allclose(mp.com, [0, 0, L / 2])
    np.testing.assert_allclose(np.diag(mp.inertia),
                               [m * (3 * r**2 + L**2) / 12] * 2 + [m * r**2 / 2], rtol=1e-12)


def test_oblique_cylinder_is_rotated_tensor():
    seg = CylinderSegment((0, 0, 0), (1, 1, 0), 0.1, 0.05, 1000.0)
    mp = seg.mass_properties()
    u = np.array([1, 1, 0]) / np.sqrt(2)
    axial = u @ mp.inertia @ u
    assert axial == pytest.approx(0.5 * mp.mass * (0.1**2 + 0.05**2))


def test_parallel_axis_and_combine_l_shape():
    # two point-like rods: compare combine() with direct parallel-axis sums
    a = CylinderSegment((0, 0, 0), (1, 0, 0), 0.01, 0, 1000).mass_properties()
    b = CylinderSegment((1, 0, 0), (1, 0, 2), 0.01, 0, 1000).mass_properties()
    c = combine([a, b])
    assert c.mass == pytest.approx(a.mass + b.mass)
    np.testing.assert_allclose(c.com, (a.mass * a.com + b.mass * b.com) / c.mass)
    about_origin = parallel_axis(c.inertia, c.mass, c.com)
    direct = parallel_axis(a.inertia, a.mass, a.com) + parallel_axis(b.inertia, b.mass, b.com)
    np.testing.assert_allclose(about_origin, direct, rtol=1e-12)


def test_course_link_properties_match_legacy_values(params):
    """Masses/inertias derived from geometry reproduce the legacy hand calculations."""
    b1, b2, b3 = params.link_mass_properties()
    assert [b1.mass, b2.mass, b3.mass] == pytest.approx([32.7982, 65.5965, 98.3947], abs=1e-3)
    np.testing.assert_allclose(np.diag(b1.inertia), [0.817768453333333] * 2 + [0.26894524],
                               rtol=1e-6)
    np.testing.assert_allclose(np.diag(b2.inertia), [0.5378913, 5.73532065, 5.73532065], rtol=1e-6)
    legacy_I33 = np.array([[11.4706333622699, 0, 2.73318560862358],
                           [0, 13.3860498367935, 0],
                           [2.73318560862358, 0, 2.72225286618921]])
    np.testing.assert_allclose(b3.inertia, legacy_I33, rtol=1e-9, atol=1e-12)
    np.testing.assert_allclose(b3.com, [5 / 12, 0, -1 / 3], atol=1e-12)


@pytest.mark.parametrize("kwargs", [
    dict(outer_radius=0.0, inner_radius=0.0, density=1.0),
    dict(outer_radius=0.1, inner_radius=0.1, density=1.0),
    dict(outer_radius=0.1, inner_radius=0.0, density=0.0),
])
def test_invalid_segments_rejected(kwargs):
    with pytest.raises(ValueError):
        CylinderSegment((0, 0, 0), (0, 0, 1), **kwargs)
    with pytest.raises(ValueError):
        CylinderSegment((0, 0, 0), (0, 0, 0), 0.1, 0.0, 1.0)


def test_unphysical_inertia_rejected():
    with pytest.raises(ValueError):
        check_physical_inertia(np.diag([1.0, 1.0, 3.0]))  # triangle inequality
    with pytest.raises(ValueError):
        check_physical_inertia([[1, 0.5, 0], [0, 1, 0], [0, 0, 1]])  # asymmetric
    with pytest.raises(ValueError):
        MassProperties(-1.0, np.zeros(3), np.eye(3))
