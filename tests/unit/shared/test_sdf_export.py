"""Round-trip tests for shape placement and contact parameters in SDF."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import pytest

from drake_models.shared.utils.sdf_helpers import (
    DRAKE_NS,
    add_contact_geometry,
    add_ground_plane_contact,
    add_link,
    make_box_geometry,
    make_cylinder_geometry_y,
    serialize_model,
)


def _pose(shape: ET.Element) -> tuple[float, ...]:
    text = shape.findtext("pose")
    assert text is not None
    assert shape.find("geometry/pose") is None
    return tuple(map(float, text.split()))


def test_reusing_y_cylinder_keeps_both_poses(model: ET.Element) -> None:
    """A shared shape must keep its rotation in both serialized wrappers."""
    geometry = make_cylinder_geometry_y(0.05, 1.5)
    original = ET.tostring(geometry)
    add_link(
        model,
        name="shaft",
        mass=2.0,
        mass_center=(0, 0, 0),
        inertia_xx=0.4,
        inertia_yy=0.01,
        inertia_zz=0.4,
        visual_geometry=geometry,
        collision_geometry=geometry,
    )
    root = ET.fromstring(serialize_model(model))
    for tag in ("visual", "collision"):
        shape = root.find(f"link/{tag}")
        assert shape is not None
        assert _pose(shape) == pytest.approx((0, 0, 0, math.pi / 2, 0, 0))
    assert ET.tostring(geometry) == original


def test_contact_pose_composes_with_local_shape_pose() -> None:
    """The collision frame rotates the shape's local translation and axes."""
    geometry = make_cylinder_geometry_y(0.05, 1.5)
    pose = geometry.find("pose")
    assert pose is not None
    pose.text = "0.25 0 0 1.570796 0 0"
    original = ET.tostring(geometry)
    collision = add_contact_geometry(
        ET.Element("link"),
        name="bar",
        geometry=geometry,
        pose=(1, 2, 3, 0, 0, math.pi / 2),
    )
    shape = ET.fromstring(serialize_model(collision))
    assert _pose(shape) == pytest.approx((1, 2.25, 3, math.pi / 2, 0, math.pi / 2))
    assert ET.tostring(geometry) == original


@pytest.mark.parametrize("rigid", [False, True])
def test_contact_coefficients_survive_serialization(rigid: bool) -> None:
    """Compliant and rigid contact properties retain small positive values."""
    values = {"mu_static": 0.83, "mu_dynamic": 0.04}
    if rigid:
        link = add_ground_plane_contact(ET.Element("model"), **values)
    else:
        link = ET.Element("link")
        values.update(hydroelastic_modulus=1234.5, hunt_crossley_dissipation=0.015)
        add_contact_geometry(
            link, name="sole", geometry=make_box_geometry(0.3, 0.1, 0.02), **values
        )
    root = ET.fromstring(serialize_model(link))
    properties = root.find(f"collision/{{{DRAKE_NS}}}proximity_properties")
    assert properties is not None
    for name, value in values.items():
        actual = properties.findtext(f"{{{DRAKE_NS}}}{name}")
        assert actual is not None
        assert float(actual) == pytest.approx(value)
