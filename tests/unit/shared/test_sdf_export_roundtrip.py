"""Round-trip tests for reused SDF shapes and contact properties (#462)."""

from __future__ import annotations

import xml.etree.ElementTree as ET

import pytest

from drake_models.shared.utils.sdf_helpers import (
    DRAKE_NS,
    add_contact_geometry,
    add_ground_plane_contact,
    add_link,
    make_cylinder_geometry_y,
)

_NS = {"drake": DRAKE_NS}


def _link() -> tuple[ET.Element, ET.Element]:
    model = ET.Element("model", name="test")
    link = add_link(
        model,
        name="link0",
        mass=1.0,
        mass_center=(0, 0, 0),
        inertia_xx=0.1,
        inertia_yy=0.1,
        inertia_zz=0.1,
    )
    return model, link


def test_reused_y_cylinder_keeps_pose_for_visual_and_collision() -> None:
    model, _ = _link()
    geom = make_cylinder_geometry_y(0.05, 0.4)
    add_link(
        model,
        name="bar",
        mass=1.0,
        mass_center=(0, 0, 0),
        inertia_xx=0.1,
        inertia_yy=0.1,
        inertia_zz=0.1,
        visual_geometry=geom,
        collision_geometry=geom,
    )
    link = model.find("link[@name='bar']")
    assert link is not None
    for tag in ("visual", "collision"):
        el = link.find(tag)
        assert el is not None, tag
        pose = el.find("pose")
        assert pose is not None and pose.text is not None, tag
        roll = float(pose.text.split()[3])
        assert roll == pytest.approx(1.570796)
        assert el.find("geometry/cylinder") is not None
        assert el.find("geometry/pose") is None
    # Input geometry preserved for reuse.
    assert geom.find("pose") is not None


def test_contact_geometry_pose_moves_to_collision_and_preserves_input() -> None:
    _, link = _link()
    geom = make_cylinder_geometry_y(0.05, 0.4)
    collision = add_contact_geometry(link, name="c", geometry=geom)
    assert collision.find("geometry/pose") is None
    pose = collision.find("pose")
    assert pose is not None and pose.text is not None
    assert float(pose.text.split()[3]) == pytest.approx(1.570796)
    assert geom.find("pose") is not None


def test_contact_small_coefficients_not_rounded_to_zero() -> None:
    _, link = _link()
    geom = make_cylinder_geometry_y(0.05, 0.4)
    collision = add_contact_geometry(
        link,
        name="c",
        geometry=geom,
        mu_static=0.04,
        mu_dynamic=0.03,
        hunt_crossley_dissipation=0.04,
    )
    prox = collision.find("drake:proximity_properties", _NS)
    assert prox is not None
    assert float(prox.find("drake:mu_static", _NS).text) == pytest.approx(0.04)
    assert float(prox.find("drake:mu_dynamic", _NS).text) == pytest.approx(0.03)
    diss = prox.find("drake:hunt_crossley_dissipation", _NS)
    assert float(diss.text) == pytest.approx(0.04)


def test_ground_rigid_small_friction_not_rounded_to_zero() -> None:
    model = ET.Element("model", name="test")
    ground = add_ground_plane_contact(model, mu_static=0.04, mu_dynamic=0.03)
    collision = ground.find("collision")
    assert collision is not None
    prox = collision.find("drake:proximity_properties", _NS)
    assert prox is not None
    assert float(prox.find("drake:mu_static", _NS).text) == pytest.approx(0.04)
    assert float(prox.find("drake:mu_dynamic", _NS).text) == pytest.approx(0.03)
