"""Physical alignment of body segment shapes with their link frames."""

from __future__ import annotations

import xml.etree.ElementTree as ET

import pytest

from drake_models.shared.body import BodyModelSpec, create_full_body

_LIMBS = ("upper_arm", "forearm", "hand", "thigh", "shank", "foot")
_SEGMENTS = ["torso", "head", *(f"{part}_{side}" for part in _LIMBS for side in "lr")]


def _pose(element: ET.Element) -> tuple[float, ...]:
    """Return the local SDF pose, which defaults to identity."""
    return tuple(map(float, element.findtext("pose", "0 0 0 0 0 0").split()))


@pytest.fixture(scope="module", params=[1.75, 2.0])
def body(request: pytest.FixtureRequest) -> dict[str, ET.Element]:
    """Build both standard and scaled bodies through the public API."""
    return create_full_body(ET.Element("model"), BodyModelSpec(height=request.param))


@pytest.mark.parametrize("name", _SEGMENTS)
def test_uniform_segment_extends_from_joint(
    body: dict[str, ET.Element], name: str
) -> None:
    """A segment begins at the joint and extends one full length along Z."""
    link = body[name]
    inertia = link.find("inertial")
    assert inertia is not None
    for tag in ("visual", "collision"):
        shape = link.find(f"{tag}[@name='{name}_{tag}']")
        assert shape is not None
        if name == "torso":
            size = shape.findtext("geometry/box/size")
            assert size
            length = float(size.split()[2])
        else:
            length = float(shape.findtext("geometry/cylinder/length", "nan"))
        center_z = length / 2 if name in ("torso", "head") else -length / 2
        assert _pose(shape) == pytest.approx((0, 0, center_z, 0, 0, 0), abs=0.5e-6)
        assert _pose(shape) == pytest.approx(_pose(inertia))
        assert shape.find("geometry/pose") is None


@pytest.mark.parametrize("side", ["l", "r"])
def test_foot_cylinder_meets_sole_box(body: dict[str, ET.Element], side: str) -> None:
    """The independent contact box starts at the bottom of the foot."""
    foot = body[f"foot_{side}"]
    cylinder = foot.find(f"collision[@name='foot_{side}_collision']")
    sole = foot.find(f"collision[@name='foot_{side}_contact']")
    assert cylinder is not None and sole is not None
    length = float(cylinder.findtext("geometry/cylinder/length", "nan"))
    size = sole.findtext("geometry/box/size")
    assert size
    thickness = float(size.split()[2])
    assert _pose(sole)[2] + thickness / 2 == pytest.approx(-length)
    assert _pose(cylinder)[2] - length / 2 == pytest.approx(-length)


def test_pelvis_remains_centered(body: dict[str, ET.Element]) -> None:
    """The pelvis frame is at the middle of its box."""
    for tag in ("visual", "collision", "inertial"):
        shape = body["pelvis"].find(tag)
        assert shape is not None
        assert _pose(shape) == pytest.approx((0, 0, 0, 0, 0, 0))
