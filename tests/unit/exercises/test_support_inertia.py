"""Verify the principal moments of the supports in exported exercise models."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections.abc import Callable

import pytest

from drake_models.exercises.bench_press.bench_press_model import build_bench_press_model
from drake_models.exercises.sit_to_stand.sit_to_stand_model import (
    build_sit_to_stand_model,
)


@pytest.mark.parametrize(
    ("build", "name"),
    [(build_bench_press_model, "bench_pad"), (build_sit_to_stand_model, "chair_seat")],
)
def test_support_inertia_matches_box_axes(build: Callable[[], str], name: str) -> None:
    """Each moment uses the two dimensions perpendicular to its axis."""
    support = ET.fromstring(build()).find(f"model/link[@name='{name}']")
    assert support is not None
    size = support.findtext("visual/geometry/box/size")
    mass = support.findtext("inertial/mass")
    assert size and mass
    x, y, z = map(float, size.split())
    expected = (
        float(mass) * (y**2 + z**2) / 12,
        float(mass) * (x**2 + z**2) / 12,
        float(mass) * (x**2 + y**2) / 12,
    )
    actual = tuple(
        float(support.findtext(f"inertial/inertia/{axis}", "nan"))
        for axis in ("ixx", "iyy", "izz")
    )
    # SDF stores the moments to six decimal places.
    assert actual == pytest.approx(expected, abs=0.5e-6)
