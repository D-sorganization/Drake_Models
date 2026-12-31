"""Engine-free checks of the tracking controller's inverse dynamics inputs."""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

from drake_models.simulation import simulator


class _Pendulum:
    """A welded one-joint plant with inertia 2 and gravity torque -3."""

    def num_velocities(self) -> int:
        """Return the number of generalized velocities."""
        return 1

    def CalcGravityGeneralizedForces(self, context: object) -> np.ndarray:
        """Return the gravity torque at the test posture."""
        return np.array([-3.0])

    def CalcForceElementsContribution(
        self, context: object, forces: np.ndarray
    ) -> None:
        """Populate the applied forces just as Drake's plant does."""
        forces[:] = self.CalcGravityGeneralizedForces(context)

    def CalcInverseDynamics(
        self, context: object, vdot: np.ndarray, forces: np.ndarray
    ) -> np.ndarray:
        """Return the actuator torque required after applied forces."""
        return 2.0 * vdot - forces


@pytest.mark.parametrize(("acceleration", "expected"), [(0.0, 3.0), (2.0, 7.0)])
def test_computed_torque_includes_gravity(
    monkeypatch: pytest.MonkeyPatch, acceleration: float, expected: float
) -> None:
    """The dynamic path must supply the holding torque even at rest."""
    plant = _Pendulum()
    tree = SimpleNamespace(MultibodyForces=lambda p: np.zeros(p.num_velocities()))
    monkeypatch.setattr(simulator, "_drake", lambda name: tree)
    layout = simulator._Layout(("joint",), (0,), (0,), (), ())
    context = object()
    torque = simulator._feedforward(
        plant, context, layout, (), np.array([acceleration])
    )
    assert torque == pytest.approx([expected])
    if acceleration == 0.0:
        assert torque == pytest.approx(
            simulator._feedforward(plant, context, layout, ())
        )
