"""Trajectory timestamp tests (#463): n samples span (n-1) intervals of dt."""

from __future__ import annotations

import numpy as np
import pytest

from drake_models.optimization.trajectory_types import TrajectoryConfig


@pytest.mark.parametrize(("n", "dt"), [(2, 0.1), (3, 0.1), (100, 0.01)])
def test_total_time_is_n_minus_one_intervals(n: int, dt: float) -> None:
    config = TrajectoryConfig(n_timesteps=n, dt=dt)
    assert config.total_time == pytest.approx((n - 1) * dt)
    times = np.linspace(0.0, config.total_time, config.n_timesteps)
    np.testing.assert_allclose(np.diff(times), dt)
    assert len(times) == n
    assert times[0] == pytest.approx(0.0)
