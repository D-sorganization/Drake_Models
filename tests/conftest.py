"""Pytest session configuration for Drake_Models."""

from __future__ import annotations

from typing import Any

from drake_models.loader import ensure_drake_log_filter


def pytest_configure(config: Any) -> None:  # noqa: ARG001
    """Register the Drake log-record filter before any test runs."""
    ensure_drake_log_filter()
