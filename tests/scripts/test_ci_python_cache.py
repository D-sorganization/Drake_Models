"""Regression tests for interpreter discovery on self-hosted workers."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

WORKFLOW = Path(__file__).resolve().parents[2] / ".github/workflows/ci-standard.yml"


@pytest.mark.parametrize("job_name", ["lint", "tests"])
def test_python_setup_uses_the_provisioned_cache(job_name: str) -> None:
    """Custom cache roots hide the Python versions provisioned on Debian."""
    workflow = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    job = workflow["jobs"][job_name]
    setup = next(
        step
        for step in job["steps"]
        if step.get("uses", "").startswith("actions/setup-python@")
    )
    for scope in (workflow, job, setup):
        assert "AGENT_TOOLSDIRECTORY" not in scope.get("env", {})
        assert "RUNNER_TOOL_CACHE" not in scope.get("env", {})
