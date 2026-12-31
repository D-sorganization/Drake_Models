"""Regression tests for the shared CI gates in ``ci-standard.yml``.

Two fleet-wide failures made every PR's lint/tests/quality-gate red:

* ``actions/setup-python`` was pointed at a per-job ``AGENT_TOOLSDIRECTORY``
  that does not contain the provisioned interpreters, so it failed with
  "The version 'X.Y' with architecture 'x64' was not found for Debian 12"
  before any test ran.
* ``pip-audit`` flagged Pillow CVE-2026-137940, for which no fixed release
  exists yet; the ignore must stay documented in ``.github/cve-exceptions.md``.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
WORKFLOW = ROOT / ".github/workflows/ci-standard.yml"
CVE_EXCEPTIONS = ROOT / ".github/cve-exceptions.md"


def _load_workflow() -> dict:
    workflow = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    assert isinstance(workflow, dict)
    return workflow


@pytest.mark.parametrize("job_name", ["lint", "tests"])
def test_python_setup_uses_the_provisioned_cache(job_name: str) -> None:
    """Custom cache roots hide the Python versions provisioned on Debian."""
    workflow = _load_workflow()
    job = workflow["jobs"][job_name]
    setup = next(
        step
        for step in job["steps"]
        if str(step.get("uses", "")).startswith("actions/setup-python@")
    )
    for scope in (workflow, job, setup):
        env = scope.get("env") or {}
        assert "AGENT_TOOLSDIRECTORY" not in env
        assert "RUNNER_TOOL_CACHE" not in env


def test_pip_audit_ignores_only_documented_cves() -> None:
    """Every ``--ignore-vuln`` in the audit step needs a dated exception entry."""
    text = WORKFLOW.read_text(encoding="utf-8")
    ignored = set(re.findall(r"--ignore-vuln\s+(\S+)", text))
    assert ignored, "expected at least one documented pip-audit exception"
    assert CVE_EXCEPTIONS.is_file(), "missing .github/cve-exceptions.md"
    documented = CVE_EXCEPTIONS.read_text(encoding="utf-8")
    for vuln_id in sorted(ignored):
        assert vuln_id in documented, f"{vuln_id} is ignored but not documented"
        assert re.search(rf"{re.escape(vuln_id)}.*#\d+", documented), (
            f"{vuln_id} entry must cite a tracking issue"
        )
