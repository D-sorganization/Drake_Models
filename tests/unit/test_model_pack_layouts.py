"""Model-pack discovery in source checkouts and installed wheels."""

from __future__ import annotations

from pathlib import Path

import pytest

from drake_models import model_pack


@pytest.fixture
def package_dir(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """Point the pack at a package isolated from the repository manifest."""
    package = tmp_path / "src" / "drake_models"
    package.mkdir(parents=True)
    monkeypatch.setattr(model_pack, "__file__", str(package / "model_pack.py"))
    monkeypatch.setattr(model_pack.resources, "files", lambda name: package)
    return package


def test_wheel_uses_packaged_exercises(package_dir: Path) -> None:
    """The installed manifest still contains the source-relative root."""
    (package_dir / "model_pack.yaml").write_text(
        "models_root: src/drake_models/exercises\n", encoding="utf-8"
    )
    exercises = package_dir / "exercises"
    exercises.mkdir()
    assert model_pack.resolve() == exercises


def test_source_respects_manifest_root(tmp_path: Path, package_dir: Path) -> None:
    """A source checkout may declare its own relative models directory."""
    (tmp_path / "model_pack.yaml").write_text("models_root: models\n", encoding="utf-8")
    models = tmp_path / "models"
    models.mkdir()
    assert model_pack.resolve() == models


@pytest.mark.parametrize("installed", [True, False])
def test_missing_exercises_raise_file_error(
    tmp_path: Path, package_dir: Path, installed: bool
) -> None:
    """Both package layouts report a missing directory consistently."""
    root = package_dir if installed else tmp_path
    (root / "model_pack.yaml").write_text("engine: drake\n", encoding="utf-8")
    with pytest.raises(FileNotFoundError, match="exercises"):
        model_pack.resolve()


def test_missing_manifest_raises_file_error(package_dir: Path) -> None:
    """Absence of a manifest must fail even when exercises exist."""
    (package_dir / "exercises").mkdir()
    with pytest.raises(FileNotFoundError, match="model_pack.yaml"):
        model_pack.resolve()


def test_manifest_uses_package_resource(package_dir: Path) -> None:
    """An installed manifest is available via the package resources API."""
    (package_dir / "model_pack.yaml").write_text("engine: drake\n", encoding="utf-8")
    assert model_pack.manifest() == {"engine": "drake"}


def test_unavailable_package_resource_falls_back_to_source(
    package_dir: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A missing resource loader leaves source discovery usable."""

    def unavailable(name: str) -> None:
        raise ModuleNotFoundError(name)

    monkeypatch.setattr(model_pack.resources, "files", unavailable)
    (tmp_path / "model_pack.yaml").write_text("engine: drake\n", encoding="utf-8")
    assert model_pack.manifest() == {"engine": "drake"}


def test_manifest_rejects_non_mapping(package_dir: Path) -> None:
    """A YAML sequence cannot describe the exercise pack."""
    (package_dir / "model_pack.yaml").write_text("- squat\n", encoding="utf-8")
    with pytest.raises(ValueError, match="mapping"):
        model_pack.manifest()
