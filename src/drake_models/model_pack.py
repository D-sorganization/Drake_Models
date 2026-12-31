"""Model-pack entry point for UpstreamDrift launcher integration.

Exposes the three functions required by the ``biomech.model_pack`` entry-point
group:

* :func:`resolve` -- locate the directory that holds the exercise sub-packages.
* :func:`manifest` -- return the parsed ``model_pack.yaml`` manifest.
* :func:`list_exercises` -- enumerate exercise ids declared in the manifest.

The manifest itself (``model_pack.yaml``) ships at the repository root and is
included in the wheel via ``[tool.hatch.build.targets.wheel.force-include]``
so installed consumers can load it without the source tree.
"""

from __future__ import annotations

from importlib import resources
from pathlib import Path
from typing import Any

import yaml

_MANIFEST_FILENAME = "model_pack.yaml"


def _load_manifest_text() -> str:
    """Return the raw YAML text of the manifest, search wheel + source tree.

    The wheel ships ``model_pack.yaml`` inside the ``drake_models`` package
    via ``force-include``; the source tree keeps it at the repository root.
    Try the package resource first, then fall back to walking up from this
    file.
    """
    try:
        pkg_files = resources.files("drake_models")
        candidate = pkg_files.joinpath(_MANIFEST_FILENAME)
        if candidate.is_file():
            return candidate.read_text(encoding="utf-8")
    except (FileNotFoundError, ModuleNotFoundError):
        pass

    return _manifest_path().read_text(encoding="utf-8")


def _manifest_path() -> Path:
    """Find the nearest on-disk manifest, including the installed package."""
    for parent in Path(__file__).resolve().parents:
        candidate = parent / _MANIFEST_FILENAME
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(f"Could not locate {_MANIFEST_FILENAME} on disk")


def manifest() -> dict[str, Any]:
    """Return the parsed ``model_pack.yaml`` manifest as a ``dict``.

    Returns:
        Mapping with keys such as ``schema``, ``engine``, ``axis_convention``,
        and ``exercises`` (a list of ``{"id": str, "path": str}`` entries).

    Raises:
        FileNotFoundError: When the manifest cannot be located.
        yaml.YAMLError: When the manifest is not valid YAML.
    """
    data = yaml.safe_load(_load_manifest_text())
    if not isinstance(data, dict):
        raise ValueError(
            f"{_MANIFEST_FILENAME} must parse to a mapping, got {type(data).__name__}",
        )
    return data


def resolve() -> Path:
    """Return the absolute path to the exercises root directory.

    In a checkout, ``models_root`` is relative to the source manifest.
    Wheels bundle that same manifest beside this module, with the exercises
    installed directly inside the package.

    Returns:
        Absolute :class:`~pathlib.Path` to the models root.

    Raises:
        FileNotFoundError: If the manifest or the exercises directory is missing.
    """
    manifest_dir = _manifest_path().parent
    if manifest_dir == Path(__file__).resolve().parent:
        resolved = manifest_dir / "exercises"
    else:
        models_root = manifest().get("models_root", "src/drake_models/exercises")
        resolved = (manifest_dir / models_root).resolve()
    if not resolved.is_dir():
        raise FileNotFoundError(f"Resolved models root does not exist: {resolved}")
    return resolved


def list_exercises() -> list[str]:
    """Return the ordered list of exercise ids declared in the manifest.

    Returns:
        A list of exercise id strings (e.g. ``["squat", "deadlift", ...]``).
    """
    data = manifest()
    exercises = data.get("exercises", [])
    return [str(entry["id"]) for entry in exercises]
