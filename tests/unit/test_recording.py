"""Pure-python tests for :mod:`drake_models.recording` (#375).

These run without pydrake: they cover the preconditions of
:func:`record_rollout` and the frame counter that reads a Meshcat static-HTML
artifact.  The real headless recording is exercised in
``tests/integration/test_record_rollout.py``.
"""

from __future__ import annotations

import base64
import struct
import sys
from pathlib import Path
from typing import Any
from unittest.mock import Mock, call

import pytest

from drake_models.recording import animation_frame_count, record_rollout


def _pack(value: Any) -> bytes:
    """Minimal msgpack encoder for the fixture subset (fixmap/str/array/int/float)."""
    if isinstance(value, bool):
        return b"\xc3" if value else b"\xc2"
    if isinstance(value, int):
        assert 0 <= value < 128
        return bytes([value])
    if isinstance(value, float):
        return b"\xcb" + struct.pack(">d", value)
    if isinstance(value, str):
        raw = value.encode()
        assert len(raw) < 32
        return bytes([0xA0 | len(raw)]) + raw
    if isinstance(value, list):
        assert len(value) < 16
        return bytes([0x90 | len(value)]) + b"".join(_pack(v) for v in value)
    assert isinstance(value, dict) and len(value) < 16
    body = b"".join(_pack(k) + _pack(v) for k, v in value.items())
    return bytes([0x80 | len(value)]) + body


def _payload_url(payload: bytes) -> str:
    """Encode one Meshcat binary command for the public HTML reader."""
    return "data:application/octet-binary;base64," + base64.b64encode(payload).decode()


def _command_html(*commands: dict[str, Any]) -> str:
    """A static-HTML stand-in embedding *commands* the way Meshcat does."""
    fetches = "\n".join(f'fetch("{_payload_url(_pack(c))}")' for c in commands)
    return f"<html><script>\n{fetches}\n</script></html>"


def _animation(frames: int) -> dict[str, Any]:
    keys = [{"time": i, "value": [0.0, 0.0, float(i)]} for i in range(frames)]
    track = {"name": ".position", "type": "vector3", "keys": keys}
    clip = {"fps": 32.0, "name": "default", "tracks": [track, track]}
    return {
        "type": "set_animation",
        "animations": [{"path": "/drake/a", "clip": clip}],
        "options": {"play": True},
    }


class TestAnimationFrameCount:
    def test_counts_distinct_frames_of_embedded_animation(self) -> None:
        html = _command_html({"type": "set_property", "path": "/x"}, _animation(9))
        assert animation_frame_count(html) == 9

    def test_rejects_html_without_animation(self) -> None:
        html = _command_html({"type": "set_property", "path": "/x"})
        with pytest.raises(ValueError, match="no Meshcat animation"):
            animation_frame_count(html)

    def test_rejects_empty_html(self) -> None:
        with pytest.raises(ValueError, match="non-empty"):
            animation_frame_count("")


class TestRecordRolloutPreconditions:
    @pytest.mark.parametrize("duration", [0.0, -1.0, float("nan"), float("inf")])
    def test_rejects_non_positive_or_non_finite_duration(
        self, duration: float, tmp_path: Path
    ) -> None:
        with pytest.raises(ValueError, match="duration"):
            record_rollout(object(), object(), tmp_path / "a.html", duration=duration)

    @pytest.mark.parametrize("fps", [0.0, -30.0, float("nan")])
    def test_rejects_non_positive_frame_rate(self, fps: float, tmp_path: Path) -> None:
        with pytest.raises(ValueError, match="frames_per_second"):
            record_rollout(
                object(),
                object(),
                tmp_path / "a.html",
                duration=0.1,
                frames_per_second=fps,
            )

    def test_rejects_missing_output_directory(self, tmp_path: Path) -> None:
        with pytest.raises(ValueError, match="directory"):
            record_rollout(
                object(), object(), tmp_path / "missing" / "a.html", duration=0.1
            )


@pytest.fixture
def engine(monkeypatch: pytest.MonkeyPatch) -> Mock:
    """Supply the recording interfaces without starting a simulator or server."""
    engine = Mock()
    engine.geometry.MeshcatVisualizer.AddToBuilder.return_value = engine.visualizer
    engine.analysis.Simulator.return_value = engine.simulator
    monkeypatch.setitem(sys.modules, "pydrake.geometry", engine.geometry)
    monkeypatch.setitem(sys.modules, "pydrake.systems.analysis", engine.analysis)
    return engine


@pytest.mark.parametrize(
    "html",
    [
        "",
        "<html/>",
        _command_html(_animation(0)),
        _command_html({"type": "set_animation", "animations": [{}]}),
    ],
    ids=["empty", "no-animation", "no-frames", "malformed"],
)
def test_failed_export_preserves_recording(
    engine: Mock, tmp_path: Path, html: str
) -> None:
    """A failed recording must leave a previous export intact."""
    output = tmp_path / "recording.html"
    output.write_text("previous recording", encoding="utf-8")
    engine.meshcat.StaticHtml.return_value = html
    with pytest.raises(AssertionError, match="recording"):
        record_rollout(
            engine.builder, object(), output, duration=1, meshcat=engine.meshcat
        )
    assert output.read_text(encoding="utf-8") == "previous recording"


def test_failed_simulation_stops_without_publishing(
    engine: Mock, tmp_path: Path
) -> None:
    """Release the recorder even when simulation aborts."""
    output = tmp_path / "recording.html"
    engine.simulator.AdvanceTo.side_effect = RuntimeError("simulation aborted")
    with pytest.raises(RuntimeError, match="simulation aborted"):
        record_rollout(
            engine.builder, object(), output, duration=1, meshcat=engine.meshcat
        )
    assert engine.visualizer.method_calls == [
        call.StartRecording(set_transforms_while_recording=False),
        call.StopRecording(),
    ]
    engine.meshcat.StaticHtml.assert_not_called()
    assert not output.exists()


def test_directory_rejected_before_build(engine: Mock, tmp_path: Path) -> None:
    """An unusable destination must not consume a one-shot builder."""
    with pytest.raises(ValueError, match="directory"):
        record_rollout(
            engine.builder, object(), tmp_path, duration=1, meshcat=engine.meshcat
        )
    engine.builder.Build.assert_not_called()


def test_successful_export_replaces_recording(engine: Mock, tmp_path: Path) -> None:
    """A valid page is published, counted and saved after initialization."""
    output = tmp_path / "recording.html"
    output.write_text("previous recording", encoding="utf-8")
    html = _command_html(_animation(3), _animation(5))
    engine.meshcat.StaticHtml.return_value = html
    result = record_rollout(
        engine.builder,
        object(),
        output,
        duration=1,
        frames_per_second=4,
        meshcat=engine.meshcat,
        initialize=engine.initialize,
    )
    engine.initialize.assert_called_once_with(
        engine.simulator.get_system.return_value,
        engine.simulator.get_mutable_context.return_value,
    )
    assert engine.visualizer.method_calls == [
        call.StartRecording(set_transforms_while_recording=False),
        call.StopRecording(),
        call.PublishRecording(),
    ]
    assert result.frame_count == 5
    assert output.read_text(encoding="utf-8") == html


@pytest.mark.parametrize(
    "key", [{}, {"time": []}, {"time": float("nan")}, {"time": True}]
)
def test_invalid_frame_key_raises_value_error(key: dict[str, Any]) -> None:
    """Missing and nonnumeric frame times are malformed animation payloads."""
    command = _animation(1)
    command["animations"][0]["clip"]["tracks"][0]["keys"] = [key]
    with pytest.raises(ValueError, match="animation"):
        animation_frame_count(_command_html(command))


@pytest.mark.parametrize(
    "encoded",
    [b"\xc4\x02ab", b"\xc7\x02\x01ab", b"\xd5\x01ab"],
    ids=["binary", "extension", "fixed-extension"],
)
def test_binary_metadata_does_not_shift_frame_keys(encoded: bytes) -> None:
    """Binary metadata must be consumed before reading the next map entry."""
    animation = _pack(_animation(3))
    payload = b"\x84" + _pack("metadata") + encoded + animation[1:]
    unrelated = _command_html({"type": "set_property", "value": "set_animation"})
    assert animation_frame_count(unrelated + _payload_url(payload)) == 3


@pytest.mark.parametrize(
    "payload",
    [
        _pack(_animation(1))[:-1],
        b"\xc1" + _pack("set_animation"),
        b"\x81\x90" + _pack("set_animation"),
        _pack(_animation(1)) + b"\xc0",
    ],
    ids=["truncated", "unsupported-tag", "array-map-key", "trailing-data"],
)
def test_malformed_binary_animation_raises_value_error(payload: bytes) -> None:
    """A binary command must decode to exactly one complete object."""
    with pytest.raises(ValueError):
        animation_frame_count(_payload_url(payload))


def test_empty_disk_write_fails_postcondition(
    engine: Mock, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Do not report an empty artifact as a successful export."""
    output = tmp_path / "recording.html"
    output.touch()
    engine.meshcat.StaticHtml.return_value = _command_html(_animation(1))
    monkeypatch.setattr(Path, "write_text", Mock(return_value=0))
    with pytest.raises(AssertionError, match="empty rollout recording"):
        record_rollout(
            engine.builder, object(), output, duration=1, meshcat=engine.meshcat
        )
