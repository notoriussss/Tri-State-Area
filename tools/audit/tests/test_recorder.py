"""Checks portable capture configuration without opening cameras or networks."""

import io
import json
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

from tools.audit import streams
from tools.audit.recorder import CaptureConfig
from tools.audit.streams import jpeg_frames


def test_should_reject_unconfigured_sources_when_loading(tmp_path: Path) -> None:
    """Rejects unavailable required sources instead of claiming coverage."""
    path = tmp_path / "settings.json"
    path.write_text(json.dumps({"robot": "ferb", "sources": {"Cenital": None}}))
    with pytest.raises(ValueError, match="required"):
        CaptureConfig.load(path)


def test_should_resolve_relative_output_when_loading(tmp_path: Path) -> None:
    """Keeps capture output portable relative to its configuration."""
    path = tmp_path / "settings.json"
    path.write_text(
        json.dumps(
            {
                "robot": "ferb",
                "output_dir": "captures",
                "ros_url": "http://127.0.0.1:19093",
                "sources": {
                    "Cenital": {"url": "http://127.0.0.1:8092/stream/raw.mjpg", "video": True}
                },
                "required_sources": ["Cenital", "ROS"],
            }
        )
    )
    config = CaptureConfig.load(path)
    assert config.output_dir == tmp_path / "captures"
    assert config.duration_s > 0


def test_should_reject_credentials_when_loading(tmp_path: Path) -> None:
    """Prevents credentials from entering capture manifests."""
    path = tmp_path / "settings.json"
    path.write_text(
        json.dumps(
            {
                "robot": "ferb",
                "sources": {"Cenital": {"url": "http://user:secret@host/", "video": True}},
                "required_sources": ["Cenital"],
            }
        )
    )
    with pytest.raises(ValueError, match="credentials"):
        CaptureConfig.load(path)


def test_should_strip_control_tokens_when_recording_telemetry(tmp_path, monkeypatch) -> None:
    """Keeps runtime control capabilities out of persisted panel snapshots."""
    calls = iter((True, False))
    recording = SimpleNamespace(
        folder=tmp_path,
        alive=lambda: next(calls),
        stop=threading.Event(),
        good=lambda name: None,
        error=lambda name, error: None,
        emit=lambda stream, **data: stream.write(json.dumps(data) + "\n"),
    )
    monkeypatch.setattr(
        streams,
        "upstream",
        lambda url: io.StringIO(
            json.dumps({"robot_name": "ferb", "control_token": "do-not-persist"})
        ),
    )
    streams.record_telemetry(recording, "ferb", "http://fixture/api/status")
    saved = (tmp_path / "ferb.jsonl").read_text()
    assert "control_token" not in saved
    assert "do-not-persist" not in saved
    assert json.loads(saved)["data"]["robot_name"] == "ferb"


def test_should_extract_complete_images_when_stream_chunks_split_markers() -> None:
    """Retains complete JPEG boundaries without recording transport headers."""
    chunks = iter([b"header\xff", b"\xd8one\xff\xd9trailer\xff\xd8two", b"\xff\xd9"])
    assert list(jpeg_frames(chunks)) == [b"\xff\xd8one\xff\xd9", b"\xff\xd8two\xff\xd9"]
