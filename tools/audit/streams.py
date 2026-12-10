"""Reads MJPEG and HTTP telemetry without robot command support."""

import json
import urllib.request
from collections.abc import Iterator
from typing import Any, BinaryIO

from .constants import (
    CHUNK_BYTES,
    HTTP_TIMEOUT_S,
    JPEG_END,
    JPEG_START,
    MAX_JPEG_BUFFER_BYTES,
    MAX_VIDEO_BYTES,
    POLL_INTERVAL_S,
    STREAM_RETRY_S,
)


def upstream(url: str, timeout: float = HTTP_TIMEOUT_S) -> Any:
    """Opens only a GET request without inheriting environment proxies."""
    return urllib.request.build_opener(urllib.request.ProxyHandler({})).open(url, timeout=timeout)


def jpeg_frames(chunks: Iterator[bytes]) -> Iterator[bytes]:
    """Extracts complete JPEG images from arbitrary MJPEG transport chunks."""
    buffer = b""
    for chunk in chunks:
        buffer += chunk
        while True:
            start = buffer.find(JPEG_START)
            end = buffer.find(JPEG_END, start + len(JPEG_START)) if start >= 0 else -1
            if end < 0:
                if len(buffer) > MAX_JPEG_BUFFER_BYTES:
                    buffer = buffer[-len(JPEG_START) :]
                break
            yield buffer[start : end + len(JPEG_END)]
            buffer = buffer[end + len(JPEG_END) :]


def _chunks(response: Any, recording: Any) -> Iterator[bytes]:
    while recording.alive():
        chunk = response.read1(CHUNK_BYTES)
        if not chunk:
            raise OSError("MJPEG stream closed")
        yield chunk


def _write_video(recording: Any, name: str, *, url: str, log: Any, video: BinaryIO) -> None:
    with upstream(url) as response:
        for frame in jpeg_frames(_chunks(response, recording)):
            offset = video.tell()
            if offset + len(frame) > MAX_VIDEO_BYTES:
                recording.stop.set()
                raise OSError("Per-video byte limit reached")
            video.write(frame)
            video.flush()
            recording.emit(log, n=len(frame), offset=offset)
            recording.good(name)


def record_video(recording: Any, name: str, url: str) -> None:
    """Stores camera MJPEG frames with byte offsets and laptop receipt times."""
    with (
        (recording.folder / f"{name}-frames.jsonl").open("w", encoding="utf-8") as log,
        (recording.folder / f"{name}.mjpg").open("wb") as video,
    ):
        while recording.alive():
            try:
                _write_video(recording, name, url=url, log=log, video=video)
            except (OSError, ValueError) as error:
                recording.emit(log, error=str(error))
                recording.error(name, error)
                recording.stop.wait(STREAM_RETRY_S)


def record_telemetry(recording: Any, name: str, url: str) -> None:
    """Stores HTTP status snapshots without claiming every publication is captured."""
    with (recording.folder / f"{name}.jsonl").open("w", encoding="utf-8") as log:
        while recording.alive():
            try:
                with upstream(url) as response:
                    data = json.load(response)
                if not isinstance(data, dict):
                    raise ValueError("Status response must be an object")
                # Web control tokens must not leak into shared audit artifacts.
                data.pop("control_token", None)
                recording.emit(log, data=data)
                recording.good(name)
            except (OSError, ValueError) as error:
                recording.emit(log, error=str(error))
                recording.error(name, error)
            recording.stop.wait(POLL_INTERVAL_S)
