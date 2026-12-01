"""Unit tests for asynchronous HttpFrameSource and HTTP(S) dispatch."""

import logging
import threading
import time
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass, field
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from overhead_core.camera_session import CameraSession
from overhead_core.constants import (
    CAMERA_RETRY_S,
    CONTENT_TYPE_JPEG,
    LOG_CAMERA_OPEN_RETRY,
)
from overhead_core.frame_source import (
    FrameSource,
    HttpFrameSource,
    StillImageFrameSource,
    make_frame_source,
)
from overhead_core.state_machine import OverheadEvent

FIXTURE_PATH: Path = (
    Path(__file__).resolve().parent / "fixtures" / "arena_two_robots_2026-11-24.jpg"
)
EXPECTED_FRAME_SHAPE: tuple[int, int, int] = (720, 1280, 3)


@dataclass
class _ServerBehavior:
    """Mutable behavior controller for the local HTTP test server."""

    payload: bytes
    mode: str = "ok"
    timeout_delay_s: float = 0.25
    accepted_connections: int = 0
    request_count: int = 0
    stop_event: threading.Event = field(default_factory=threading.Event)
    lock: threading.Lock = field(default_factory=threading.Lock)

    def set_mode(self, mode: str) -> None:
        with self.lock:
            self.mode = mode

    def get_mode(self) -> str:
        with self.lock:
            return self.mode


class _TestFrameServer(ThreadingHTTPServer):
    """ThreadingHTTPServer carrying test frame payload, counters, and failure mode."""

    daemon_threads = True
    allow_reuse_address = True

    def __init__(
        self,
        behavior: _ServerBehavior,
    ) -> None:
        self.behavior = behavior
        super().__init__(
            ("127.0.0.1", 0),
            _TestFrameHandler,
        )

    def get_request(self) -> tuple[Any, Any]:
        conn, addr = super().get_request()
        with self.behavior.lock:
            self.behavior.accepted_connections += 1
        return conn, addr


class _TestFrameHandler(BaseHTTPRequestHandler):
    """HTTP/1.1 handler serving JPEG bytes, 503, garbage, or delayed timeout."""

    protocol_version = "HTTP/1.1"
    server: _TestFrameServer

    def log_message(
        self,
        fmt: str,
        *args: object,
    ) -> None:
        return

    def do_GET(self) -> None:  # noqa: N802
        behavior = self.server.behavior
        with behavior.lock:
            behavior.request_count += 1
            mode = behavior.mode
            delay_s = behavior.timeout_delay_s

        if mode == "503":
            self.send_error(
                HTTPStatus.SERVICE_UNAVAILABLE,
                "No frame captured yet",
            )
            return

        if mode == "timeout":
            behavior.stop_event.wait(delay_s)
            return

        body = behavior.payload if mode == "ok" else b"not-a-valid-jpeg-payload"
        try:
            self.send_response(HTTPStatus.OK)
            self.send_header(
                "Content-Type",
                CONTENT_TYPE_JPEG,
            )
            self.send_header(
                "Content-Length",
                str(len(body)),
            )
            self.end_headers()
            self.wfile.write(body)
        except OSError:
            return


@contextmanager
def _running_frame_server(
    initial_mode: str = "ok",
) -> Iterator[tuple[str, _ServerBehavior]]:
    """Starts a local HTTP/1.1 server on 127.0.0.1 port 0 serving the arena fixture."""
    behavior = _ServerBehavior(
        payload=FIXTURE_PATH.read_bytes(),
        mode=initial_mode,
    )
    server = _TestFrameServer(behavior)
    thread = threading.Thread(
        target=server.serve_forever,
        daemon=True,
    )
    thread.start()
    try:
        port = server.server_address[1]
        yield f"http://127.0.0.1:{port}/frame.jpg", behavior
    finally:
        behavior.stop_event.set()
        server.shutdown()
        server.server_close()
        thread.join(timeout=2.0)


def _wait_until(
    predicate: Callable[[], bool],
    *,
    timeout_s: float = 1.5,
) -> bool:
    """Polls predicate until True or timeout_s elapses."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return False


def _wait_for_frame(
    source: HttpFrameSource,
    *,
    timeout_s: float = 1.5,
) -> np.ndarray | None:
    """Polls source.read() until a frame arrives or timeout_s elapses."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        frame = source.read()
        if frame is not None:
            return frame
        time.sleep(0.01)
    return None


def test_should_decode_fixture_frame_with_expected_shape_when_http_server_serves_jpeg() -> None:
    with _running_frame_server("ok") as (url, _behavior):
        source = HttpFrameSource(url)
        try:
            frame = _wait_for_frame(source)
            is_open = source.is_open()
        finally:
            source.close()

    assert isinstance(source, FrameSource)
    assert is_open is True
    assert frame is not None
    assert isinstance(frame, np.ndarray)
    assert frame.shape == EXPECTED_FRAME_SHAPE


class _ListHandler(logging.Handler):
    """Collects log records without relying on the pytest logging plugin."""

    def __init__(self) -> None:
        super().__init__(level=logging.WARNING)
        self.records: list[logging.LogRecord] = []

    def emit(self, record: logging.LogRecord) -> None:
        self.records.append(record)


@pytest.fixture
def frame_source_logs() -> Iterator[_ListHandler]:
    """Attaches a collecting handler to the frame source logger.

    The ROS container runs pytest with root handlers removed, so caplog stays empty there.
    """
    logger = logging.getLogger("overhead_core.frame_source")
    handler = _ListHandler()
    previous_level = logger.level
    logger.addHandler(handler)
    logger.setLevel(logging.WARNING)
    yield handler
    logger.removeHandler(handler)
    logger.setLevel(previous_level)


def test_should_return_none_and_log_once_per_distinct_error_when_http_fails(
    frame_source_logs: _ListHandler,
) -> None:
    with _running_frame_server("503") as (url, behavior):
        source = HttpFrameSource(
            url,
            timeout_s=0.05,
            reconnect_s=0.02,
            first_frame_wait_s=0.05,
        )
        try:
            assert _wait_until(lambda: len(frame_source_logs.records) >= 1 and not source.is_open())
            initial_open = source.is_open()
            first_503 = source.read()
            second_503 = source.read()

            behavior.set_mode("garbage")
            assert _wait_until(lambda: len(frame_source_logs.records) >= 2)
            first_garbage = source.read()
            second_garbage = source.read()

            behavior.set_mode("timeout")
            assert _wait_until(lambda: len(frame_source_logs.records) >= 3)
            timeout_frame = source.read()
            final_open = source.is_open()
        finally:
            source.close()

    assert initial_open is False
    assert first_503 is None
    assert second_503 is None
    assert first_garbage is None
    assert second_garbage is None
    assert timeout_frame is None
    assert final_open is False
    assert len(frame_source_logs.records) == 3


def test_should_recover_when_http_server_starts_answering_again(
    frame_source_logs: _ListHandler,
) -> None:
    with _running_frame_server("503") as (url, behavior):
        source = HttpFrameSource(
            url,
            poll_period_s=0.01,
            frame_max_age_s=0.1,
            reconnect_s=0.02,
            first_frame_wait_s=0.05,
        )
        try:
            assert _wait_until(lambda: not source.is_open())
            assert source.read() is None

            behavior.set_mode("ok")
            recovered_frame = _wait_for_frame(source)
            assert source.is_open() is True
            assert recovered_frame is not None
            assert recovered_frame.shape == EXPECTED_FRAME_SHAPE

            behavior.set_mode("503")
            assert _wait_until(lambda: not source.is_open())
            assert source.read() is None

            behavior.set_mode("ok")
            after_reopen_frame = _wait_for_frame(source)
            reopened = source.reopen()
        finally:
            source.close()

    assert reopened is True
    assert after_reopen_frame is not None
    assert after_reopen_frame.shape == EXPECTED_FRAME_SHAPE
    assert len(frame_source_logs.records) == 2


def test_should_retry_with_camera_session_when_http_source_unavailable_then_ready() -> None:
    with _running_frame_server("503") as (url, behavior):
        source = HttpFrameSource(
            url,
            poll_period_s=0.01,
            reconnect_s=0.02,
            first_frame_wait_s=0.05,
        )
        try:
            assert _wait_until(lambda: not source.is_open())
            session = CameraSession(source)

            startup_step = session.startup(0.0)
            early_step = session.step_starting(0.5)

            behavior.set_mode("ok")
            assert _wait_until(source.is_open)
            ready_step = session.step_starting(CAMERA_RETRY_S)
        finally:
            source.close()

    assert startup_step.outcomes[0].warning_message == LOG_CAMERA_OPEN_RETRY
    assert early_step.outcomes == ()
    assert [o.event for o in ready_step.outcomes] == [
        OverheadEvent.CAMERA_OPENED,
        OverheadEvent.CORNERS_FOUND,
    ]
    assert ready_step.frame is not None
    assert ready_step.frame.shape == EXPECTED_FRAME_SHAPE
    assert session.homography is not None


def test_should_dispatch_http_https_and_still_sources_when_make_frame_source_called(
    monkeypatch,
) -> None:
    monkeypatch.setattr(
        HttpFrameSource,
        "_start_worker",
        lambda self: None,
    )

    http_source = make_frame_source("http://localhost:8082/frame.jpg")
    https_source = make_frame_source("https://localhost:8443/frame.jpg")
    still_source = make_frame_source(str(FIXTURE_PATH))

    assert isinstance(http_source, HttpFrameSource)
    assert isinstance(https_source, HttpFrameSource)
    assert isinstance(still_source, StillImageFrameSource)


def test_should_return_cached_frame_without_blocking_when_server_sleeps() -> None:
    with _running_frame_server("ok") as (url, behavior):
        source = HttpFrameSource(
            url,
            poll_period_s=0.01,
            frame_max_age_s=0.5,
            timeout_s=0.5,
        )
        try:
            assert _wait_until(lambda: behavior.request_count >= 1)
            with behavior.lock:
                behavior.timeout_delay_s = 2.0
                behavior.mode = "timeout"
            time.sleep(0.03)

            start_s = time.monotonic()
            frame = source.read()
            elapsed_s = time.monotonic() - start_s
        finally:
            source.close()

    assert elapsed_s < 0.05
    assert frame is not None
    assert frame.shape == EXPECTED_FRAME_SHAPE


def test_should_not_return_same_frame_twice_when_read_called_repeatedly() -> None:
    with _running_frame_server("ok") as (url, _behavior):
        source = HttpFrameSource(
            url,
            poll_period_s=5.0,
            frame_max_age_s=1.0,
        )
        try:
            first_frame = _wait_for_frame(source)
            second_frame = source.read()
        finally:
            source.close()

    assert first_frame is not None
    assert second_frame is None


def test_should_drop_stale_frame_and_close_when_older_than_max_age() -> None:
    with _running_frame_server("ok") as (url, behavior):
        source = HttpFrameSource(
            url,
            poll_period_s=0.01,
            frame_max_age_s=0.1,
            timeout_s=0.2,
            reconnect_s=0.2,
        )
        try:
            assert _wait_for_frame(source) is not None
            with behavior.lock:
                behavior.timeout_delay_s = 1.0
                behavior.mode = "timeout"
            time.sleep(0.15)

            stale_read = source.read()
            is_open_after_stale = source.is_open()
        finally:
            source.close()

    assert stale_read is None
    assert is_open_after_stale is False


def test_should_recover_automatically_without_reopen_when_server_resumes() -> None:
    with _running_frame_server("ok") as (url, behavior):
        source = HttpFrameSource(
            url,
            poll_period_s=0.01,
            frame_max_age_s=0.1,
            timeout_s=0.1,
            reconnect_s=0.02,
        )
        try:
            assert _wait_for_frame(source) is not None
            behavior.set_mode("503")
            assert _wait_until(lambda: not source.is_open())
            assert source.read() is None

            behavior.set_mode("ok")
            recovered_frame = _wait_for_frame(source)
            is_open_after_recovery = source.is_open()
        finally:
            source.close()

    assert recovered_frame is not None
    assert recovered_frame.shape == EXPECTED_FRAME_SHAPE
    assert is_open_after_recovery is True


def test_should_reuse_single_tcp_connection_when_polling_multiple_frames() -> None:
    with _running_frame_server("ok") as (url, behavior):
        source = HttpFrameSource(
            url,
            poll_period_s=0.01,
        )
        try:
            assert _wait_until(lambda: behavior.request_count >= 5)
            with behavior.lock:
                connections = behavior.accepted_connections
                requests = behavior.request_count
        finally:
            source.close()

    assert requests >= 5
    assert connections == 1


def test_should_stop_worker_thread_when_close_called() -> None:
    with _running_frame_server("ok") as (url, _behavior):
        source = HttpFrameSource(
            url,
            poll_period_s=0.01,
        )
        worker_thread = source._thread
        assert worker_thread is not None
        assert worker_thread in threading.enumerate()

        source.close()

        assert worker_thread not in threading.enumerate()
