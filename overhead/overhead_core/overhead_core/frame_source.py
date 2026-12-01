"""Frame source abstraction for live camera capture, HTTP frames, and static test images."""

import http.client
import logging
import threading
import time
import urllib.error
import urllib.parse
from http import HTTPStatus
from pathlib import Path
from typing import Protocol, runtime_checkable

import cv2
import numpy as np

from overhead_core.constants import (
    DEFAULT_CAMERA_INDEX,
    DEFAULT_CAPTURE_HEIGHT_PX,
    DEFAULT_CAPTURE_WIDTH_PX,
    HTTP_CONNECTION_KEEP_ALIVE,
    HTTP_ERROR_KEY_PREFIX,
    HTTP_FIRST_FRAME_WAIT_S,
    HTTP_FRAME_DECODE_ERROR_KEY,
    HTTP_FRAME_EMPTY_ERROR_KEY,
    HTTP_FRAME_MAX_AGE_S,
    HTTP_FRAME_TIMEOUT_S,
    HTTP_GET_METHOD,
    HTTP_HEADER_CONNECTION,
    HTTP_POLL_PERIOD_S,
    HTTP_RECONNECT_S,
    HTTP_URL_PREFIXES,
    HTTPS_URL_PREFIX,
    IO_ERROR_KEY_PREFIX,
    LOG_HTTP_FRAME_DECODE_FAILED_FMT,
    LOG_HTTP_FRAME_EMPTY_FMT,
    LOG_HTTP_FRAME_FETCH_FAILED_FMT,
    LOG_HTTP_FRAME_RECOVERED_FMT,
    THREAD_JOIN_TIMEOUT_S,
    URL_ERROR_KEY_PREFIX,
)

LOGGER = logging.getLogger(__name__)


@runtime_checkable
class FrameSource(Protocol):
    """Protocol for camera, HTTP, or static image frame providers."""

    def is_open(self) -> bool:
        """Returns whether the frame source is currently ready to produce frames."""
        ...

    def read(self) -> np.ndarray | None:
        """Reads the next BGR frame, or returns None when unavailable."""
        ...

    def reopen(self) -> bool:
        """Reinitializes the underlying frame source and reports open status."""
        ...


class CameraFrameSource:
    """Frame source backed by an OpenCV VideoCapture device."""

    def __init__(
        self,
        camera_index: int = DEFAULT_CAMERA_INDEX,
        *,
        width_px: int = DEFAULT_CAPTURE_WIDTH_PX,
        height_px: int = DEFAULT_CAPTURE_HEIGHT_PX,
    ) -> None:
        """Initializes and opens the camera capture device.

        Args:
            camera_index: OS camera index passed to cv2.VideoCapture.
            width_px: Requested capture width in pixels.
            height_px: Requested capture height in pixels.
        """
        self._camera_index = camera_index
        self._width_px = width_px
        self._height_px = height_px
        self._capture: cv2.VideoCapture | None = None
        self._open()

    def _open(self) -> bool:
        """Opens cv2.VideoCapture and requests the configured resolution."""
        capture = cv2.VideoCapture(self._camera_index)
        capture.set(
            cv2.CAP_PROP_FRAME_WIDTH,
            self._width_px,
        )
        capture.set(
            cv2.CAP_PROP_FRAME_HEIGHT,
            self._height_px,
        )
        self._capture = capture
        return bool(capture.isOpened())

    def is_open(self) -> bool:
        """Returns True when the underlying VideoCapture device is open."""
        return self._capture is not None and bool(self._capture.isOpened())

    def read(self) -> np.ndarray | None:
        """Reads one BGR frame from the camera, or None if capture fails."""
        if self._capture is None or not self._capture.isOpened():
            return None

        ok, frame = self._capture.read()
        if not ok or frame is None:
            return None

        return frame

    def reopen(self) -> bool:
        """Releases any existing capture handle and attempts to reopen the camera."""
        self.release()
        return self._open()

    def release(self) -> None:
        """Releases the underlying VideoCapture handle if currently allocated."""
        if self._capture is not None:
            self._capture.release()
            self._capture = None


class StillImageFrameSource:
    """Frame source that loads a still image file once and returns copies."""

    def __init__(
        self,
        path: str | Path,
    ) -> None:
        """Loads the image file from disk using Unicode-safe byte reading.

        Args:
            path: Filesystem path to an image file.
        """
        self._path = Path(path)
        self._frame: np.ndarray | None = self._load_image(self._path)

    @staticmethod
    def _load_image(path: Path) -> np.ndarray | None:
        """Reads and decodes a color image file, returning None on failure."""
        try:
            if not path.is_file():
                return None
            raw_bytes = np.fromfile(
                str(path),
                dtype=np.uint8,
            )
        except OSError:
            return None

        if raw_bytes.size == 0:
            return None

        try:
            return cv2.imdecode(
                raw_bytes,
                cv2.IMREAD_COLOR,
            )
        except cv2.error:
            return None

    def is_open(self) -> bool:
        """Returns True when the image file was decoded successfully."""
        return self._frame is not None

    def read(self) -> np.ndarray | None:
        """Returns a fresh copy of the loaded BGR image, or None if invalid."""
        if self._frame is None:
            return None

        return self._frame.copy()

    def reopen(self) -> bool:
        """Reloads the image file from disk and returns whether it decoded."""
        self._frame = self._load_image(self._path)
        return self.is_open()


def _describe_fetch_error(exc: Exception) -> tuple[str, str]:
    """Returns a stable deduplication key and summary text for an HTTP fetch error."""
    if isinstance(exc, urllib.error.HTTPError):
        return (
            f"{HTTP_ERROR_KEY_PREFIX}:{exc.code}",
            f"HTTP {exc.code} {exc.reason}",
        )
    if isinstance(exc, urllib.error.URLError):
        reason_name = type(exc.reason).__name__
        return (
            f"{URL_ERROR_KEY_PREFIX}:{reason_name}:{exc.reason}",
            str(exc.reason),
        )
    return (
        f"{IO_ERROR_KEY_PREFIX}:{type(exc).__name__}:{exc}",
        str(exc),
    )


class HttpFrameSource:
    """Frame source that asynchronously polls JPEG frames over a persistent HTTP connection."""

    def __init__(
        self,
        url: str,
        *,
        timeout_s: float = HTTP_FRAME_TIMEOUT_S,
        poll_period_s: float = HTTP_POLL_PERIOD_S,
        frame_max_age_s: float = HTTP_FRAME_MAX_AGE_S,
        reconnect_s: float = HTTP_RECONNECT_S,
        first_frame_wait_s: float = HTTP_FIRST_FRAME_WAIT_S,
    ) -> None:
        """Initializes the asynchronous HTTP frame source and starts its polling thread.

        Args:
            url: Full HTTP(S) URL serving a JPEG image on GET.
            timeout_s: Socket timeout in seconds for each HTTP request.
            poll_period_s: Delay in seconds between successful frame polls.
            frame_max_age_s: Maximum age in seconds for a cached frame to remain valid.
            reconnect_s: Backoff delay in seconds before reconnecting after an error.
            first_frame_wait_s: Initial grace window in seconds while awaiting first frame.
        """
        self._url = url
        parsed = urllib.parse.urlsplit(url)
        self._host = parsed.hostname or ""
        self._port = parsed.port
        path = parsed.path or "/"
        self._request_path = f"{path}?{parsed.query}" if parsed.query else path

        self._timeout_s = timeout_s
        self._poll_period_s = poll_period_s
        self._frame_max_age_s = frame_max_age_s
        self._reconnect_s = reconnect_s
        self._first_frame_wait_s = first_frame_wait_s

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._is_released = False
        self._latest_frame: np.ndarray | None = None
        self._latest_arrival_s: float | None = None
        self._has_unread_frame = False
        self._connect_start_s = time.monotonic()
        self._last_error_key: str | None = None
        self._start_worker()

    def _start_worker(self) -> None:
        """Starts the background polling thread if not already running."""
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._connect_start_s = time.monotonic()
        self._thread = threading.Thread(
            target=self._poll_loop,
            name=f"http-frame-{self._host}",
            daemon=True,
        )
        self._thread.start()

    def _make_connection(self) -> http.client.HTTPConnection:
        """Creates a new HTTP or HTTPS client connection."""
        if self._url.lower().startswith(HTTPS_URL_PREFIX):
            return http.client.HTTPSConnection(
                self._host,
                port=self._port,
                timeout=self._timeout_s,
            )
        return http.client.HTTPConnection(
            self._host,
            port=self._port,
            timeout=self._timeout_s,
        )

    def _log_error_once(
        self,
        error_key: str,
        *,
        log_fmt: str,
        detail: str | None = None,
    ) -> None:
        """Logs a warning once per distinct error key until a frame succeeds."""
        if self._last_error_key == error_key:
            return
        self._last_error_key = error_key
        if detail is None:
            LOGGER.warning(
                log_fmt,
                self._url,
            )
            return
        LOGGER.warning(
            log_fmt,
            self._url,
            detail,
        )

    def _decode_payload(self, payload: bytes) -> np.ndarray | None:
        """Decodes raw JPEG bytes into a BGR image and logs recovery after failures."""
        raw_bytes = np.frombuffer(
            payload,
            dtype=np.uint8,
        )
        try:
            frame = cv2.imdecode(
                raw_bytes,
                cv2.IMREAD_COLOR,
            )
        except cv2.error:
            frame = None

        if frame is None or frame.size == 0:
            self._log_error_once(
                HTTP_FRAME_DECODE_ERROR_KEY,
                log_fmt=LOG_HTTP_FRAME_DECODE_FAILED_FMT,
            )
            return None

        if self._last_error_key is not None:
            LOGGER.info(
                LOG_HTTP_FRAME_RECOVERED_FMT,
                self._url,
            )
            self._last_error_key = None

        return frame

    def _fetch_once(
        self,
        conn: http.client.HTTPConnection,
    ) -> np.ndarray | None:
        """Performs one GET request on an existing connection and decodes the JPEG."""
        conn.request(
            HTTP_GET_METHOD,
            self._request_path,
            headers={HTTP_HEADER_CONNECTION: HTTP_CONNECTION_KEEP_ALIVE},
        )
        response = conn.getresponse()
        payload = response.read()
        if response.status != HTTPStatus.OK:
            self._log_error_once(
                f"{HTTP_ERROR_KEY_PREFIX}:{response.status}",
                log_fmt=LOG_HTTP_FRAME_FETCH_FAILED_FMT,
                detail=f"HTTP {response.status} {response.reason}",
            )
            return None

        if not payload:
            self._log_error_once(
                HTTP_FRAME_EMPTY_ERROR_KEY,
                log_fmt=LOG_HTTP_FRAME_EMPTY_FMT,
            )
            return None

        return self._decode_payload(payload)

    def _poll_loop(self) -> None:
        """Continuously polls frames on a persistent connection until stopped."""
        conn: http.client.HTTPConnection | None = None
        try:
            while not self._stop_event.is_set():
                if conn is None:
                    conn = self._make_connection()
                try:
                    frame = self._fetch_once(conn)
                except (
                    http.client.HTTPException,
                    OSError,
                    ValueError,
                ) as exc:
                    error_key, detail = _describe_fetch_error(exc)
                    self._log_error_once(
                        error_key,
                        log_fmt=LOG_HTTP_FRAME_FETCH_FAILED_FMT,
                        detail=detail,
                    )
                    frame = None

                if frame is None:
                    conn.close()
                    conn = None
                    self._stop_event.wait(self._reconnect_s)
                    continue

                with self._lock:
                    self._latest_frame = frame
                    self._latest_arrival_s = time.monotonic()
                    self._has_unread_frame = True

                self._stop_event.wait(self._poll_period_s)
        finally:
            if conn is not None:
                conn.close()

    def is_open(self) -> bool:
        """Returns True while a fresh frame exists or during the initial connect window."""
        with self._lock:
            if self._is_released:
                return False
            now_s = time.monotonic()
            if self._latest_arrival_s is not None:
                return (now_s - self._latest_arrival_s) <= self._frame_max_age_s
            return (now_s - self._connect_start_s) < self._first_frame_wait_s

    def read(self) -> np.ndarray | None:
        """Returns the latest unread BGR frame without blocking, or None if stale/empty."""
        with self._lock:
            if self._is_released or not self._has_unread_frame or self._latest_frame is None:
                return None
            age_s = time.monotonic() - (self._latest_arrival_s or 0.0)
            if age_s > self._frame_max_age_s:
                return None
            self._has_unread_frame = False
            return self._latest_frame

    def reopen(self) -> bool:
        """Clears released state, restarts the worker thread if dead, and reports status."""
        with self._lock:
            self._is_released = False
        self._start_worker()
        return self.is_open()

    def close(self) -> None:
        """Stops the background polling thread and waits up to THREAD_JOIN_TIMEOUT_S."""
        with self._lock:
            self._is_released = True
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=THREAD_JOIN_TIMEOUT_S)
            self._thread = None

    def release(self) -> None:
        """Closes the HTTP frame source until reopen is called."""
        self.close()


def make_frame_source(
    video_source: str,
    *,
    camera_index: int = DEFAULT_CAMERA_INDEX,
    width_px: int = DEFAULT_CAPTURE_WIDTH_PX,
    height_px: int = DEFAULT_CAPTURE_HEIGHT_PX,
) -> FrameSource:
    """Constructs a frame source from an HTTP(S) URL, still image path, or live camera.

    Args:
        video_source: HTTP(S) frame URL, still image file path, or empty string for live camera.
        camera_index: OS camera index used when video_source is empty.
        width_px: Requested camera capture width in pixels.
        height_px: Requested camera capture height in pixels.

    Returns:
        Configured FrameSource instance.
    """
    cleaned_source = video_source.strip()
    if cleaned_source.lower().startswith(HTTP_URL_PREFIXES):
        return HttpFrameSource(cleaned_source)
    if cleaned_source:
        return StillImageFrameSource(video_source)

    return CameraFrameSource(
        camera_index,
        width_px=width_px,
        height_px=height_px,
    )
