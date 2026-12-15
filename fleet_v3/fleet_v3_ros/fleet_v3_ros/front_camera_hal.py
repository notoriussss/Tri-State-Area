"""Thin HAL background capture adapter for the robot's onboard front camera."""

import logging
import threading
import time

from fleet_v3_core.constants import CAMERA_TIMEOUT_S, CubeColor
from fleet_v3_core.front_camera import (
    FrontCameraConfig,
    FrontCubeDetection,
    detect_front_cube_hsv,
)

LOGGER = logging.getLogger(__name__)
FRONT_CAMERA_WIDTH_PX: int = 320
FRONT_CAMERA_HEIGHT_PX: int = 240
FRONT_CAMERA_PERIOD_S: float = 0.05


class FrontCameraHal:
    """Captures onboard frames via picamera2 or V4L2 and caches FrontCubeDetection."""

    def __init__(
        self,
        *,
        enabled: bool,
        device_index: int,
        target_color: CubeColor,
        config: FrontCameraConfig | None = None,
    ) -> None:
        self._enabled = enabled
        self._device_index = device_index
        self._target_color = target_color
        self._config = config or FrontCameraConfig()
        self._lock = threading.Lock()
        self._latest: FrontCubeDetection | None = None
        self._latest_s: float = -1.0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        if enabled:
            self._thread = threading.Thread(
                target=self._run,
                name="front_camera_hal",
                daemon=True,
            )
            self._thread.start()

    def latest_detection(self, now_s: float) -> FrontCubeDetection | None:
        """Returns the latest fresh FrontCubeDetection, or None if unavailable/stale."""
        if not self._enabled:
            return None
        with self._lock:
            if self._latest is None or (now_s - self._latest_s) > CAMERA_TIMEOUT_S:
                return None
            return self._latest

    def close(self) -> None:
        """Stops the background capture thread."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=0.5)

    def _run(self) -> None:
        try:
            import cv2
        except ImportError:
            LOGGER.warning("OpenCV unavailable; onboard front camera disabled.")
            return

        picam = self._try_open_picamera2()
        cap = None if picam is not None else self._try_open_v4l2(cv2)
        if picam is None and cap is None:
            LOGGER.warning("No onboard front camera available; falling back to overhead only.")
            return

        try:
            while not self._stop.is_set():
                frame_bgr = self._read_frame(picam, cap)
                if frame_bgr is not None:
                    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
                    det = detect_front_cube_hsv(
                        hsv,
                        target_color=self._target_color,
                        config=self._config,
                    )
                    with self._lock:
                        self._latest = det
                        self._latest_s = time.monotonic()
                time.sleep(FRONT_CAMERA_PERIOD_S)
        finally:
            if picam is not None:
                try:
                    picam.stop()
                    picam.close()
                except Exception:
                    pass
            if cap is not None:
                cap.release()

    def _try_open_picamera2(self):
        try:
            from picamera2 import Picamera2

            cam = Picamera2()
            cfg = cam.create_preview_configuration(
                main={"size": (FRONT_CAMERA_WIDTH_PX, FRONT_CAMERA_HEIGHT_PX), "format": "RGB888"}
            )
            cam.configure(cfg)
            cam.start()
            LOGGER.info("FrontCameraHal opened CSI camera via picamera2.")
            return cam
        except Exception as exc:
            LOGGER.info("picamera2 unavailable (%s); trying V4L2.", exc)
            return None

    def _try_open_v4l2(self, cv2):
        cap = cv2.VideoCapture(self._device_index, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            return None
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRONT_CAMERA_WIDTH_PX)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRONT_CAMERA_HEIGHT_PX)
        ok, _ = cap.read()
        if not ok:
            cap.release()
            return None
        LOGGER.info("FrontCameraHal opened V4L2 device %d.", self._device_index)
        return cap

    def _read_frame(self, picam, cap):
        if picam is not None:
            try:
                return picam.capture_array()
            except Exception:
                return None
        ok, frame = cap.read()
        return frame if ok else None
