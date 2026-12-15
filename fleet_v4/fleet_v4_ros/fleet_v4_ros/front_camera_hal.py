"""Thin HAL background capture adapter for the robot's onboard front camera."""

import logging
import threading
import time

from fleet_v4_core.constants import CAMERA_TIMEOUT_S, CubeColor
from fleet_v4_core.front_camera import (
    FrontCameraConfig,
    FrontCubeDetection,
    detect_front_cube_hsv,
)

LOGGER = logging.getLogger(__name__)
FRONT_CAMERA_WIDTH_PX: int = 320
FRONT_CAMERA_HEIGHT_PX: int = 240
FRONT_CAMERA_PERIOD_S: float = 0.05
FRONT_CAMERA_JPEG_QUALITY: int = 70
PERCENT_SCALE: float = 100.0
ROI_LINE_COLOR_BGR: tuple[int, int, int] = (248, 189, 56)
DETECTION_MARKER_COLOR_BGR: tuple[int, int, int] = (94, 197, 34)
ANNOTATION_THICKNESS_PX: int = 1
MIN_IMAGE_DIM_PX: int = 2
FLIP_VERTICAL_CODE: int = 0
FLIP_HORIZONTAL_CODE: int = 1
FLIP_BOTH_CODE: int = -1


class FrontCameraHal:
    """Captures onboard frames via picamera2 or V4L2 and caches FrontCubeDetection."""

    def __init__(
        self,
        *,
        enabled: bool,
        device_index: int,
        target_color: CubeColor,
        config: FrontCameraConfig | None = None,
        vflip: bool = True,
        hflip: bool = True,
    ) -> None:
        self._enabled = enabled
        self._device_index = device_index
        self._target_color = target_color
        self._config = config or FrontCameraConfig()
        self._vflip = vflip
        self._hflip = hflip
        self._lock = threading.Lock()
        self._backend_name: str = "starting" if enabled else "disabled"
        self._latest: FrontCubeDetection | None = None
        self._latest_frame = None
        self._latest_s: float = -1.0
        self._cached_jpeg_s: float = -1.0
        self._cached_jpeg: bytes | None = None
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

    def is_active(self, now_s: float) -> bool:
        """Returns True when the onboard front camera has produced a fresh frame."""
        if not self._enabled:
            return False
        with self._lock:
            is_fresh = (
                self._latest_frame is not None
                and (now_s - self._latest_s) <= CAMERA_TIMEOUT_S
            )
            return is_fresh

    def status_text(self, now_s: float) -> str:
        """Formats a concise human-readable camera and cube-detection status string."""
        if not self._enabled:
            return "disabled"
        with self._lock:
            backend = self._backend_name
            det = self._latest
            frame_s = self._latest_s
            has_frame = self._latest_frame is not None

        if not has_frame or (now_s - frame_s) > CAMERA_TIMEOUT_S:
            return backend
        if det is not None and det.is_visible:
            area_pct = det.area_ratio * PERCENT_SCALE
            return f"{backend} | cube err={det.lateral_error_norm:+.2f} area={area_pct:.1f}%"
        return f"{backend} | no cube"

    def latest_jpeg(self) -> bytes | None:
        """Returns an annotated JPEG frame from the onboard camera, or None when stale."""
        if not self._enabled:
            return None
        now_s = time.monotonic()
        with self._lock:
            frame = self._latest_frame
            frame_s = self._latest_s
            det = self._latest
            if frame is None or (now_s - frame_s) > CAMERA_TIMEOUT_S:
                return None
            if self._cached_jpeg is not None and self._cached_jpeg_s == frame_s:
                return self._cached_jpeg

        try:
            import cv2
        except ImportError:
            return None

        preview = _annotate_preview_frame(
            cv2,
            frame,
            detection=det,
            config=self._config,
        )
        ok, encoded = cv2.imencode(
            ".jpg",
            preview,
            [int(cv2.IMWRITE_JPEG_QUALITY), FRONT_CAMERA_JPEG_QUALITY],
        )
        if not ok:
            return None
        jpeg_bytes = encoded.tobytes()
        with self._lock:
            if self._latest_s == frame_s:
                self._cached_jpeg_s = frame_s
                self._cached_jpeg = jpeg_bytes
        return jpeg_bytes

    def close(self) -> None:
        """Stops the background capture thread."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=0.5)

    def _run(self) -> None:
        try:
            import cv2
        except ImportError:
            with self._lock:
                self._backend_name = "unavailable"
            LOGGER.warning("OpenCV unavailable; onboard front camera disabled.")
            return

        picam = self._try_open_picamera2()
        cap = None if picam is not None else self._try_open_v4l2(cv2)
        if picam is None and cap is None:
            with self._lock:
                self._backend_name = "unavailable"
            LOGGER.warning("No onboard front camera available; falling back to overhead only.")
            return
        with self._lock:
            self._backend_name = "picamera2" if picam is not None else "v4l2"

        try:
            while not self._stop.is_set():
                frame_bgr = self._read_frame(picam, cap)
                if frame_bgr is not None:
                    frame_bgr = _orient_frame(
                        cv2,
                        frame_bgr,
                        vflip=self._vflip,
                        hflip=self._hflip,
                    )
                    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
                    det = detect_front_cube_hsv(
                        hsv,
                        target_color=self._target_color,
                        config=self._config,
                    )
                    captured_s = time.monotonic()
                    with self._lock:
                        self._latest = det
                        self._latest_frame = frame_bgr
                        self._latest_s = captured_s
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


def _orient_frame(cv2_mod, frame_bgr, *, vflip: bool, hflip: bool):
    if vflip and hflip:
        return cv2_mod.flip(frame_bgr, FLIP_BOTH_CODE)
    if vflip:
        return cv2_mod.flip(frame_bgr, FLIP_VERTICAL_CODE)
    if hflip:
        return cv2_mod.flip(frame_bgr, FLIP_HORIZONTAL_CODE)
    return frame_bgr


def _annotate_preview_frame(
    cv2_mod,
    frame_bgr,
    *,
    detection: FrontCubeDetection | None,
    config: FrontCameraConfig,
):
    preview = frame_bgr.copy()
    height, width = preview.shape[:2]
    if height < MIN_IMAGE_DIM_PX or width < MIN_IMAGE_DIM_PX:
        return preview
    y_top = int(config.roi_top_fraction * height)
    y_bottom = min(height - 1, int(config.roi_bottom_fraction * height))
    cv2_mod.line(
        preview,
        (0, y_top),
        (width - 1, y_top),
        ROI_LINE_COLOR_BGR,
        ANNOTATION_THICKNESS_PX,
    )
    cv2_mod.line(
        preview,
        (0, y_bottom),
        (width - 1, y_bottom),
        ROI_LINE_COLOR_BGR,
        ANNOTATION_THICKNESS_PX,
    )
    if detection is not None and detection.is_visible:
        half_w = (width - 1) / 2.0
        det_x = max(0, min(width - 1, round(half_w + detection.lateral_error_norm * half_w)))
        cv2_mod.line(
            preview,
            (det_x, y_top),
            (det_x, y_bottom),
            DETECTION_MARKER_COLOR_BGR,
            ANNOTATION_THICKNESS_PX + 1,
        )
    return preview
