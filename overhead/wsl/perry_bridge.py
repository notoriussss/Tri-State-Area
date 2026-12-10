"""Wrapper around PerryRosBridge that expires stale HTTP status snapshots."""

import json
import logging
import sys
import time
import urllib.request
from collections.abc import Callable
from pathlib import Path
from typing import Any

from overhead_core.constants import PERRY_HEARTBEAT_TIMEOUT_S

PERRY_BRIDGE_DIR: Path = Path(__file__).resolve().parents[2] / "manipulator" / "perry"
if str(PERRY_BRIDGE_DIR) not in sys.path:
    sys.path.insert(0, str(PERRY_BRIDGE_DIR))

from perry_ros_bridge import (  # noqa: E402
    HAS_RCLPY,
    PerryRosBridge,
    rclpy,
)

PERRY_STATUS_PATH: str = "/status"
PERRY_POLL_TIMEOUT_S: float = 1.5
PERRY_POLL_INTERVAL_S: float = 0.4
PERRY_POLL_BACKOFF_STEP_S: float = 0.5
PERRY_POLL_MAX_BACKOFF_S: float = 2.5
PERRY_WARN_THROTTLE_S: float = 10.0


class SafePerryRosBridge(PerryRosBridge):
    """Perry ROS 2 bridge that clears cached status after a heartbeat timeout."""

    def __init__(
        self,
        api_url: str | None = None,
        auto_start: bool = True,
        init_node: bool = True,
        *,
        timeout_s: float = PERRY_HEARTBEAT_TIMEOUT_S,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        """Initializes the bridge with a monotonic staleness timeout.

        Args:
            api_url: Base URL of Perry's HTTP API; resolved from PERRY_API if None.
            auto_start: Whether to start the background HTTP polling thread.
            init_node: Whether to initialize the ROS 2 node and publishers.
            timeout_s: Maximum age in seconds before cached status is dropped.
            clock: Monotonic clock callable returning seconds.
        """
        self._timeout_s = timeout_s
        self._monotonic_s = clock
        self._last_poll_s: float | None = None
        super().__init__(
            api_url=api_url,
            auto_start=auto_start,
            init_node=init_node,
        )

    def _log_warn(self, msg: str, throttle_duration_sec: float = 0.0) -> None:
        """Logs a warning; the base bridge calls `warn`, which Lyrical loggers no longer have."""
        if self._logger is None:
            logging.warning(msg)
        elif throttle_duration_sec > 0.0:
            self._logger.warning(msg, throttle_duration_sec=throttle_duration_sec)
        else:
            self._logger.warning(msg)

    def record_status(self, status: dict[str, Any]) -> None:
        """Stores a polled status payload with the current monotonic timestamp.

        Args:
            status: Decoded JSON dictionary returned by Perry's /status endpoint.
        """
        with self._lock:
            self._latest_status = status
            self._last_poll_s = self._monotonic_s()

    def _is_status_stale(self) -> bool:
        """Returns whether the cached status has exceeded the heartbeat timeout."""
        if self._latest_status is None:
            return False
        if self._last_poll_s is None:
            return True
        return (self._monotonic_s() - self._last_poll_s) > self._timeout_s

    def _status_polling_loop(self) -> None:
        """Polls Perry's HTTP /status endpoint and records the monotonic poll time."""
        consecutive_failures = 0
        while self._running:
            try:
                req = urllib.request.urlopen(
                    f"{self.api_url}{PERRY_STATUS_PATH}",
                    timeout=PERRY_POLL_TIMEOUT_S,
                )
                data = json.loads(req.read().decode())
                self.record_status(data)
                if consecutive_failures > 0:
                    self._log_info(f"Reconnected to Perry web API at {self.api_url}")
                    consecutive_failures = 0
                time.sleep(PERRY_POLL_INTERVAL_S)
            except Exception as exc:
                consecutive_failures += 1
                self._log_warn(
                    f"Connection to Perry web API ({self.api_url}) interrupted: {exc}",
                    throttle_duration_sec=PERRY_WARN_THROTTLE_S,
                )
                backoff_s = min(
                    PERRY_POLL_MAX_BACKOFF_S,
                    PERRY_POLL_BACKOFF_STEP_S * consecutive_failures,
                )
                time.sleep(backoff_s)

    def _publish_state(self) -> None:
        """Drops stale status before delegating ROS 2 publication to the base bridge."""
        with self._lock:
            if self._is_status_stale():
                self._latest_status = None
        super()._publish_state()


def main() -> None:
    """Runs the Perry ROS 2 bridge with stale-status protection."""
    if not HAS_RCLPY:
        logging.error("ROS 2 (rclpy) is required to run perry_bridge.py.")
        sys.exit(1)

    node = SafePerryRosBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
