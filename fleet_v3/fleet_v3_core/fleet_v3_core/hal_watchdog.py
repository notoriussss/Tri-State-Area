"""Dedicated watchdog thread that brakes the motors when the control loop stalls.

The ROS executor runs every timer on one thread, so a watchdog timer would hang together
with the control callback it is supposed to supervise. This thread only depends on the
local monotonic clock and HalGuard, never on rclpy.
"""

import logging
import threading
import time
from collections.abc import Callable

from fleet_v3_core.constants import (
    HAL_WATCHDOG_JOIN_TIMEOUT_S,
    HAL_WATCHDOG_PERIOD_S,
    HAL_WATCHDOG_THREAD_NAME,
)
from fleet_v3_core.hal_guard import HalGuard

LOGGER = logging.getLogger(__name__)


class HalWatchdog:
    """Calls HalGuard.tick() every period_s on its own daemon thread."""

    def __init__(
        self,
        guard: HalGuard,
        *,
        period_s: float = HAL_WATCHDOG_PERIOD_S,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        """Prepares the watchdog without starting its thread.

        Args:
            guard: HAL supervisor whose tick() enforces the command timeout.
            period_s: Seconds between two watchdog checks.
            clock: Local monotonic clock in seconds, injectable for tests.
        """
        self._guard = guard
        self._period_s = period_s
        self._clock = clock
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

    @property
    def is_running(self) -> bool:
        """Returns True while the watchdog thread is alive."""
        return self._thread is not None and self._thread.is_alive()

    def start(self) -> None:
        """Starts the daemon thread; calling it twice keeps a single thread."""
        if self._thread is not None:
            return

        self._thread = threading.Thread(
            target=self._run,
            name=HAL_WATCHDOG_THREAD_NAME,
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        """Signals the thread to finish and waits briefly for it."""
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=HAL_WATCHDOG_JOIN_TIMEOUT_S)

    def check_once(self) -> None:
        """Runs one watchdog check now, logging I2C errors instead of dying."""
        try:
            self._guard.tick(self._clock())
        except OSError:
            # A transient I2C error must not kill the only thread that can stop the motors.
            LOGGER.exception("HalWatchdog tick failed; retrying next period")

    def _run(self) -> None:
        """Loops until stop() is called."""
        while not self._stop_event.wait(self._period_s):
            self.check_once()
