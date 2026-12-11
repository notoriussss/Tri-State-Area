"""Dedicated watchdog scheduling independent of the ROS executor."""

import logging
import math
import threading
from collections.abc import Callable

LOGGER = logging.getLogger(__name__)

WATCHDOG_RETRY_PERIOD_S: float = 0.05
WATCHDOG_JOIN_TIMEOUT_S: float = 1.0


class WatchdogWorker:
    """Runs a bounded supervisor callback; it never owns or repeats motor commands."""

    def __init__(
        self, tick: Callable[[], float], *, on_error: Callable[[Exception], None]
    ) -> None:
        """Creates an unstarted worker with an explicit fail-closed error callback."""
        self._tick = tick
        self._on_error = on_error
        self._exit = threading.Event()
        self._thread = threading.Thread(target=self._run, name="hal-watchdog", daemon=True)

    @property
    def is_alive(self) -> bool:
        """Reports whether the worker could still be accessing hardware."""
        return self._thread.is_alive()

    def start(self) -> None:
        """Starts the sole supervisor thread after its owner has initialized state."""
        self._thread.start()

    def close(self, *, timeout_s: float = WATCHDOG_JOIN_TIMEOUT_S) -> bool:
        """Requests exit and returns False if the worker did not join within the bound."""
        self._exit.set()
        self._thread.join(timeout=timeout_s)
        return not self._thread.is_alive()

    def _run(self) -> None:
        """Retries callback failures without silently abandoning supervision."""
        while not self._exit.is_set():
            delay_s = WATCHDOG_RETRY_PERIOD_S
            try:
                delay_s = self._tick()
                if not math.isfinite(delay_s) or delay_s <= 0.0:
                    raise ValueError("Watchdog wait must be finite and positive")
            except Exception as error:
                delay_s = WATCHDOG_RETRY_PERIOD_S
                try:
                    self._on_error(error)
                except Exception:
                    LOGGER.exception("Watchdog error handler failed; supervisor will retry")
            self._exit.wait(delay_s)
