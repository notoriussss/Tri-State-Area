"""Pure manual teleoperation state with safety timeout and speed scaling.

The web server writes commands from its HTTP threads while the control loop reads them,
so every method takes one lock. Mode changes are only queued by the web side and applied
by the control loop, which owns the state machine and the HAL.
"""

import threading
from dataclasses import dataclass

from fleet_v4_core.constants import (
    DEFAULT_MANUAL_MAX_ANGULAR_RADPS,
    DEFAULT_MANUAL_MAX_LINEAR_MPS,
    FULL_WHEEL_RATIO,
    HAL_WATCHDOG_TIMEOUT_S,
    MIN_SPEED_RATIO,
)
from fleet_v4_core.math_utils import clamp
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    VelocityCmd,
)


@dataclass(frozen=True)
class ManualControlConfig:
    """Velocity caps and command timeout for browser manual teleoperation."""

    max_linear_mps: float = DEFAULT_MANUAL_MAX_LINEAR_MPS
    max_angular_radps: float = DEFAULT_MANUAL_MAX_ANGULAR_RADPS
    cmd_timeout_s: float = HAL_WATCHDOG_TIMEOUT_S


class ManualControlState:
    """Tracks AUTO/MANUAL mode and expires stale manual commands safely."""

    def __init__(
        self,
        config: ManualControlConfig | None = None,
        *,
        auto_enabled: bool = False,
    ) -> None:
        """Initializes in safe stopped state with the requested mode."""
        self._config = config or ManualControlConfig()
        self._lock = threading.Lock()
        self._auto_enabled: bool = auto_enabled
        self._pending_auto: bool | None = None
        self._speed_ratio: float = FULL_WHEEL_RATIO
        self._cmd: VelocityCmd = ZERO_VELOCITY_CMD
        self._cmd_time_s: float | None = None

    @property
    def auto_enabled(self) -> bool:
        """Returns True when autonomous navigation is enabled."""
        with self._lock:
            return self._auto_enabled

    @property
    def speed_ratio(self) -> float:
        """Returns the current manual teleop speed scale in [0.1, 1.0]."""
        with self._lock:
            return self._speed_ratio

    def set_auto(self, enabled: bool) -> None:
        """Switches between AUTO and MANUAL modes, zeroing manual commands."""
        with self._lock:
            self._auto_enabled = bool(enabled)
            self._cmd = ZERO_VELOCITY_CMD
            self._cmd_time_s = None

    def request_auto(self, enabled: bool) -> None:
        """Queues a mode change from another thread; the latest request wins.

        A MANUAL request also zeroes the manual command at once, so a STOP pressed on
        the web never waits for the next control cycle to cancel teleoperation.
        """
        with self._lock:
            self._pending_auto = bool(enabled)
            if not enabled:
                self._cmd = ZERO_VELOCITY_CMD
                self._cmd_time_s = None

    def consume_mode_request(self) -> bool | None:
        """Returns and clears the queued mode (True AUTO, False MANUAL), or None."""
        with self._lock:
            pending = self._pending_auto
            self._pending_auto = None
            return pending

    def set_normalized_cmd(
        self,
        vx_ratio: float,
        vy_ratio: float,
        wz_ratio: float,
        *,
        now_s: float,
        speed_ratio: float | None = None,
    ) -> VelocityCmd:
        """Stores a normalized [-1, 1] teleop command scaled to physical limits."""
        with self._lock:
            if speed_ratio is not None:
                self._speed_ratio = clamp(speed_ratio, MIN_SPEED_RATIO, FULL_WHEEL_RATIO)
            scale = self._speed_ratio
            self._cmd = VelocityCmd(
                vx_mps=clamp(vx_ratio, -1.0, 1.0) * self._config.max_linear_mps * scale,
                vy_mps=clamp(vy_ratio, -1.0, 1.0) * self._config.max_linear_mps * scale,
                wz_radps=clamp(wz_ratio, -1.0, 1.0) * self._config.max_angular_radps * scale,
            )
            self._cmd_time_s = now_s
            return self._cmd

    def stop(self) -> None:
        """Immediately zeroes the manual velocity command."""
        with self._lock:
            self._cmd = ZERO_VELOCITY_CMD
            self._cmd_time_s = None

    def current_cmd(self, now_s: float) -> VelocityCmd:
        """Returns the active manual command or zero when expired."""
        with self._lock:
            if self._cmd_time_s is None:
                return ZERO_VELOCITY_CMD

            age_s = now_s - self._cmd_time_s
            if age_s < 0.0 or age_s > self._config.cmd_timeout_s:
                return ZERO_VELOCITY_CMD

            return self._cmd
