"""Onboard HAL safety supervisor implementing black-line stop and 300 ms watchdog.

The supervisor is shared by two threads: the control loop calls sample_line() and
drive() once per cycle, and HalWatchdog calls tick() from its own thread so a hung
control loop still brakes the motors. Every public method therefore takes one lock.
"""

import math
import threading
from dataclasses import dataclass

from fleet_v3_core.constants import (
    DEFAULT_BATTERY_V,
    DEFAULT_MAX_WHEEL_SPEED_MPS,
    HAL_WATCHDOG_TIMEOUT_S,
    HALF_TRACK_M,
    HALF_WHEELBASE_M,
    MS_PER_SECOND,
    POINT_EPSILON_M,
    WHEEL_RADIUS_M,
    RobotMode,
)
from fleet_v3_core.hal_line import LineSensorBackend
from fleet_v3_core.hal_motors import MotorBackend
from fleet_v3_core.kinematics import (
    max_wheel_rad_s_from_linear,
    wheel_ratios,
)
from fleet_v3_core.types import (
    ZERO_VELOCITY_CMD,
    MecanumGeometry,
    RobotStatusSnapshot,
    VelocityCmd,
)

DEFAULT_MECANUM_GEOMETRY: MecanumGeometry = MecanumGeometry(
    wheel_radius_m=WHEEL_RADIUS_M,
    half_wheelbase_m=HALF_WHEELBASE_M,
    half_track_m=HALF_TRACK_M,
)


@dataclass(frozen=True)
class HalGuardConfig:
    """Safety and kinematic parameters for the onboard HAL supervisor."""

    geometry: MecanumGeometry = DEFAULT_MECANUM_GEOMETRY
    max_wheel_speed_mps: float = DEFAULT_MAX_WHEEL_SPEED_MPS
    watchdog_timeout_s: float = HAL_WATCHDOG_TIMEOUT_S
    battery_v: float = DEFAULT_BATTERY_V


def has_linear_motion(cmd: VelocityCmd) -> bool:
    """Returns True when cmd translates the robot (vx or vy is non-zero)."""
    return math.hypot(cmd.vx_mps, cmd.vy_mps) > POINT_EPSILON_M


def has_any_motion(cmd: VelocityCmd) -> bool:
    """Returns True when cmd translates or rotates the robot."""
    return has_linear_motion(cmd) or abs(cmd.wz_radps) > POINT_EPSILON_M


def is_line_escape_cmd(cmd: VelocityCmd, last_motion: VelocityCmd) -> bool:
    """Returns True when cmd moves away from the line the robot just reached.

    The reference is the last command actually applied before the line appeared, not
    what the planner wanted, because filters (obstacle retreat, traffic evasion) may
    have reversed it. Pure rotations are allowed so the robot can turn toward the arena.

    Args:
        cmd: Candidate body-frame command while the line is under the sensor.
        last_motion: Last body-frame command applied while the floor was white.

    Returns:
        True when cmd may be applied on the line.
    """
    if not has_linear_motion(cmd):
        return True

    if not has_linear_motion(last_motion):
        # Unknown approach direction: only a straight reverse is a conservative escape.
        return cmd.vx_mps < 0.0

    dot_mps2 = cmd.vx_mps * last_motion.vx_mps + cmd.vy_mps * last_motion.vy_mps
    return dot_mps2 < 0.0


class HalGuard:
    """Wraps motors and line sensor with local black-line and 300 ms watchdog reflexes.

    All timestamps must come from the local monotonic clock on the same Pi.
    """

    def __init__(
        self,
        motors: MotorBackend,
        line_sensor: LineSensorBackend,
        config: HalGuardConfig | None = None,
    ) -> None:
        """Initializes the HAL supervisor with all motors stopped."""
        self._motors = motors
        self._line_sensor = line_sensor
        self._config = config or HalGuardConfig()
        self._max_wheel_rad_s = max_wheel_rad_s_from_linear(
            self._config.max_wheel_speed_mps,
            self._config.geometry.wheel_radius_m,
        )
        self._lock = threading.Lock()
        self._last_cmd_s: float | None = None
        self._last_motion_cmd: VelocityCmd = ZERO_VELOCITY_CMD
        self._line_detected: bool = False
        self._escaping_line: bool = False
        self._mode: RobotMode = RobotMode.STOPPED_WATCHDOG
        self._motors.stop()

    @property
    def last_motion_cmd(self) -> VelocityCmd:
        """Returns the last moving command applied while the floor was white."""
        with self._lock:
            return self._last_motion_cmd

    def sample_line(self) -> bool:
        """Reads the bottom sensor once and caches the debounced black-line result.

        Call it exactly once per control cycle, before drive(): the debounce filter counts
        consecutive samples, so extra reads inside one cycle would defeat it.
        """
        with self._lock:
            self._line_detected = self._line_sensor.is_black()
            return self._line_detected

    def drive(
        self,
        cmd: VelocityCmd,
        now_s: float,
        *,
        allow_line_escape: bool = False,
    ) -> RobotStatusSnapshot:
        """Applies a local velocity command subject to the cached black-line state."""
        with self._lock:
            self._last_cmd_s = now_s
            if self._line_detected:
                return self._drive_on_line_locked(
                    cmd,
                    now_s,
                    allow_line_escape=allow_line_escape,
                )

            if has_any_motion(cmd):
                self._last_motion_cmd = cmd
            self._escaping_line = False
            self._mode = RobotMode.RUN
            self._apply_velocity(cmd)
            return self._status_locked(now_s)

    def tick(self, now_s: float) -> RobotStatusSnapshot:
        """Enforces the 300 ms local command watchdog and black-line stop reflex."""
        with self._lock:
            if self._is_watchdog_expired(now_s):
                self._escaping_line = False
                self._mode = RobotMode.STOPPED_WATCHDOG
                self._motors.stop()
                return self._status_locked(now_s)

            if self._line_detected and not self._escaping_line:
                self._mode = RobotMode.STOPPED_LINE
                self._motors.stop()

            return self._status_locked(now_s)

    def stop(self, now_s: float | None = None) -> RobotStatusSnapshot:
        """Brakes all motors immediately and clears any active escape flag."""
        with self._lock:
            self._escaping_line = False
            self._motors.stop()
            if self._line_detected:
                self._mode = RobotMode.STOPPED_LINE
            elif now_s is not None and self._is_watchdog_expired(now_s):
                self._mode = RobotMode.STOPPED_WATCHDOG

            return self._status_locked(now_s)

    def status(self, now_s: float | None = None) -> RobotStatusSnapshot:
        """Builds a RobotStatusSnapshot without changing motor outputs."""
        with self._lock:
            return self._status_locked(now_s)

    def close(self) -> None:
        """Brakes motors and closes both hardware backends."""
        with self._lock:
            self._escaping_line = False
            self._motors.close()
            self._line_sensor.close()

    def _drive_on_line_locked(
        self,
        cmd: VelocityCmd,
        now_s: float,
        *,
        allow_line_escape: bool,
    ) -> RobotStatusSnapshot:
        """Applies cmd on the line only when it is an explicit, validated escape."""
        is_valid_escape = allow_line_escape and is_line_escape_cmd(
            cmd,
            self._last_motion_cmd,
        )
        self._mode = RobotMode.STOPPED_LINE
        self._escaping_line = is_valid_escape
        if not is_valid_escape:
            self._motors.stop()
            return self._status_locked(now_s)

        self._apply_velocity(cmd)
        return self._status_locked(now_s)

    def _status_locked(self, now_s: float | None) -> RobotStatusSnapshot:
        """Builds a status snapshot; the caller must hold the lock."""
        return RobotStatusSnapshot(
            line_detected=self._line_detected,
            battery_v=self._config.battery_v,
            cmd_age_ms=self._compute_cmd_age_ms(now_s),
            mode=self._mode,
        )

    def _apply_velocity(self, cmd: VelocityCmd) -> None:
        """Converts body velocity to wheel ratios and writes them to the motors."""
        ratios = wheel_ratios(cmd, self._config.geometry, self._max_wheel_rad_s)
        self._motors.set(ratios)

    def _is_watchdog_expired(self, now_s: float) -> bool:
        """Returns True when no command was received within watchdog_timeout_s."""
        if self._last_cmd_s is None:
            return True

        return (now_s - self._last_cmd_s) > self._config.watchdog_timeout_s

    def _compute_cmd_age_ms(self, now_s: float | None) -> int:
        """Returns milliseconds since the last local command, or 0 when unknown."""
        if self._last_cmd_s is None or now_s is None:
            return 0

        return round(max(0.0, now_s - self._last_cmd_s) * MS_PER_SECOND)
