"""Onboard HAL safety supervisor implementing black-line stop and 300 ms watchdog.

The supervisor is shared by two threads: the control loop calls sample_line() and
drive() once per cycle, and HalWatchdog calls tick() from its own thread so a hung
control loop still brakes the motors. Every public method therefore takes one lock.
"""

import math
import threading
from dataclasses import dataclass

from fleet_v4_core.constants import (
    DEFAULT_BATTERY_V,
    DEFAULT_MAX_WHEEL_SPEED_MPS,
    HAL_LINE_ESCAPE_LOOKAHEAD_S,
    HAL_LINE_LATCH_CLEAR_S,
    HAL_LINE_MAX_TURN_SINCE_LINEAR_RAD,
    HAL_MAX_TURN_DT_S,
    HAL_WATCHDOG_TIMEOUT_S,
    HALF_TRACK_M,
    HALF_WHEELBASE_M,
    MS_PER_SECOND,
    POINT_EPSILON_M,
    WHEEL_RADIUS_M,
    RobotMode,
)
from fleet_v4_core.footprint_guard import (
    min_border_gap_m,
    predict_pose_after,
)
from fleet_v4_core.hal_line import LineSensorBackend
from fleet_v4_core.hal_motors import MotorBackend
from fleet_v4_core.kinematics import (
    max_wheel_rad_s_from_linear,
    wheel_ratios,
)
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    ArenaMapConfig,
    MecanumGeometry,
    Pose2D,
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
    line_latch_clear_s: float = HAL_LINE_LATCH_CLEAR_S


def has_linear_motion(cmd: VelocityCmd) -> bool:
    """Returns True when cmd translates the robot (vx or vy is non-zero)."""
    return math.hypot(cmd.vx_mps, cmd.vy_mps) > POINT_EPSILON_M


def has_any_motion(cmd: VelocityCmd) -> bool:
    """Returns True when cmd translates or rotates the robot."""
    return has_linear_motion(cmd) or abs(cmd.wz_radps) > POINT_EPSILON_M


def is_line_escape_cmd(cmd: VelocityCmd, last_linear: VelocityCmd) -> bool:
    """Returns True when cmd moves strictly linearly away from the black line.

    The reference is the last linear command applied before the line appeared, never a pure
    rotation. Rotations (pure or combined with translation) are forbidden while on the line or
    latched so wheels and wings cannot swing over the tape.

    Args:
        cmd: Candidate body-frame command while the line is under the sensor or latched.
        last_linear: Last linear body-frame command applied while the floor was white.

    Returns:
        True when cmd is a safe linear escape motion.
    """
    if not has_linear_motion(cmd) or abs(cmd.wz_radps) > POINT_EPSILON_M:
        return False

    if not has_linear_motion(last_linear):
        # Unknown approach direction: only a straight reverse is a conservative escape.
        return cmd.vx_mps < 0.0

    dot_mps2 = cmd.vx_mps * last_linear.vx_mps + cmd.vy_mps * last_linear.vy_mps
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
        self._last_linear_cmd: VelocityCmd = ZERO_VELOCITY_CMD
        self._turn_since_linear_rad: float = 0.0
        self._line_detected: bool = False
        self._line_latched: bool = False
        self._unconsumed_line_trip: bool = False
        self._sampled_since_control: bool = False
        self._escape_white_since_s: float | None = None
        self._escaping_line: bool = False
        self._mode: RobotMode = RobotMode.STOPPED_WATCHDOG
        self._motors.stop()

    @property
    def last_motion_cmd(self) -> VelocityCmd:
        """Returns the last moving command applied while the floor was white."""
        with self._lock:
            return self._last_motion_cmd

    @property
    def last_linear_cmd(self) -> VelocityCmd:
        """Returns the last linear command applied before any large rotation or line hit."""
        with self._lock:
            return self._last_linear_cmd

    @property
    def line_latched(self) -> bool:
        """Returns True while a line trip awaits safe escape clearance on white floor."""
        with self._lock:
            return self._line_latched

    def sample_line(self) -> bool:
        """Reads the bottom sensor once and caches the debounced black-line result.

        May be called by either the fast watchdog polling thread or the control loop.
        """
        with self._lock:
            return self._sample_line_locked()

    def consume_line_state(self) -> bool:
        """Returns True if black tape is active or tripped since the previous control cycle."""
        with self._lock:
            if not self._sampled_since_control:
                self._sample_line_locked()
            self._sampled_since_control = False
            has_trip = self._unconsumed_line_trip
            self._unconsumed_line_trip = False
            return self._line_detected or has_trip

    def clear_line_latch(self) -> None:
        """Explicitly clears the line-trip safety latch."""
        with self._lock:
            self._line_latched = False
            self._unconsumed_line_trip = False
            self._escape_white_since_s = None

    def _sample_line_locked(self) -> bool:
        """Samples the sensor and updates line latch flags; caller must hold _lock."""
        is_black = self._line_sensor.is_black()
        self._line_detected = is_black
        self._sampled_since_control = True
        if is_black:
            self._line_latched = True
            self._unconsumed_line_trip = True
            self._escape_white_since_s = None
        return is_black

    def drive(
        self,
        cmd: VelocityCmd,
        now_s: float,
        *,
        allow_line_escape: bool = False,
        own_pose: Pose2D | None = None,
        arena_config: ArenaMapConfig | None = None,
    ) -> RobotStatusSnapshot:
        """Applies a local velocity command subject to cached/latched black-line safety."""
        with self._lock:
            dt_s = (
                0.0
                if self._last_cmd_s is None
                else min(HAL_MAX_TURN_DT_S, max(0.0, now_s - self._last_cmd_s))
            )
            self._last_cmd_s = now_s
            if self._line_detected or self._line_latched:
                return self._drive_on_line_locked(
                    cmd,
                    now_s,
                    allow_line_escape=allow_line_escape,
                    own_pose=own_pose,
                    arena_config=arena_config,
                )

            if has_any_motion(cmd):
                self._last_motion_cmd = cmd
            if has_linear_motion(cmd):
                self._last_linear_cmd = cmd
                self._turn_since_linear_rad = 0.0
            elif abs(cmd.wz_radps) > POINT_EPSILON_M:
                self._turn_since_linear_rad += cmd.wz_radps * dt_s
                if abs(self._turn_since_linear_rad) >= HAL_LINE_MAX_TURN_SINCE_LINEAR_RAD:
                    self._last_linear_cmd = ZERO_VELOCITY_CMD
            self._escaping_line = False
            self._mode = RobotMode.RUN
            self._apply_velocity(cmd)
            return self._status_locked(now_s)

    def tick(self, now_s: float) -> RobotStatusSnapshot:
        """Enforces the 300 ms local command watchdog and black-line stop reflex."""
        with self._lock:
            if self._is_watchdog_expired(now_s):
                self._escaping_line = False
                self._escape_white_since_s = None
                self._mode = RobotMode.STOPPED_WATCHDOG
                self._motors.stop()
                return self._status_locked(now_s)

            if (self._line_detected or self._line_latched) and not self._escaping_line:
                self._mode = RobotMode.STOPPED_LINE
                self._motors.stop()

            return self._status_locked(now_s)

    def stop(self, now_s: float | None = None) -> RobotStatusSnapshot:
        """Brakes all motors immediately while preserving any active line safety latch."""
        with self._lock:
            self._escaping_line = False
            self._escape_white_since_s = None
            self._motors.stop()
            if self._line_detected or self._line_latched:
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
        own_pose: Pose2D | None,
        arena_config: ArenaMapConfig | None,
    ) -> RobotStatusSnapshot:
        """Applies cmd on or latched from the line only when validated as a safe linear escape."""
        is_valid_escape = self._is_valid_line_escape_locked(
            cmd,
            allow_line_escape=allow_line_escape,
            own_pose=own_pose,
            arena_config=arena_config,
        )
        self._mode = RobotMode.STOPPED_LINE
        self._escaping_line = is_valid_escape
        if not is_valid_escape:
            self._escape_white_since_s = None
            self._motors.stop()
            return self._status_locked(now_s)

        if has_any_motion(cmd):
            self._last_motion_cmd = cmd
        self._apply_velocity(cmd)
        if self._line_detected:
            self._escape_white_since_s = None
        else:
            if self._escape_white_since_s is None:
                self._escape_white_since_s = now_s
            if (now_s - self._escape_white_since_s) >= self._config.line_latch_clear_s:
                self._line_latched = False
                self._escape_white_since_s = None
                self._escaping_line = False
        return self._status_locked(now_s)

    def _is_valid_line_escape_locked(
        self,
        cmd: VelocityCmd,
        *,
        allow_line_escape: bool,
        own_pose: Pose2D | None,
        arena_config: ArenaMapConfig | None,
    ) -> bool:
        """Validates linear escape command against last_linear_cmd and optional arena pose."""
        is_linear_only = (
            allow_line_escape and has_linear_motion(cmd) and abs(cmd.wz_radps) <= POINT_EPSILON_M
        )
        if not is_linear_only:
            return False

        if not has_linear_motion(self._last_linear_cmd):
            if own_pose is None:
                return cmd.vx_mps < 0.0
            curr_gap = min_border_gap_m(own_pose, config=arena_config)
            return _predicted_border_gap_m(own_pose, cmd, arena_config) > curr_gap

        is_opposite = is_line_escape_cmd(cmd, self._last_linear_cmd)
        if own_pose is None:
            return is_opposite

        curr_gap = min_border_gap_m(own_pose, config=arena_config)
        next_gap = _predicted_border_gap_m(own_pose, cmd, arena_config)
        if is_opposite:
            return next_gap >= 0.0 or next_gap >= curr_gap

        undo_cmd = VelocityCmd(
            -self._last_linear_cmd.vx_mps,
            -self._last_linear_cmd.vy_mps,
            0.0,
        )
        undo_gap = _predicted_border_gap_m(own_pose, undo_cmd, arena_config)
        return undo_gap < 0.0 and next_gap > curr_gap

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


def _predicted_border_gap_m(
    own_pose: Pose2D,
    cmd: VelocityCmd,
    arena_config: ArenaMapConfig | None,
) -> float:
    return min_border_gap_m(
        predict_pose_after(own_pose, cmd, HAL_LINE_ESCAPE_LOOKAHEAD_S),
        config=arena_config,
    )
