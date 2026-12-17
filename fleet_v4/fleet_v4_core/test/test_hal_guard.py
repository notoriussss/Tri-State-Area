"""Unit tests for HalGuard local black-line and 300 ms watchdog reflexes."""

from fleet_v4_core.constants import (
    HAL_LINE_LATCH_CLEAR_S,
    HAL_WATCHDOG_TIMEOUT_S,
    MotorDriverType,
    RobotMode,
    WheelName,
)
from fleet_v4_core.hal_guard import HalGuard, HalGuardConfig, is_line_escape_cmd
from fleet_v4_core.hal_line import FakeLineSensor, LineSensorConfig
from fleet_v4_core.hal_motors import FakeMotors, MotorHardwareConfig
from fleet_v4_core.types import ZERO_VELOCITY_CMD, Pose2D, VelocityCmd

BLACK_DO = 1
BLACK_AO_COUNTS = 3000
FORWARD = VelocityCmd(0.10, 0.0, 0.0)
REVERSE = VelocityCmd(-0.10, 0.0, 0.0)
STRAFE_LEFT = VelocityCmd(0.0, 0.10, 0.0)
STRAFE_RIGHT = VelocityCmd(0.0, -0.10, 0.0)
TURN_LEFT = VelocityCmd(0.0, 0.0, 0.5)


def _build_guard(*, confirm_reads: int = 1) -> tuple[HalGuard, FakeMotors, FakeLineSensor]:
    motors = FakeMotors(MotorHardwareConfig(driver=MotorDriverType.FAKE, max_duty_ratio=1.0))
    sensor = FakeLineSensor(LineSensorConfig(confirm_reads=confirm_reads, black_mv=900))
    guard = HalGuard(
        motors,
        sensor,
        HalGuardConfig(watchdog_timeout_s=HAL_WATCHDOG_TIMEOUT_S),
    )
    return guard, motors, sensor


def _put_on_line(guard: HalGuard, sensor: FakeLineSensor) -> None:
    sensor.set_reading(do_value=BLACK_DO, ao_counts=BLACK_AO_COUNTS)
    guard.sample_line()


def _all_stopped(motors: FakeMotors) -> bool:
    return all(duty == 0.0 for duty in motors.duties.values())


def test_should_drive_motors_and_report_run_when_clear_and_fresh() -> None:
    guard, motors, _ = _build_guard()

    status = guard.drive(VelocityCmd(0.12, 0.0, 0.0), now_s=1.0)

    assert status.mode == RobotMode.RUN
    assert status.line_detected is False
    assert motors.duties[WheelName.FR] > 0.0


def test_should_stop_immediately_when_black_line_is_detected() -> None:
    guard, motors, sensor = _build_guard()
    guard.drive(FORWARD, now_s=1.0)
    _put_on_line(guard, sensor)

    status = guard.drive(FORWARD, now_s=1.05)

    assert status.mode == RobotMode.STOPPED_LINE
    assert status.line_detected is True
    assert _all_stopped(motors)


def test_should_allow_reverse_but_block_forward_when_approach_direction_is_unknown() -> None:
    guard, motors, sensor = _build_guard()
    _put_on_line(guard, sensor)

    blocked = guard.drive(FORWARD, now_s=1.0, allow_line_escape=True)
    blocked_duties = dict(motors.duties)
    escaped = guard.drive(REVERSE, now_s=1.05, allow_line_escape=True)

    assert blocked.mode == RobotMode.STOPPED_LINE
    assert all(duty == 0.0 for duty in blocked_duties.values())
    assert escaped.mode == RobotMode.STOPPED_LINE
    assert motors.duties[WheelName.FR] < 0.0


def test_should_allow_forward_undo_escape_when_robot_backed_into_black_line() -> None:
    guard, motors, sensor = _build_guard()
    guard.drive(REVERSE, now_s=1.0)
    _put_on_line(guard, sensor)

    status = guard.drive(FORWARD, now_s=1.05, allow_line_escape=True)

    assert status.mode == RobotMode.STOPPED_LINE
    assert motors.duties[WheelName.FR] > 0.0


def test_should_block_reverse_escape_when_applied_motion_was_already_reverse() -> None:
    guard, motors, sensor = _build_guard()
    guard.drive(REVERSE, now_s=1.0)
    _put_on_line(guard, sensor)

    guard.drive(REVERSE, now_s=1.05, allow_line_escape=True)

    assert _all_stopped(motors)


def test_should_block_strafe_that_keeps_crossing_the_line_when_escape_is_allowed() -> None:
    guard, motors, sensor = _build_guard()
    guard.drive(STRAFE_LEFT, now_s=1.0)
    _put_on_line(guard, sensor)

    guard.drive(STRAFE_LEFT, now_s=1.05, allow_line_escape=True)
    blocked_duties = dict(motors.duties)
    guard.drive(STRAFE_RIGHT, now_s=1.10, allow_line_escape=True)

    assert all(duty == 0.0 for duty in blocked_duties.values())
    assert not _all_stopped(motors)


def test_should_reject_pure_rotation_on_line_even_when_escape_is_allowed() -> None:
    guard, motors, sensor = _build_guard()
    guard.drive(FORWARD, now_s=1.0)
    _put_on_line(guard, sensor)

    guard.drive(TURN_LEFT, now_s=1.05, allow_line_escape=True)

    assert _all_stopped(motors)


def test_should_ignore_single_noisy_sample_when_two_reads_are_required() -> None:
    guard, motors, sensor = _build_guard(confirm_reads=2)
    sensor.set_reading(do_value=BLACK_DO, ao_counts=BLACK_AO_COUNTS)

    is_line = guard.sample_line()
    status = guard.drive(FORWARD, now_s=1.0)

    assert is_line is False
    assert status.mode == RobotMode.RUN
    assert motors.duties[WheelName.FR] > 0.0


def test_should_confirm_line_after_two_consecutive_cycle_samples() -> None:
    guard, motors, sensor = _build_guard(confirm_reads=2)
    sensor.set_reading(do_value=BLACK_DO, ao_counts=BLACK_AO_COUNTS)

    first = guard.sample_line()
    second = guard.sample_line()
    status = guard.drive(FORWARD, now_s=1.0)

    assert (first, second) == (False, True)
    assert status.mode == RobotMode.STOPPED_LINE
    assert _all_stopped(motors)


def test_should_not_read_sensor_when_watchdog_ticks() -> None:
    guard, _, sensor = _build_guard(confirm_reads=2)
    sensor.set_reading(do_value=BLACK_DO, ao_counts=BLACK_AO_COUNTS)
    guard.drive(FORWARD, now_s=1.0)

    guard.tick(now_s=1.01)
    guard.tick(now_s=1.02)
    is_line = guard.sample_line()

    assert is_line is False


def test_should_report_last_applied_motion_and_ignore_zero_commands() -> None:
    guard, _, _ = _build_guard()

    guard.drive(REVERSE, now_s=1.0)
    guard.drive(ZERO_VELOCITY_CMD, now_s=1.05)

    assert guard.last_motion_cmd == REVERSE


def test_should_stop_on_watchdog_when_command_age_exceeds_300ms() -> None:
    guard, motors, _ = _build_guard()
    guard.drive(VelocityCmd(0.12, 0.0, 0.0), now_s=10.0)

    fresh = guard.tick(now_s=10.25)
    stale = guard.tick(now_s=10.35)

    assert fresh.mode == RobotMode.RUN
    assert stale.mode == RobotMode.STOPPED_WATCHDOG
    assert _all_stopped(motors)


def test_should_accept_only_opposite_linear_motion_as_line_escape() -> None:
    assert is_line_escape_cmd(REVERSE, FORWARD) is True
    assert is_line_escape_cmd(FORWARD, FORWARD) is False
    assert is_line_escape_cmd(STRAFE_RIGHT, STRAFE_LEFT) is True
    assert is_line_escape_cmd(TURN_LEFT, FORWARD) is False
    assert is_line_escape_cmd(VelocityCmd(-0.10, 0.0, 0.5), FORWARD) is False
    assert is_line_escape_cmd(STRAFE_LEFT, ZERO_VELOCITY_CMD) is False


def test_should_preserve_last_linear_cmd_when_pure_turn_precedes_line() -> None:
    guard, motors, sensor = _build_guard()
    guard.drive(REVERSE, now_s=1.0)
    guard.drive(TURN_LEFT, now_s=1.05)
    _put_on_line(guard, sensor)

    guard.drive(REVERSE, now_s=1.10, allow_line_escape=True)
    blocked_duties = dict(motors.duties)
    guard.drive(FORWARD, now_s=1.15, allow_line_escape=True)

    assert guard.last_linear_cmd == REVERSE
    assert all(duty == 0.0 for duty in blocked_duties.values())
    assert motors.duties[WheelName.FR] > 0.0


def test_should_keep_line_latched_when_sensor_crosses_tape_to_white_outside() -> None:
    guard, motors, sensor = _build_guard()
    guard.drive(FORWARD, now_s=1.0)
    _put_on_line(guard, sensor)
    sensor.set_reading(do_value=0, ao_counts=0)
    guard.sample_line()

    blocked = guard.drive(FORWARD, now_s=1.05)
    assert guard.line_latched is True
    assert blocked.mode == RobotMode.STOPPED_LINE
    assert _all_stopped(motors)

    guard.drive(REVERSE, now_s=1.10, allow_line_escape=True)
    assert guard.line_latched is True
    guard.drive(REVERSE, now_s=1.10 + HAL_LINE_LATCH_CLEAR_S + 0.02, allow_line_escape=True)
    resumed = guard.drive(FORWARD, now_s=1.45)

    assert guard.line_latched is False
    assert resumed.mode == RobotMode.RUN


def test_should_escape_inward_when_approach_unknown_and_pose_shows_left_border() -> None:
    guard, motors, sensor = _build_guard()
    _put_on_line(guard, sensor)
    left_edge_pose = Pose2D(0.14, 0.35, 0.0)

    guard.drive(REVERSE, now_s=1.0, allow_line_escape=True, own_pose=left_edge_pose)
    blocked_duties = dict(motors.duties)
    guard.drive(FORWARD, now_s=1.05, allow_line_escape=True, own_pose=left_edge_pose)

    assert all(duty == 0.0 for duty in blocked_duties.values())
    assert motors.duties[WheelName.FR] > 0.0
