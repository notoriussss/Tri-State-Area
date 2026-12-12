"""Unit tests for HalGuard local black-line and 300 ms watchdog reflexes."""

from fleet_v3_core.constants import (
    HAL_WATCHDOG_TIMEOUT_S,
    MotorDriverType,
    RobotMode,
    WheelName,
)
from fleet_v3_core.hal_guard import HalGuard, HalGuardConfig
from fleet_v3_core.hal_line import FakeLineSensor, LineSensorConfig
from fleet_v3_core.hal_motors import FakeMotors, MotorHardwareConfig
from fleet_v3_core.types import VelocityCmd


def _build_guard(*, confirm_reads: int = 1) -> tuple[HalGuard, FakeMotors, FakeLineSensor]:
    motors = FakeMotors(
        MotorHardwareConfig(driver=MotorDriverType.FAKE, max_duty_ratio=1.0)
    )
    sensor = FakeLineSensor(LineSensorConfig(confirm_reads=confirm_reads, black_mv=900))
    guard = HalGuard(
        motors,
        sensor,
        HalGuardConfig(watchdog_timeout_s=HAL_WATCHDOG_TIMEOUT_S),
    )
    return guard, motors, sensor


def test_should_drive_motors_and_report_run_when_clear_and_fresh() -> None:
    guard, motors, _ = _build_guard()

    status = guard.drive(VelocityCmd(0.12, 0.0, 0.0), now_s=1.0)

    assert status.mode == RobotMode.RUN
    assert status.line_detected is False
    assert motors.duties[WheelName.FR] > 0.0


def test_should_stop_immediately_when_black_line_is_detected() -> None:
    guard, motors, sensor = _build_guard()
    cmd = VelocityCmd(0.12, 0.0, 0.0)
    guard.drive(cmd, now_s=1.0)
    sensor.set_reading(do_value=1, ao_counts=3000)

    status = guard.drive(cmd, now_s=1.05)

    assert status.mode == RobotMode.STOPPED_LINE
    assert status.line_detected is True
    assert all(duty == 0.0 for duty in motors.duties.values())


def test_should_allow_reverse_and_strafe_escape_but_block_forward_on_black_line() -> None:
    guard, motors, sensor = _build_guard()
    sensor.set_reading(do_value=1, ao_counts=3000)

    blocked = guard.drive(VelocityCmd(0.10, 0.0, 0.0), now_s=1.0, allow_line_escape=True)
    blocked_duties = dict(motors.duties)
    escaped = guard.drive(VelocityCmd(-0.10, 0.0, 0.0), now_s=1.05, allow_line_escape=True)

    assert blocked.mode == RobotMode.STOPPED_LINE
    assert all(duty == 0.0 for duty in blocked_duties.values())
    assert escaped.mode == RobotMode.STOPPED_LINE
    assert motors.duties[WheelName.FR] < 0.0


def test_should_allow_forward_undo_escape_when_robot_backed_into_black_line() -> None:
    guard, motors, sensor = _build_guard()
    guard.drive(VelocityCmd(-0.10, 0.0, 0.0), now_s=1.0)
    sensor.set_reading(do_value=1, ao_counts=3000)

    status = guard.drive(VelocityCmd(0.10, 0.0, 0.0), now_s=1.05, allow_line_escape=True)

    assert status.mode == RobotMode.STOPPED_LINE
    assert motors.duties[WheelName.FR] > 0.0


def test_should_stop_on_watchdog_when_command_age_exceeds_300ms() -> None:
    guard, motors, _ = _build_guard()
    guard.drive(VelocityCmd(0.12, 0.0, 0.0), now_s=10.0)

    fresh = guard.tick(now_s=10.25)
    stale = guard.tick(now_s=10.35)

    assert fresh.mode == RobotMode.RUN
    assert stale.mode == RobotMode.STOPPED_WATCHDOG
    assert all(duty == 0.0 for duty in motors.duties.values())
