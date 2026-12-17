"""Unit tests for the dedicated HalWatchdog thread."""

import threading

from fleet_v4_core.constants import MotorDriverType, RobotMode
from fleet_v4_core.hal_guard import HalGuard
from fleet_v4_core.hal_line import FakeLineSensor, LineSensorConfig
from fleet_v4_core.hal_motors import FakeMotors, MotorHardwareConfig
from fleet_v4_core.hal_watchdog import HalWatchdog
from fleet_v4_core.types import VelocityCmd

FAST_PERIOD_S = 0.005
WAIT_TIMEOUT_S = 2.0
STALE_CLOCK_S = 10.0
FORWARD = VelocityCmd(0.12, 0.0, 0.0)


class _FlakyGuard:
    """Raises one I2C error, then records successful ticks."""

    def __init__(self) -> None:
        self.calls = 0

    def tick(self, now_s: float) -> None:
        self.calls += 1
        if self.calls == 1:
            raise OSError(f"simulated I2C error at {now_s}")


def _build_guard() -> tuple[HalGuard, FakeMotors]:
    motors = FakeMotors(MotorHardwareConfig(driver=MotorDriverType.FAKE))
    return HalGuard(motors, FakeLineSensor()), motors


def test_should_brake_motors_when_no_command_arrives_after_check() -> None:
    guard, motors = _build_guard()
    guard.drive(FORWARD, now_s=0.0)
    watchdog = HalWatchdog(guard, clock=lambda: STALE_CLOCK_S)

    watchdog.check_once()

    assert guard.status(STALE_CLOCK_S).mode == RobotMode.STOPPED_WATCHDOG
    assert all(duty == 0.0 for duty in motors.duties.values())


def test_should_brake_motors_from_its_own_thread_while_control_loop_is_blocked() -> None:
    guard, motors = _build_guard()
    guard.drive(FORWARD, now_s=0.0)
    braked = threading.Event()

    def stale_clock() -> float:
        braked.set()
        return STALE_CLOCK_S

    watchdog = HalWatchdog(guard, period_s=FAST_PERIOD_S, clock=stale_clock)

    watchdog.start()
    has_ticked = braked.wait(WAIT_TIMEOUT_S)
    watchdog.stop()

    assert has_ticked is True
    assert all(duty == 0.0 for duty in motors.duties.values())
    assert watchdog.is_running is False


def test_should_keep_running_when_one_tick_raises_os_error() -> None:
    guard = _FlakyGuard()
    watchdog = HalWatchdog(guard, clock=lambda: STALE_CLOCK_S)

    watchdog.check_once()
    watchdog.check_once()

    assert guard.calls == 2


def test_should_start_a_single_thread_when_started_twice() -> None:
    guard, _ = _build_guard()
    watchdog = HalWatchdog(guard, period_s=FAST_PERIOD_S)

    watchdog.start()
    watchdog.start()
    alive = watchdog.is_running
    watchdog.stop()

    assert alive is True
    assert watchdog.is_running is False


def test_should_poll_line_and_latch_trip_when_poll_line_is_enabled() -> None:
    motors = FakeMotors(MotorHardwareConfig(driver=MotorDriverType.FAKE))
    sensor = FakeLineSensor(LineSensorConfig(confirm_reads=2, black_mv=900))
    guard = HalGuard(motors, sensor)
    guard.drive(FORWARD, now_s=0.0)
    watchdog = HalWatchdog(guard, clock=lambda: 0.05, poll_line=True)
    sensor.set_reading(do_value=1, ao_counts=3000)

    watchdog.check_once()
    watchdog.check_once()
    # Even if sensor bounces back to white before control loop runs, trip remains consumed once.
    sensor.set_reading(do_value=0, ao_counts=0)
    watchdog.check_once()

    assert guard.status(0.05).mode == RobotMode.STOPPED_LINE
    assert all(duty == 0.0 for duty in motors.duties.values())
    assert guard.line_latched is True
    assert guard.consume_line_state() is True
