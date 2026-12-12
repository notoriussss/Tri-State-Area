"""Unit tests for fleet_v3_core.hal_motors."""

import pytest
from fleet_v3_core.constants import MotorDriverType, WheelName
from fleet_v3_core.hal_motors import (
    FakeMotors,
    MotorHardwareConfig,
    build_motors,
    to_duty,
)


def test_should_invert_and_cap_duty_when_converting_wheel_ratio() -> None:
    assert to_duty(1.0, inverted=True, max_duty_ratio=0.9) == pytest.approx(-0.9)
    assert to_duty(2.0, inverted=False, max_duty_ratio=0.8) == pytest.approx(0.8)


def test_should_skip_redundant_writes_and_zero_on_close_when_using_fake_motors() -> None:
    motors = build_motors(
        MotorHardwareConfig(
            driver=MotorDriverType.FAKE,
            fl_inverted=True,
            fr_inverted=False,
            rl_inverted=False,
            rr_inverted=True,
            max_duty_ratio=0.9,
        )
    )
    assert isinstance(motors, FakeMotors)
    ratios = {
        WheelName.FL: 0.5,
        WheelName.FR: 0.5,
        WheelName.RL: 0.5,
        WheelName.RR: 0.5,
    }

    motors.set(ratios)
    first_writes = motors.write_count
    motors.set(ratios)
    second_writes = motors.write_count
    motors.close()

    assert first_writes == 4
    assert second_writes == 4
    assert motors.closed is True
    assert all(duty == 0.0 for duty in motors.duties.values())
