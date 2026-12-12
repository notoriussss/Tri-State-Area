"""Unit tests for fleet_v3_core.kinematics."""

import pytest
from fleet_v3_core.constants import (
    HALF_TRACK_M,
    HALF_WHEELBASE_M,
    WHEEL_RADIUS_M,
    WheelName,
)
from fleet_v3_core.kinematics import (
    max_wheel_rad_s_from_linear,
    wheel_ratios,
    wheel_speeds,
)
from fleet_v3_core.types import MecanumGeometry, VelocityCmd

GEOM = MecanumGeometry(WHEEL_RADIUS_M, HALF_WHEELBASE_M, HALF_TRACK_M)


def test_should_drive_all_wheels_equally_when_moving_pure_forward() -> None:
    cmd = VelocityCmd(0.12, 0.0, 0.0)

    speeds = wheel_speeds(cmd, GEOM)

    assert speeds[WheelName.FL] == pytest.approx(speeds[WheelName.FR])
    assert speeds[WheelName.FL] == pytest.approx(speeds[WheelName.RL])
    assert speeds[WheelName.FL] == pytest.approx(speeds[WheelName.RR])
    assert speeds[WheelName.FL] > 0.0


def test_should_alternate_diagonal_wheels_when_strafing_left() -> None:
    cmd = VelocityCmd(0.0, 0.12, 0.0)

    speeds = wheel_speeds(cmd, GEOM)

    assert speeds[WheelName.FL] < 0.0
    assert speeds[WheelName.RR] < 0.0
    assert speeds[WheelName.FR] > 0.0
    assert speeds[WheelName.RL] > 0.0


def test_should_scale_wheel_ratios_proportionally_when_saturating() -> None:
    max_rad_s = max_wheel_rad_s_from_linear(0.24, WHEEL_RADIUS_M)
    cmd = VelocityCmd(0.40, 0.20, 0.0)

    ratios = wheel_ratios(cmd, GEOM, max_rad_s)

    assert max(abs(v) for v in ratios.values()) == pytest.approx(1.0)


def test_should_raise_value_error_when_wheel_radius_is_non_positive() -> None:
    bad_geom = MecanumGeometry(0.0, HALF_WHEELBASE_M, HALF_TRACK_M)

    with pytest.raises(ValueError):
        wheel_speeds(VelocityCmd(0.1, 0.0, 0.0), bad_geom)
