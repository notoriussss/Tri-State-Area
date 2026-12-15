"""Unit tests for fleet_v4_core.math_utils."""

import math

import pytest
from fleet_v4_core.math_utils import clamp, wrap_angle


def test_should_clamp_scalar_when_outside_bounds() -> None:
    assert clamp(-5.0, -1.0, 1.0) == -1.0
    assert clamp(3.5, -1.0, 1.0) == 1.0
    assert clamp(0.4, -1.0, 1.0) == pytest.approx(0.4)


def test_should_wrap_angles_into_half_open_rep103_interval() -> None:
    assert wrap_angle(0.0) == pytest.approx(0.0)
    assert wrap_angle(-math.pi) == pytest.approx(math.pi)
    assert wrap_angle(3.0 * math.pi) == pytest.approx(math.pi)
    assert wrap_angle(math.pi / 2.0 + 2.0 * math.pi) == pytest.approx(math.pi / 2.0)
