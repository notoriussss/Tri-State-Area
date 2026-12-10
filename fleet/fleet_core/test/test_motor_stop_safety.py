"""Verifies forced wheel zero writes and failure isolation."""

import pytest
from fleet_core.constants import WHEEL_ORDER, WheelName
from fleet_core.hal_motors import FakeMotors


def test_should_force_all_zero_writes_when_cache_is_zero():
    motors = FakeMotors()
    motors.stop()
    before = motors.write_count
    motors.stop()
    assert motors.write_count - before == len(WHEEL_ORDER)


@pytest.mark.parametrize("error_type", [OSError, RuntimeError])
def test_should_attempt_every_wheel_when_one_zero_write_fails(error_type):
    writes = []

    class FailingMotor(FakeMotors):
        def _write(self, wheel, duty):
            writes.append(wheel)
            if wheel == WheelName.FL:
                raise error_type("Injected wheel failure")

    motors = FailingMotor()
    with pytest.raises(error_type):
        motors.stop()
    assert writes == list(WHEEL_ORDER)
