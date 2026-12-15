"""Unit tests for fleet_v4_core.manual_control."""

import pytest
from fleet_v4_core.manual_control import ManualControlConfig, ManualControlState
from fleet_v4_core.types import ZERO_VELOCITY_CMD


def test_should_scale_and_clamp_normalized_manual_command() -> None:
    ctrl = ManualControlState(
        ManualControlConfig(max_linear_mps=0.20, max_angular_radps=1.0, cmd_timeout_s=0.30)
    )

    cmd = ctrl.set_normalized_cmd(1.5, -0.5, 0.25, now_s=1.0)

    assert cmd.vx_mps == pytest.approx(0.20)
    assert cmd.vy_mps == pytest.approx(-0.10)
    assert cmd.wz_radps == pytest.approx(0.25)


def test_should_apply_and_clamp_speed_ratio_when_provided() -> None:
    ctrl = ManualControlState(
        ManualControlConfig(max_linear_mps=0.20, max_angular_radps=1.0)
    )

    half_cmd = ctrl.set_normalized_cmd(1.0, 0.0, 1.0, now_s=1.0, speed_ratio=0.5)
    min_cmd = ctrl.set_normalized_cmd(1.0, 0.0, 0.0, now_s=1.1, speed_ratio=0.01)

    assert half_cmd.vx_mps == pytest.approx(0.10)
    assert half_cmd.wz_radps == pytest.approx(0.50)
    assert min_cmd.vx_mps == pytest.approx(0.02)


def test_should_return_zero_when_manual_command_expires_or_auto_toggles() -> None:
    ctrl = ManualControlState(ManualControlConfig(cmd_timeout_s=0.30))
    ctrl.set_normalized_cmd(1.0, 0.0, 0.0, now_s=5.0)

    fresh = ctrl.current_cmd(now_s=5.20)
    stale = ctrl.current_cmd(now_s=5.35)
    ctrl.set_normalized_cmd(1.0, 0.0, 0.0, now_s=6.0)
    ctrl.set_auto(True)

    assert fresh.vx_mps > 0.0
    assert stale == ZERO_VELOCITY_CMD
    assert ctrl.auto_enabled is True
    assert ctrl.current_cmd(now_s=6.05) == ZERO_VELOCITY_CMD


def test_should_queue_mode_request_until_control_loop_consumes_it() -> None:
    ctrl = ManualControlState(auto_enabled=False)

    ctrl.request_auto(True)
    still_manual = ctrl.auto_enabled
    first = ctrl.consume_mode_request()
    second = ctrl.consume_mode_request()

    assert still_manual is False
    assert first is True
    assert second is None


def test_should_keep_latest_mode_request_when_several_arrive() -> None:
    ctrl = ManualControlState(auto_enabled=False)

    ctrl.request_auto(True)
    ctrl.request_auto(False)

    assert ctrl.consume_mode_request() is False


def test_should_zero_manual_command_at_once_when_manual_is_requested() -> None:
    ctrl = ManualControlState(ManualControlConfig(cmd_timeout_s=0.30))
    ctrl.set_normalized_cmd(1.0, 0.0, 0.0, now_s=1.0)

    ctrl.request_auto(False)

    assert ctrl.current_cmd(now_s=1.05) == ZERO_VELOCITY_CMD
