"""Safety regressions against actual collector callbacks; no ROS or hardware."""

import ast
import math
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
from fleet_core import stop_gate as mod
from fleet_core.constants import ERR_FRESH_POSE_REQUIRED, ERR_SAFETY_TRIP_PENDING, SafetyStopReason
from fleet_core.execution_rearm import RearmStatus
from fleet_core.hal_guard import HalGuard, HalGuardConfig
from fleet_core.hal_line import FakeLineSensor, LineSensorConfig
from fleet_core.hal_motors import FakeMotors, MotorHardwareConfig
from fleet_core.planner_broker import PlanningStatus
from fleet_core.state_machine import CycleInputs
from fleet_core.types import VelocityCmd
from fleet_core.watchdog_worker import WatchdogWorker

ROOT = Path(__file__).resolve().parents[1] / "fleet_ros"
ZERO = VelocityCmd(vx_mps=0.0, vy_mps=0.0, wz_radps=0.0)
MOVE = VelocityCmd(vx_mps=0.1, vy_mps=0.0, wz_radps=0.0)
POSE = SimpleNamespace(x_m=0.3, y_m=0.2, theta_rad=0.0)


def make_node(auto=True, pose=None):  # noqa: PLR0915
    tree = ast.parse((ROOT / "collector_node.py").read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "CollectorNode")
    names = {
        "_on_control_tick",
        "_process_control_intents",
        "_apply_pending_mode",
        "_control_intents_ready",
        "_drive_planned_output",
        "_intent_inputs",
        "_commit_mode_intent",
        "_start_planner",

        "_drive_if_current",
        "_on_web_stop",
        "_on_web_mode",
        "_on_watchdog_tick",
        "_trip_safety_stop",
        "_valid_camera_pose",
        "_try_stop",
        "_mark_safety_stop",
        "shutdown_hal",
    }
    body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
    ns = dict(
        SafetyStopReason=SafetyStopReason,
        ERR_FRESH_POSE_REQUIRED=ERR_FRESH_POSE_REQUIRED,
        ERR_SAFETY_TRIP_PENDING=ERR_SAFETY_TRIP_PENDING,
        time=time,
        WATCHDOG_JOIN_TIMEOUT_S=0.1,
        math=math,
        ZERO_VELOCITY_CMD=ZERO,
        StallReason=SimpleNamespace(NONE="none"),
        PlannerLogEventKind=SimpleNamespace(MODE="mode", POSE_LOST="pose_lost"),
        CubeColor=SimpleNamespace(RED="red"),
        VirtualSensorEvent=SimpleNamespace(NEAR_ROBOT=SimpleNamespace(value="near")),
        CycleInputs=CycleInputs,
        RearmStatus=RearmStatus,
        PlanningStatus=PlanningStatus,
        select_free_delivery_slot=lambda _: None,
    )
    exec(
        "from __future__ import annotations\n"
        + ast.unparse(
            ast.ClassDef(name="Callbacks", bases=[], keywords=[], body=body, decorator_list=[])
        ),
        ns,
    )
    node = ns["Callbacks"]()
    calls = []
    node._control_lock = threading.RLock()
    node._control_epoch = 0
    node._motion_reset_pending = False
    node._planning_invalidation_pending = False
    node._pending_mode = None
    node._next_mode_request_id = 0
    node._mode_result = "idle"
    node._planning_executor = SimpleNamespace(is_alive=True, close=lambda **kw: True)

    node._stop_requested = threading.Event()
    node._safety_trip_pending = threading.Event()
    node.get_logger = lambda: SimpleNamespace(error=lambda _: None)
    node._stop_reason = None
    node._web_server = None
    node._control_period_s = 0.05
    node._hal_closed = False
    node._shutting_down = threading.Event()
    node._watchdog_timeout_s = 0.3
    node._watchdog_deadline_s = time.monotonic() + 0.3
    node._last_tick_s = time.monotonic() - node._control_period_s
    node._latest_plan = "old"
    node._last_cmd = MOVE
    node._manual = SimpleNamespace(auto_enabled=auto, current_cmd=lambda _: MOVE)
    node._manual.set_auto = lambda value: setattr(node._manual, "auto_enabled", value)
    node._world_model = SimpleNamespace(
        own_pose=lambda _: pose,
        peer_pose=lambda _: None,
        cubes_by_color=lambda *a: (),
        all_cubes=lambda _: (),
        has_virtual_event=lambda *a: False,
    )
    node._hal = SimpleNamespace(
        stop=lambda _: calls.append("stop"),
        drive=lambda *a, **k: calls.append("drive"),
        tick=lambda _: calls.append("tick"),
        line=lambda: True,
    )
    node._traffic = SimpleNamespace(
        reset=lambda: None,
        evaluate=lambda *a, **k: SimpleNamespace(must_wait=False, evasion_cmd=None),
    )
    node._peer_plan = None
    node._heartbeat = None
    node._zone_client = SimpleNamespace(
        is_granted=lambda *a: False, is_ready_to_enter=lambda *a: False
    )

    def step(*a):
        calls.append("fsm")
        return SimpleNamespace(
            plan="plan",
            cmd=MOVE,
            cmd_raw=MOVE,
            stall_reason="none",
            pose_source="camera",
            allow_border_crossing=False,
            allow_line_escape=True,
            want_zone=False,
            release_zone=False,
            delivered_color=None,
        )

    node._fsm = SimpleNamespace(
        state="STOPPED", step=step, reset_motion=lambda: None,
        invalidate_planning=lambda: None, execution_revoked=False, planning_status=None,
        rearm_execution=lambda *a, **k: SimpleNamespace(status=RearmStatus.NOT_REVOKED),
    )
    node._sync_zone_protocol = lambda *a, **kw: None
    return node, calls


@pytest.mark.parametrize("auto", [True, False])
def test_should_latch_before_planner_or_manual_drive_when_pose_is_missing(auto):
    node, calls = make_node(auto=auto)
    node._on_control_tick()
    assert calls == ["stop"]
    assert node._stop_requested.is_set()
    assert not node._manual.auto_enabled
    assert node._latest_plan is None
    assert node._last_cmd is ZERO


def test_should_remain_stopped_when_pose_recovers_without_explicit_rearm():
    node, calls = make_node()
    node._on_control_tick()
    node._world_model.own_pose = lambda _: POSE
    node._on_control_tick()
    node._on_control_tick()
    assert "drive" not in calls
    assert not node._manual.auto_enabled


@pytest.mark.parametrize("auto", [True, False])
def test_should_reject_rearm_when_pose_is_missing(auto):
    node, calls = make_node()
    with pytest.raises(PermissionError):
        node._on_web_mode(auto)
    assert node._stop_requested.is_set()
    assert not node._manual.auto_enabled
    assert "drive" not in calls


def test_should_stop_line_escape_when_pose_is_lost_after_planning():
    node, calls = make_node()
    assert node._drive_if_current(MOVE, time.monotonic(), epoch=0, allow_line_escape=True) is False
    assert calls == ["stop"]


def test_should_stop_when_pose_is_nonfinite():
    node, calls = make_node(pose=SimpleNamespace(x_m=float("nan"), y_m=0.2, theta_rad=0.0))
    node._on_control_tick()
    assert calls == ["stop"]


def test_should_not_drive_during_rearm_when_pose_is_valid():
    node, calls = make_node(pose=POSE)
    node._on_web_stop()
    node._on_web_mode(False)
    assert node._stop_requested.is_set()
    node._on_control_tick()
    assert not node._stop_requested.is_set()
    assert calls == ["stop", "stop", "stop"]


def test_should_retry_zero_when_latched():
    node, calls = make_node()
    node._on_web_stop()
    node._on_watchdog_tick()
    assert calls == ["stop", "stop"]


def test_should_invalidate_http_generation_when_pose_is_lost():

    node, calls = make_node(pose=POSE)
    gate = mod.StopGate(
        on_stop=node._on_web_stop,
        on_mode=node._on_web_mode,
        on_cmd=lambda *v: calls.append("manual"),
    )
    gate.mode(True, gate.status()["control_token"])
    old = gate.status()["control_token"]
    node._web_server = SimpleNamespace(
        latch_stop=gate.stop, complete_mode=gate.complete_mode
    )
    node._on_control_tick()
    node._world_model.own_pose = lambda _: None
    node._on_control_tick()
    assert gate.status()["stop_latched"]
    node._world_model.own_pose = lambda _: POSE
    with pytest.raises(PermissionError):
        gate.mode(True, old)
    with pytest.raises(PermissionError):
        gate.command(1, 0, 0, token=old)
    node._on_control_tick()
    assert "drive" not in calls


def test_should_not_drive_when_pose_expires_waiting_for_lock():
    node, calls = make_node(pose=POSE)
    checked = threading.Event()
    current = [POSE]

    def pose(_):
        checked.set()
        return current[0]

    node._world_model.own_pose = pose
    node._control_lock.acquire()
    thread = threading.Thread(
        target=lambda: node._drive_if_current(MOVE, time.monotonic(), epoch=0)
    )
    thread.start()
    # Baseline checks before acquiring lock. Correct implementation checks after it.
    checked.wait(0.15)
    current[0] = None
    node._control_lock.release()
    thread.join(2)
    assert not thread.is_alive()
    assert "drive" not in calls
    assert node._stop_requested.is_set()


@pytest.mark.parametrize("error_type", [OSError, RuntimeError])
def test_should_retry_without_killing_timer_when_stop_io_fails(error_type):
    node, calls = make_node()
    failures = [True]

    def stop(_):
        calls.append("stop")
        if failures[0]:
            raise error_type("injected wheel I/O failure")

    node._hal.stop = stop
    node._on_control_tick()
    assert node._stop_requested.is_set()
    node._on_watchdog_tick()
    failures[0] = False
    node._on_watchdog_tick()
    assert calls == ["stop", "stop", "stop"]
    assert "drive" not in calls


def test_should_reject_rearm_when_internal_safety_trip_is_pending():
    node, calls = make_node(pose=POSE)
    node._safety_trip_pending = threading.Event()
    node._safety_trip_pending.set()
    with pytest.raises(PermissionError):
        node._on_web_mode(True)
    assert node._stop_requested.is_set()
    assert not node._manual.auto_enabled


@pytest.mark.parametrize("auto", [True, False])
def test_should_drive_when_observation_is_fresh_and_mode_is_enabled(auto):
    node, calls = make_node(auto=auto, pose=POSE)

    node._on_control_tick()

    assert calls[-1] == "drive"
    assert not node._stop_requested.is_set()


def test_should_reject_old_tick_when_stop_was_explicitly_rearmed():
    node, calls = make_node(pose=POSE)
    old_epoch = node._control_epoch
    node._on_web_stop()
    node._on_web_mode(True)

    accepted = node._drive_if_current(MOVE, time.monotonic(), epoch=old_epoch)

    assert not accepted
    assert "drive" not in calls


def test_should_reject_rearm_when_zero_write_fails():
    node, calls = make_node(pose=POSE)

    def fail(_):
        raise OSError("Injected zero failure")

    node._hal.stop = fail

    with pytest.raises(OSError):
        node._on_web_mode(True)

    assert node._stop_requested.is_set()
    assert not node._manual.auto_enabled
    assert "drive" not in calls


@pytest.mark.parametrize("error_type", [OSError, RuntimeError])
def test_should_latch_and_retry_when_active_watchdog_fails(error_type):
    node, calls = make_node(pose=POSE)
    gate = mod.StopGate(
        on_stop=node._on_web_stop,
        on_mode=node._on_web_mode,
        on_cmd=lambda *values: None,
    )
    token = gate.mode(True, gate.status()["control_token"])["control_token"]
    node._web_server = SimpleNamespace(
        latch_stop=gate.stop, complete_mode=gate.complete_mode
    )
    node._on_control_tick()

    def fail(_):
        raise error_type("Injected watchdog read failure")

    node._hal.tick = fail

    node._on_watchdog_tick()
    node._on_watchdog_tick()

    assert node._stop_requested.is_set()
    assert not node._manual.auto_enabled
    assert calls == ["stop", "stop", "stop", "stop"]
    assert gate.status()["stop_latched"]
    with pytest.raises(PermissionError):
        gate.mode(True, token)


def test_should_restart_cycle_clock_and_ramp_after_long_stop(monkeypatch):
    node, calls = make_node(pose=POSE)
    clock = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    node._last_tick_s = 40.0
    resets = []
    node._fsm.reset_motion = lambda: resets.append(True)
    node._on_web_stop()
    node._on_web_mode(True)
    node._on_control_tick()
    old_step = node._fsm.step
    elapsed = []

    def step(world, inputs):
        elapsed.append(inputs.dt_s)
        return old_step(world, inputs)

    node._fsm.step = step
    clock[0] += 0.05
    node._on_control_tick()
    assert elapsed == pytest.approx([0.05])
    assert resets
    assert calls[-1] == "drive"

@pytest.mark.parametrize("elapsed_s,previous_dt_s", [(0.104, 0.05), (0.03, 0.02)])
def test_should_latch_when_planning_exceeds_validated_control_horizon(
    monkeypatch, elapsed_s, previous_dt_s
):
    clock = [1.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    node, calls = make_node(pose=POSE)
    node._control_period_s = 0.05
    node._last_tick_s = clock[0] - previous_dt_s
    old_step = node._fsm.step

    def delayed_step(*args):
        clock[0] += elapsed_s
        return old_step(*args)

    node._fsm.step = delayed_step
    node._on_control_tick()
    assert "drive" not in calls
    assert node._stop_requested.is_set()
    assert node._stop_reason.value == "CONTROL_DEADLINE"
    assert node._motion_reset_pending
    node._on_control_tick()
    assert "drive" not in calls


def test_should_stamp_accepted_drive_at_actuation_not_planning_start(monkeypatch):
    clock = [1.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    node, _ = make_node(pose=POSE)
    node._control_period_s = 0.05
    node._last_tick_s = 0.95
    old_step = node._fsm.step
    stamps = []
    node._hal.drive = lambda cmd, stamp, **kwargs: stamps.append(stamp)

    def delayed_step(*args):
        clock[0] += 0.01
        return old_step(*args)

    node._fsm.step = delayed_step
    node._on_control_tick()
    assert stamps == [1.01]
    assert not node._stop_requested.is_set()


def test_should_preserve_operator_stop_reason_when_delayed_planner_returns(monkeypatch):
    clock = [1.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    node, calls = make_node(pose=POSE)
    node._control_period_s = 0.05
    node._last_tick_s = 0.95
    old_step = node._fsm.step

    def delayed_step(*args):
        node._on_web_stop()
        clock[0] += 0.104
        return old_step(*args)

    node._fsm.step = delayed_step
    node._on_control_tick()
    assert "drive" not in calls
    assert node._stop_reason is SafetyStopReason.OPERATOR

@pytest.mark.parametrize("deadline", [float("nan"), float("inf"), 0.5])
def test_should_fail_closed_for_invalid_or_expired_nonzero_deadline(monkeypatch, deadline):
    monkeypatch.setattr(time, "monotonic", lambda: 1.0)
    node, calls = make_node(pose=POSE)
    assert not node._drive_if_current(MOVE, 1.0, epoch=0, valid_until_s=deadline)
    assert "drive" not in calls
    assert node._stop_reason is SafetyStopReason.CONTROL_DEADLINE


def test_should_allow_zero_even_after_calculation_deadline(monkeypatch):
    monkeypatch.setattr(time, "monotonic", lambda: 1.0)
    node, calls = make_node(pose=POSE)
    assert node._drive_if_current(ZERO, 0.5, epoch=0, valid_until_s=0.55)
    assert calls == ["drive"]
    assert not node._stop_requested.is_set()


def test_should_apply_stop_while_planner_is_blocked_and_reject_its_late_output():
    node, calls = make_node(pose=POSE)
    entered = threading.Event()
    release = threading.Event()
    old_step = node._fsm.step

    def blocked_step(*args):
        entered.set()
        assert release.wait(2.0)
        return old_step(*args)

    node._fsm.step = blocked_step
    worker = threading.Thread(target=node._on_control_tick)
    worker.start()
    try:
        assert entered.wait(2.0)
        node._on_web_stop()
        assert calls == ["stop"]
    finally:
        release.set()
        worker.join(2.0)
    assert not worker.is_alive()
    assert "drive" not in calls
    assert node._stop_reason is SafetyStopReason.OPERATOR


def test_should_latch_watchdog_and_zero_before_reading_line_at_deadline(monkeypatch):
    monkeypatch.setattr(time, "monotonic", lambda: 1.3)
    node, calls = make_node(pose=POSE)
    node._watchdog_deadline_s = 1.3
    node._hal.tick = lambda _: pytest.fail("Expiry must precede sensor tick")
    node._on_watchdog_tick()
    assert node._stop_requested.is_set()
    assert node._stop_reason.value == "WATCHDOG"
    assert calls == ["stop"]


def test_should_not_close_hal_when_watchdog_cannot_join():
    node, calls = make_node(pose=POSE)
    node._watchdog_worker = SimpleNamespace(close=lambda **kwargs: False)
    node._hal.close = lambda: calls.append("close")
    with pytest.raises(RuntimeError, match="refusing concurrent close"):
        node.shutdown_hal()
    assert node._shutting_down.is_set()
    assert node._stop_requested.is_set()
    assert "close" not in calls


def test_should_not_touch_closed_hal_from_stop_rearm_or_late_planner():
    node, calls = make_node(pose=POSE)
    node._watchdog_worker = SimpleNamespace(close=lambda **kwargs: True)
    node._hal.close = lambda: calls.append("close")
    node.shutdown_hal()
    node._on_web_stop()
    assert not node._drive_if_current(MOVE, time.monotonic(), epoch=0)
    with pytest.raises(PermissionError, match="shutting down"):
        node._on_web_mode(True)
    assert calls == ["close"]


def test_should_zero_real_hal_while_planner_is_blocked_then_reject_late_result(monkeypatch):

    clock = [1.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    node, calls = make_node(pose=POSE)
    node._last_tick_s = 0.95
    motors, stopped = install_real_hal(node, clock)
    cmd = VelocityCmd(vx_mps=0.1, vy_mps=0.0, wz_radps=0.0)
    assert node._drive_if_current(cmd, 1.0, epoch=0)
    assert any(duty != 0.0 for duty in motors.duties.values())
    entered = threading.Event()
    release = threading.Event()
    old_step = node._fsm.step

    def blocked_step(*args):
        entered.set()
        assert release.wait(2.0)
        return old_step(*args)

    node._fsm.step = blocked_step
    planner = threading.Thread(target=node._on_control_tick)
    worker = WatchdogWorker(node._on_watchdog_tick, on_error=lambda error: None)
    planner.start()
    worker.start()
    try:
        assert entered.wait(1.0)
        clock[0] = 1.3
        assert stopped.wait(1.0)
        assert all(duty == 0.0 for duty in motors.duties.values())
        assert node._stop_requested.is_set()
        assert node._stop_reason is SafetyStopReason.WATCHDOG
        assert planner.is_alive()
    finally:
        release.set()
        planner.join(1.0)
        assert worker.close(timeout_s=1.0)
    assert all(duty == 0.0 for duty in motors.duties.values())
    assert not node._manual.auto_enabled
    assert "drive" not in calls


def install_real_hal(node, clock):
    motors = FakeMotors(MotorHardwareConfig())
    node._hal = HalGuard(motors, FakeLineSensor(LineSensorConfig()), HalGuardConfig())
    stopped = threading.Event()
    original_stop = motors.stop

    def stop():
        original_stop()
        if clock[0] >= 1.3:
            stopped.set()

    motors.stop = stop
    return motors, stopped


def test_should_recompute_watchdog_wait_after_sensor_io(monkeypatch):
    clock = [1.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    node, _ = make_node(pose=POSE)
    node._watchdog_deadline_s = 1.3
    node._hal.tick = lambda _: clock.__setitem__(0, 1.29)
    assert node._on_watchdog_tick() == pytest.approx(0.01)


@pytest.mark.parametrize("cmd", [MOVE, VelocityCmd(0.0, 0.0, 0.1)])
def test_should_accept_real_linear_and_angular_commands(monkeypatch, cmd):
    monkeypatch.setattr(time, "monotonic", lambda: 1.0)
    node, calls = make_node(pose=POSE)
    assert node._drive_if_current(cmd, 1.0, epoch=0)
    assert calls == ["drive"]


def test_should_reject_rearm_after_watchdog_without_fresh_token(monkeypatch):
    clock = [1.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    node, calls = make_node(pose=POSE)
    gate = mod.StopGate(
        on_stop=node._on_web_stop,
        on_mode=node._on_web_mode,
        on_cmd=lambda *args: None,
    )
    token = gate.mode(True, gate.status()["control_token"])["control_token"]
    node._web_server = SimpleNamespace(
        latch_stop=gate.stop, complete_mode=gate.complete_mode
    )
    node._on_control_tick()
    clock[0] = 1.3
    assert node._on_watchdog_tick() > 0.0
    assert node._watchdog_deadline_s is None
    assert node._stop_reason is SafetyStopReason.WATCHDOG
    with pytest.raises(PermissionError):
        gate.mode(True, token)
    node._on_control_tick()
    assert "drive" not in calls


def test_should_reject_motion_when_shutdown_races_with_rearm(monkeypatch):
    monkeypatch.setattr(time, "monotonic", lambda: 1.0)
    node, calls = make_node(pose=POSE)

    def pose(_):
        node._shutting_down.set()
        return POSE

    node._world_model.own_pose = pose
    with pytest.raises(PermissionError, match="shutting down"):
        node._on_web_mode(True)
    assert not node._drive_if_current(MOVE, 1.0, epoch=node._control_epoch)
    assert "drive" not in calls
