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

ROOT = Path(__file__).resolve().parents[1] / "fleet_ros"
ZERO = SimpleNamespace(vx_mps=0.0, vy_mps=0.0, wz_rps=0.0)
MOVE = SimpleNamespace(vx_mps=0.1, vy_mps=0.0, wz_rps=0.0)
POSE = SimpleNamespace(x_m=0.3, y_m=0.2, theta_rad=0.0)


def make_node(auto=True, pose=None):
    tree = ast.parse((ROOT / "collector_node.py").read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "CollectorNode")
    names = {
        "_on_control_tick",
        "_drive_if_current",
        "_on_web_stop",
        "_on_web_mode",
        "_on_watchdog_tick",
        "_trip_safety_stop",
        "_valid_camera_pose",
        "_try_stop",
        "_mark_safety_stop",
    }
    body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
    ns = dict(
        SafetyStopReason=SafetyStopReason,
        ERR_FRESH_POSE_REQUIRED=ERR_FRESH_POSE_REQUIRED,
        ERR_SAFETY_TRIP_PENDING=ERR_SAFETY_TRIP_PENDING,
        time=time,
        math=math,
        ZERO_VELOCITY_CMD=ZERO,
        StallReason=SimpleNamespace(NONE="none"),
        PlannerLogEventKind=SimpleNamespace(MODE="mode", POSE_LOST="pose_lost"),
        CubeColor=SimpleNamespace(RED="red"),
        VirtualSensorEvent=SimpleNamespace(NEAR_ROBOT=SimpleNamespace(value="near")),
        CycleInputs=SimpleNamespace,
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
    node._stop_requested = threading.Event()
    node._safety_trip_pending = threading.Event()
    node.get_logger = lambda: SimpleNamespace(error=lambda _: None)
    node._stop_reason = None
    node._web_server = None
    node._last_tick_s = time.monotonic()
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

    node._fsm = SimpleNamespace(state="STOPPED", step=step)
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
    assert not node._stop_requested.is_set()
    assert calls == ["stop", "stop"]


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
    node._web_server = SimpleNamespace(latch_stop=gate.stop)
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
    node._web_server = SimpleNamespace(latch_stop=gate.stop)

    def fail(_):
        raise error_type("Injected watchdog read failure")

    node._hal.tick = fail

    node._on_watchdog_tick()
    node._on_watchdog_tick()

    assert node._stop_requested.is_set()
    assert not node._manual.auto_enabled
    assert calls == ["stop", "stop", "stop"]
    assert gate.status()["stop_latched"]
    with pytest.raises(PermissionError):
        gate.mode(True, token)
