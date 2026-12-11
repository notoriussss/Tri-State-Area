"""Actual callback ownership with real core revocation; no ROS or hardware."""
import ast
import threading
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
from fleet_core.constants import CubeColor, PlannerState, SafetyStopReason
from fleet_core.execution_rearm import RearmStatus
from fleet_core.planner_broker import PlanningStatus
from fleet_core.planner_gateway import PlanningGateway
from fleet_core.state_machine import CollectorStateMachine, default_state_machine_config
from fleet_core.types import ZERO_VELOCITY_CMD, CubeObservation, RobotObservation, WorldSnapshot
from fleet_core.world_model import WorldModel, WorldModelConfig

from fleet.fleet_ros.test.test_control_safety import POSE, ROOT, make_node


def test_http_mode_only_enqueues_and_cannot_unlatch_before_owner_tick():
    node, calls = make_node(pose=POSE)
    event = node._on_web_mode(True)
    assert type(event) is int and event > 0
    assert node._stop_requested.is_set()
    assert not node._manual.auto_enabled
    assert calls == ['stop']
    node._on_control_tick()
    assert not node._stop_requested.is_set()
    assert 'drive' not in calls


def test_stop_invalidates_real_critical_core_on_owner_even_while_inhibited():
    node, calls = make_node(pose=POSE)
    node._fsm = CollectorStateMachine(default_state_machine_config('phineas'))
    node._fsm._state = PlannerState.DELIVER
    node._on_web_stop()
    assert not node._fsm.execution_revoked
    node._on_control_tick()
    assert node._fsm.execution_revoked
    assert 'drive' not in calls


def test_new_stop_discards_queued_rearm_without_owner_enable():
    node, calls = make_node(pose=POSE)
    node._on_web_mode(True)
    node._on_web_stop()
    node._on_control_tick()
    assert node._stop_requested.is_set()
    assert not node._manual.auto_enabled
    assert 'drive' not in calls


def test_worker_death_latches_without_fsm_search_or_drive():
    node, calls = make_node(pose=POSE)
    node._planning_executor.is_alive = False
    node._on_control_tick()
    assert node._stop_requested.is_set()
    assert node._stop_reason.value == 'PLANNER_UNAVAILABLE'
    assert calls == ['stop']


def test_new_stop_during_owner_preparation_cannot_commit_rearm():
    node, calls = make_node(pose=POSE)

    def rearm(*args, **kwargs):
        node._on_web_stop()
        return SimpleNamespace(status=RearmStatus.READY)

    node._fsm.rearm_execution = rearm
    node._on_web_mode(True)
    node._on_control_tick()
    assert node._stop_requested.is_set()
    assert not node._manual.auto_enabled
    assert 'drive' not in calls


def test_actual_core_and_gateway_pending_worker_emit_only_zero(monkeypatch):
    clock = 1.0
    monkeypatch.setattr(time, 'monotonic', lambda: clock)
    requests, commands = [], []
    executor = SimpleNamespace(
        is_alive=True, submit=lambda req: requests.append(req) or True,
        poll=lambda: None, cancel=lambda: None, invalidate=lambda: None,
    )
    node, calls = make_node(pose=POSE)
    node._planning_executor = executor
    node._fsm = CollectorStateMachine(
        default_state_machine_config('phineas'), planning_gateway=PlanningGateway(executor)
    )
    world = WorldModel(WorldModelConfig('phineas', 'ferb'))
    world.update_world(WorldSnapshot(clock, (CubeObservation(1, CubeColor.BLUE, .52, .48, 1),),
                                    (RobotObservation('phineas', .22, .50, 0, 1),)))
    node._world_model = world
    node._hal.line = lambda: False
    node._hal.drive = lambda cmd, *args, **kwargs: commands.append(cmd)
    node._on_control_tick()
    assert len(requests) == 1
    assert commands == [ZERO_VELOCITY_CMD]
    node._on_web_stop()
    node._on_control_tick()
    assert commands == [ZERO_VELOCITY_CMD]


@pytest.mark.parametrize("start_fails,close_fails", [(True, False), (True, True), (False, False)])
def test_actual_constructor_starts_before_interfaces_or_cleans_failure(start_fails, close_fails):
    """Executes the real constructor AST with fake interfaces, never ROS or GPIO."""

    tree = ast.parse((ROOT / 'collector_node.py').read_text())
    source = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'CollectorNode')
    body = [n for n in source.body if isinstance(n, ast.FunctionDef)
            and n.name in {
                '__init__', '_initialize_control_state', '_start_runtime',
                '_start_planner', '_try_stop',
            }]
    executor = MagicMock()
    order = []
    executor.start.side_effect = (RuntimeError('spawn failed') if start_fails
                                  else lambda: order.append('process_start'))
    if close_fails:
        executor.close.side_effect = AssertionError('process never started')
    hal = MagicMock()

    class Base:
        def __init__(self, name):
            pass

    ns = dict(Base=Base, threading=threading, time=time, NODE_NAME='collector',
              SafetyStopReason=SafetyStopReason, ZERO_VELOCITY_CMD=ZERO_VELOCITY_CMD,
              ProcessPlanningExecutor=lambda: executor, PlanningGateway=PlanningGateway,
              CollectorStateMachine=CollectorStateMachine)
    for name in ('WorldModel', 'WorldModelConfig', 'TrafficCoordinator', 'TrafficConfig',
                 'ZoneHeartbeat', 'ZoneClient', 'ManualControlState', 'ManualControlConfig'):
        ns[name] = lambda *args, **kwargs: SimpleNamespace()
    cls = ast.ClassDef(name='Collector', bases=[ast.Name(id='Base', ctx=ast.Load())],
                      keywords=[], body=body, decorator_list=[])
    exec('from __future__ import annotations\n' + ast.unparse(cls), ns)
    collector = ns['Collector']
    collector._declare_all_parameters = lambda self: None
    collector.get_parameter = lambda self, name: SimpleNamespace(value={
        'robot_name':'phineas', 'peer_name':'ferb'
    }.get(name, .3))
    collector._build_fsm_config = lambda self: default_state_machine_config('phineas')
    collector._build_hal_guard = lambda self: hal
    collector.get_logger = lambda self: SimpleNamespace(
        error=lambda message: None, info=lambda message: None
    )
    collector._build_web_server = lambda self: order.append('web')
    collector._create_ros_interfaces = lambda self: order.append('interfaces')
    collector._create_timers = lambda self: order.append('timers')
    collector._start_watchdog = lambda self: order.append('watchdog')
    if start_fails:
        with pytest.raises(RuntimeError, match='spawn failed'):
            collector()
        executor.close.assert_called_once()
        hal.stop.assert_called_once()
        hal.close.assert_called_once()
        assert not order
    else:
        node = collector()
        assert order == ['process_start', 'web', 'interfaces', 'timers', 'watchdog']
        assert node._fsm._planning_gateway is not None
        executor.close.assert_not_called()
        hal.drive.assert_not_called()
    executor.start.assert_called_once()


def test_planner_failure_result_cannot_drive_even_when_process_still_alive():
    """Transport/query failure is not a geometrically unreachable mission."""
    node, calls = make_node(pose=POSE)
    node._fsm.planning_status = PlanningStatus.FAILED
    node._on_control_tick()
    assert node._stop_requested.is_set()
    assert node._stop_reason.value == 'PLANNER_UNAVAILABLE'
    assert 'drive' not in calls


def test_shutdown_closes_worker_outside_control_lock():
    """Pure-worker join is never performed while holding the HAL/control lock."""
    node, calls = make_node(pose=POSE)
    node._watchdog_worker = SimpleNamespace(close=lambda **kwargs: True)
    node._hal.close = lambda: calls.append('hal_close')

    def close():
        assert not node._control_lock._is_owned()
        calls.append('worker_close')
        return True

    node._planning_executor.close = close
    node.shutdown_hal()
    assert calls == ['hal_close', 'worker_close']


def test_real_critical_rearm_keeps_zero_acceptance_and_zone_intent(monkeypatch):
    """Owner reconstructs actual critical core state without skipping either zero tick."""
    monkeypatch.setattr(time, 'monotonic', lambda: 1.0)
    node, calls = make_node(pose=POSE)
    executor = SimpleNamespace(
        is_alive=True, submit=lambda request: True, poll=lambda: None,
        cancel=lambda: None, invalidate=lambda: None,
    )
    node._planning_executor = executor
    node._fsm = CollectorStateMachine(
        default_state_machine_config('phineas'), planning_gateway=PlanningGateway(executor)
    )
    node._fsm._state = PlannerState.DELIVER
    node._fsm._target_cube_id = 1
    world = WorldModel(WorldModelConfig('phineas', 'ferb'))
    world.update_world(WorldSnapshot(1.0, (CubeObservation(1, CubeColor.BLUE, .861, .355, 1),),
                                    (RobotObservation('phineas', .75, .355, 0, 1),)))
    node._world_model = world
    node._hal.line = lambda: False
    node._zone_client.is_granted = lambda *args: True
    node._zone_client.is_ready_to_enter = lambda *args: True
    commands, leases = [], []
    node._hal.drive = lambda cmd, *args, **kwargs: commands.append(cmd)
    node._sync_zone_protocol = lambda want, release, color, **kwargs: leases.append(
        (want, release, color)
    )
    node._on_web_stop()
    node._on_control_tick()
    assert node._fsm.execution_revoked
    assert leases[-1] == (True, False, None)
    node._on_web_mode(True)
    node._on_control_tick()
    assert not node._fsm.execution_revoked
    assert commands == []
    node._on_control_tick()
    assert commands == [ZERO_VELOCITY_CMD]
    assert leases[-1] == (True, False, None)


def test_owner_sensor_failure_rejects_pending_mode_and_remains_inhibited():
    node, calls = make_node(pose=POSE)
    node._on_web_mode(True)

    def fail():
        raise OSError('line read failed')

    node._hal.line = fail
    node._on_control_tick()
    assert node._stop_requested.is_set()
    assert not node._manual.auto_enabled
    assert 'drive' not in calls
