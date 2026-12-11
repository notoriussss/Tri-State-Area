"""Current-observation admission is explicit, fresh and control-owner scoped."""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from fleet_core.constants import CAMERA_TIMEOUT_S, CubeColor, PlannerState
from fleet_core.navigation import NavigationConfig
from fleet_core.planner_broker import TransitQuery
from fleet_core.planner_dispatcher import execute_planning_request
from fleet_core.planner_gateway import PlanningGateway
from fleet_core.planner_process import ExecutionOutcome, ExecutionStatus
from fleet_core.planning_semantics import current_observation_semantically_equal
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_core.types import (
    ZERO_VELOCITY_CMD,
    CubeObservation,
    PlanSnapshot,
    Pose2D,
    RobotObservation,
    WorldSnapshot,
)
from fleet_core.world_model import WorldModel, WorldModelConfig


class Executor:
    def __init__(self):
        self.requests = []
        self.ready = None

    def submit(self, request):
        self.requests.append(request)
        return True

    def poll(self):
        ready, self.ready = self.ready, None
        return ready

    def cancel(self):
        pass

    def invalidate(self):
        pass

    def complete(self):
        self.ready = ExecutionOutcome(
            ExecutionStatus.RESULT, execute_planning_request(self.requests[0])
        )


def world(now, *, own=True):
    model = WorldModel(WorldModelConfig("phineas", "ferb"))
    model.update_world(
        WorldSnapshot(
            now,
            (CubeObservation(1, CubeColor.BLUE, 0.52, 0.48, 1),),
            (RobotObservation("phineas", 0.22, 0.5, 0, 1),) if own else (),
        )
    )
    return model


def machine():
    config = replace(
        default_state_machine_config("phineas"),
        planning_current_observation_enabled=True,
        planning_compute_timeout_s=2.0,
    )
    executor = Executor()
    return CollectorStateMachine(config, planning_gateway=PlanningGateway(executor)), executor


def test_should_admit_long_result_only_against_fresh_identical_observations():
    fsm, executor = machine()
    for index in range(28):
        now = index * 0.05
        out = fsm.step(world(now), CycleInputs(now, 0.05, False))
        assert out.cmd == ZERO_VELOCITY_CMD
    assert len(executor.requests) == 1
    captured = executor.requests[0]
    assert captured.deadline_s == 2.0
    assert captured.scene.query.now_s == 0
    assert captured.scene.robots == world(0).fresh_snapshot(0).robots
    assert captured.validation_context.peer_state == "never_seen_policy"
    assert captured.validation_context.configuration == (fsm._config, world(0).config)
    executor.complete()
    fsm.step(world(1.4), CycleInputs(1.4, 0.05, False))
    assert fsm.target_cube_id == 1
    assert executor.requests[0] is captured
    assert captured.observed_at_s == 0


@pytest.mark.parametrize("fault", ["no_vision", "lost_pose", "stop"])
def test_should_reject_late_result_after_observation_loss_or_stop(fault):
    fsm, executor = machine()
    old = world(0)
    fsm.step(old, CycleInputs(0, 0.05, False))
    if fault == "stop":
        fsm.invalidate_planning()
    executor.complete()
    current = old if fault == "no_vision" else world(1.4, own=fault != "lost_pose")
    out = fsm.step(current, CycleInputs(1.4, 0.05, False))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert fsm.target_cube_id is None


def test_should_keep_default_compute_and_source_freshness_unchanged():
    config = default_state_machine_config("phineas")
    assert not config.planning_current_observation_enabled
    assert config.planning_compute_timeout_s == CAMERA_TIMEOUT_S
    with pytest.raises(ValueError):
        replace(config, planning_compute_timeout_s=2.0)


@pytest.mark.parametrize("timeout", [0, -1, float("inf"), float("nan")])
def test_should_reject_invalid_explicit_compute_budget(timeout):
    with pytest.raises(ValueError):
        replace(
            default_state_machine_config("phineas"),
            planning_current_observation_enabled=True,
            planning_compute_timeout_s=timeout,
        )


def test_should_keep_robot_confidence_jitter_out_of_geometric_request_identity():
    fsm, executor = machine()
    for index in range(28):
        now = index * 0.05
        model = world(now)
        raw = model.fresh_snapshot(now)
        confidence = 0.95 if index % 2 else 0.96
        model.update_world(
            replace(
                raw,
                robots=(
                    replace(raw.robots[0], confidence=confidence),
                    RobotObservation("ferb", 0.95, 0.15, 0, confidence),
                ),
            )
        )
        fsm.step(model, CycleInputs(now, 0.05, False))
    assert len(executor.requests) == 1
    assert executor.requests[0].scene.robots[0].confidence == 0.96
    assert executor.requests[0].validation_context.peer_state == "observed"
    executor.complete()
    model.update_world(replace(model.fresh_snapshot(1.4), received_at_s=1.4))
    fsm.step(model, CycleInputs(1.4, 0.05, False))
    assert fsm.target_cube_id == 1


def test_should_retain_peer_occupancy_when_current_peer_confidence_is_lost():
    fsm, executor = machine()
    initial = world(0)
    raw = initial.fresh_snapshot(0)
    initial.update_world(
        replace(raw, robots=(*raw.robots, RobotObservation("ferb", 0.95, 0.15, 0, 0.95)))
    )
    fsm.step(initial, CycleInputs(0, 0.05, False))
    latest = world(0.05)
    raw = latest.fresh_snapshot(0.05)
    latest.update_world(
        replace(raw, robots=(*raw.robots, RobotObservation("ferb", 0.95, 0.15, 0, 0.1)))
    )
    current = fsm._current_planning_observation(
        replace(executor.requests[0].scene.query, now_s=0.05),
        world_model=latest,
        now_s=0.05,
        peer_plan=None,
    )
    assert current.context.peer_state == "retained"
    assert len(current.scene.robots) == 1
    assert current.context.peer_pose == executor.requests[0].validation_context.peer_pose
    assert (
        current.context.peer_occupancy[0][2]
        > (executor.requests[0].validation_context.peer_occupancy[0][2])
    )
    assert latest.fresh_snapshot(0.05).robots[-1].confidence == 0.1


def test_should_change_generation_for_returned_phase_and_cursor_waypoint():

    fsm, _ = machine()
    fsm._sync_planning_phase()
    first = fsm._planning_phase_generation
    for state in (PlannerState.GO_TO_APPROACH, PlannerState.IDLE):
        fsm._state = state
        fsm._make_output(cmd=ZERO_VELOCITY_CMD, now_s=0)
    assert fsm._planning_phase_generation == first + 2
    fsm._reapproach_cursor = SimpleNamespace(stage_index=3, waypoint_index=0)
    fsm._sync_planning_phase()
    before = fsm._planning_phase_generation
    fsm._reapproach_cursor.waypoint_index = 1
    fsm._sync_planning_phase()
    assert fsm._planning_phase_generation == before + 1


@pytest.mark.parametrize("change", ["phase_return", "configuration", "peer_motion"])
def test_should_reject_completed_payload_after_context_changes(change):
    fsm, executor = machine()
    fsm.step(world(0), CycleInputs(0, 0.05, False))
    captured = executor.requests[0]
    current = world(1.4)
    if change == "phase_return":
        for phase in (PlannerState.GO_TO_APPROACH, PlannerState.IDLE):
            fsm._state = phase
            fsm._make_output(cmd=ZERO_VELOCITY_CMD, now_s=0.5)
    elif change == "configuration":
        fsm._config = replace(fsm._config, recover_backup_m=0.13)
    else:
        raw = current.fresh_snapshot(1.4)
        current.update_world(
            replace(raw, robots=(*raw.robots, RobotObservation("ferb", 0.95, 0.15, 0, 1)))
        )
    executor.complete()
    out = fsm.step(current, CycleInputs(1.4, 0.05, False))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert fsm.target_cube_id is None
    assert executor.requests[0] is captured


def test_should_stop_after_own_confidence_crosses_filter_threshold():
    fsm, executor = machine()
    fsm.step(world(0), CycleInputs(0, 0.05, False))
    current = world(0.05)
    raw = current.fresh_snapshot(0.05)
    current.update_world(replace(raw, robots=(replace(raw.robots[0], confidence=0.1),)))
    executor.complete()
    out = fsm.step(current, CycleInputs(0.05, 0.05, False))
    assert out.state == PlannerState.STOPPED
    assert out.cmd == ZERO_VELOCITY_CMD
    assert fsm.target_cube_id is None


def test_should_capture_current_tick_peer_intent_for_route_queries():

    fsm, _ = machine()
    peer = PlanSnapshot("ferb", PlannerState.PARKED, 0, Pose2D(0.95, 0.15, 0), (), 0)
    model = world(0)
    raw = model.fresh_snapshot(0)
    model.update_world(
        replace(raw, robots=(*raw.robots, RobotObservation("ferb", 0.95, 0.15, 0, 1)))
    )
    fsm.step(model, CycleInputs(0, 0.05, False, peer_plan=peer))
    query = TransitQuery((0.22, 0.5), (0.3, 0.5), (), NavigationConfig())
    observation = fsm._current_planning_observation(
        query, world_model=model, now_s=0, peer_plan=None
    )
    assert observation.scene.peer_plan is peer
    assert observation.context.peer_plan_fresh


def test_should_not_normalize_invalid_or_below_standard_threshold_robot_confidence():
    fsm, executor = machine()
    fsm.step(world(0), CycleInputs(0, 0.05, False))
    original = executor.requests[0].scene
    for confidence in (0.1, 1.1):
        changed = replace(original, robots=(replace(original.robots[0], confidence=confidence),))
        assert not current_observation_semantically_equal(original, changed)
    assert original.robots[0].confidence == 1
