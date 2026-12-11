"""Ensures deferred planning never acts like a completed or parked mission."""

from dataclasses import replace

import pytest
from fleet_core.constants import CubeColor, DEFAULT_PARK_UPPER_XY, PlannerState, PushMode
from fleet_core.navigation import NavigationConfig, PushPlan
from fleet_core.planner_broker import (
    CooperativeHoldQuery,
    OrientedIngressQuery,
    PlanningKind,
    PlanningStatus,
    TransitQuery,
)
from fleet_core.planner_dispatcher import execute_planning_request
from fleet_core.planner_gateway import PlanningGateway
from fleet_core.planner_process import ExecutionOutcome, ExecutionStatus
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
from fleet_core.zone_client import ZoneClient, ZoneHeartbeat


class PendingExecutor:
    def __init__(self):
        self.requests = []
        self.invalidations = 0

    def submit(self, request):
        self.requests.append(request)
        return True

    def poll(self):
        return None

    def cancel(self):
        pass

    def invalidate(self):
        self.invalidations += 1


def model(now=0):
    world = WorldModel(WorldModelConfig("phineas", "ferb"))
    world.update_world(
        WorldSnapshot(
            now,
            (CubeObservation(1, CubeColor.BLUE, 0.52, 0.48, 1),),
            (RobotObservation("phineas", 0.22, 0.5, 0, 1),),
        )
    )
    return world


def test_should_keep_idle_zero_and_zone_intent_while_mission_search_is_pending(monkeypatch) -> None:
    def forbidden(*args, **kwargs):
        raise AssertionError("Search ran on the FSM owner")

    monkeypatch.setattr("fleet_core.state_machine.select_target_cube", forbidden)
    executor = PendingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(executor)
    )
    for now in (0, 0.05, 0.1):
        out = fsm.step(model(now), CycleInputs(now, 0.05, False, zone_granted=True))
        assert out.state == PlannerState.IDLE
        assert out.cmd == ZERO_VELOCITY_CMD
        assert out.want_zone and not out.release_zone
        assert out.delivered_color is None
        assert fsm.target_cube_id is None
    assert len(executor.requests) == 1
    assert executor.requests[0].scene.query.now_s == 0


def test_should_invalidate_deferred_work_when_pose_is_lost() -> None:
    executor = PendingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(executor)
    )
    world = model()
    fsm.step(world, CycleInputs(0, 0.05, False))
    out = fsm.step(world, CycleInputs(1, 0.05, False))
    assert out.state == PlannerState.STOPPED
    assert out.cmd == ZERO_VELOCITY_CMD
    assert executor.invalidations == 1


def test_should_not_consume_stage_replan_attempt_while_search_is_pending(monkeypatch) -> None:

    monkeypatch.setattr("fleet_core.state_machine.is_stage_reapproach_clear", lambda *a, **k: False)
    monkeypatch.setattr(
        "fleet_core.state_machine.is_observed_push_corridor_safe", lambda *a, **k: False
    )

    def forbidden(*args, **kwargs):
        raise AssertionError("Push search ran synchronously")

    monkeypatch.setattr("fleet_core.state_machine.plan_push", forbidden)
    executor = PendingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(executor)
    )
    fsm._state = PlannerState.PUSH
    fsm._target_cube_id = 1
    fsm._push_plan = PushPlan(PushMode.TWO_STAGE, None, ((0.52, 0.48), (0.85, 0.45)))
    world = WorldModel(WorldModelConfig("phineas", "ferb"))
    world.update_world(
        WorldSnapshot(
            0,
            (CubeObservation(1, CubeColor.BLUE, 0.52, 0.48, 1),),
            (RobotObservation("phineas", 0.409, 0.48, 0, 1),),
        )
    )
    out = fsm.step(world, CycleInputs(0, 0.05, False, zone_granted=True))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert out.state == PlannerState.PUSH
    assert out.want_zone and not out.release_zone
    assert fsm._stage_idx == 0
    assert fsm._stage_replan_attempts == 0
    assert fsm.stage_block_reason is None
    assert len(executor.requests) == 1


def test_should_retry_failed_stage_only_after_relevant_cube_geometry_changes(monkeypatch) -> None:

    monkeypatch.setattr("fleet_core.state_machine.is_stage_reapproach_clear", lambda *a, **k: False)
    monkeypatch.setattr(
        "fleet_core.state_machine.is_observed_push_corridor_safe", lambda *a, **k: False
    )
    calls = []

    def fail(*args, **kwargs):
        calls.append(args)
        return PushPlan(PushMode.UNREACHABLE, None, ())

    monkeypatch.setattr("fleet_core.state_machine.plan_push", fail)
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    fsm._state = PlannerState.PUSH
    fsm._target_cube_id = 1
    fsm._push_plan = PushPlan(PushMode.TWO_STAGE, None, ((0.52, 0.48), (0.85, 0.45)))
    world = WorldModel(WorldModelConfig("phineas", "ferb"))

    def update(now, red_x):
        world.update_world(
            WorldSnapshot(
                now,
                (
                    CubeObservation(1, CubeColor.BLUE, 0.52, 0.48, 1),
                    CubeObservation(3, CubeColor.RED, red_x, 0.1, 1),
                ),
                (RobotObservation("phineas", 0.409, 0.48, 0, 1),),
            )
        )

    update(0, 0.95)
    fsm.step(world, CycleInputs(0, 0.05, False))
    assert len(calls) == 1
    update(0.05, 0.95)
    fsm.step(world, CycleInputs(0.05, 0.05, False))
    assert len(calls) == 1
    update(0.1, 0.9)
    fsm.step(world, CycleInputs(0.1, 0.05, False))
    assert len(calls) == 2


def test_should_clear_failed_stage_scene_when_mission_is_reset() -> None:
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    fsm._stage_failed_scene = ("old",)
    fsm._stage_block_reason = "observed_stage_replan_unreachable"
    fsm._reset_to_idle(1.0)
    assert fsm._stage_failed_scene is None


@pytest.mark.parametrize("oriented", [False, True])
def test_should_defer_transit_search_without_changing_approach_phase(monkeypatch, oriented) -> None:
    executor = PendingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(executor)
    )
    fsm._state = PlannerState.GO_TO_APPROACH
    fsm._target_cube_id = 1
    fsm._push_plan = PushPlan(PushMode.DIRECT, None, ((0.85, 0.48),))
    if oriented:
        monkeypatch.setattr(
            fsm, "_prepare_target_ingress", lambda own, goal, **kwargs: (goal, kwargs["target"])
        )

    def forbidden(*args, **kwargs):
        raise AssertionError("Transit search ran on the FSM owner")

    monkeypatch.setattr("fleet_core.state_machine.plan_transit_waypoints", forbidden)
    monkeypatch.setattr("fleet_core.state_machine.plan_fixed_yaw_ingress", forbidden)
    out = fsm.step(model(), CycleInputs(0, 0.05, False, zone_granted=True))
    assert out.state == PlannerState.GO_TO_APPROACH
    assert out.cmd == ZERO_VELOCITY_CMD
    assert out.want_zone and not out.release_zone
    assert fsm.target_cube_id == 1
    assert len(executor.requests) == 1


def test_should_defer_nested_cooperative_holding_search(monkeypatch) -> None:
    def forbidden(*args, **kwargs):
        raise AssertionError("Holding search ran on the FSM owner")

    monkeypatch.setattr("fleet_core.state_machine.select_cooperative_hold", forbidden)
    executor = PendingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("ferb"), planning_gateway=PlanningGateway(executor)
    )
    world = WorldModel(WorldModelConfig("ferb", "phineas"))
    world.update_world(
        WorldSnapshot(
            0,
            (),
            (
                RobotObservation("ferb", 0.22, 0.2, 0, 1),
                RobotObservation("phineas", 0.7, 0.5, 0, 1),
            ),
        )
    )
    peer = PlanSnapshot("phineas", PlannerState.GO_TO_APPROACH, 1, Pose2D(0.5, 0.5, 0), (), 0)
    out = fsm.step(world, CycleInputs(0, 0.05, False, peer_plan=peer))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert out.state == PlannerState.WAIT
    assert len(executor.requests) == 1


class CompletingExecutor(PendingExecutor):
    def __init__(self):
        super().__init__()
        self.ready = None

    def complete_latest(self):
        self.ready = ExecutionOutcome(
            ExecutionStatus.RESULT, execute_planning_request(self.requests[-1])
        )

    def poll(self):
        ready, self.ready = self.ready, None
        return ready


def test_should_finish_holding_then_transit_without_restarting_first_query() -> None:
    executor = CompletingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("ferb"), planning_gateway=PlanningGateway(executor)
    )
    world = WorldModel(WorldModelConfig("ferb", "phineas"))
    peer = PlanSnapshot("phineas", PlannerState.GO_TO_APPROACH, 1, Pose2D(0.5, 0.5, 0), (), 0)
    for index in range(3):
        now = index * 0.05
        world.update_world(
            WorldSnapshot(
                now,
                (),
                (
                    RobotObservation("ferb", 0.22, 0.2, 0, 1),
                    RobotObservation("phineas", 0.7, 0.5, 0, 1),
                ),
            )
        )
        out = fsm.step(
            world, CycleInputs(now, 0.05, False, peer_plan=replace(peer, received_at_s=now))
        )
        if index < 2:
            assert out.cmd == ZERO_VELOCITY_CMD
            executor.complete_latest()
    assert len(executor.requests) == 2
    assert out.cmd != ZERO_VELOCITY_CMD


def test_should_not_freeze_peer_intent_across_freshness_or_geometry_change() -> None:
    pose = Pose2D(0.2, 0.2, 0)
    peer = PlanSnapshot("phineas", PlannerState.GO_TO_APPROACH, 1, pose, (), 0)
    query = CooperativeHoldQuery(pose, pose, pose, peer, (), NavigationConfig(), 0)
    stale = replace(query, now_s=10)
    changed = replace(query, peer_plan=replace(peer, target_pose=Pose2D(0.4, 0.2, 0)))
    assert CollectorStateMachine._freeze_query_clock(stale, query) == stale
    assert CollectorStateMachine._freeze_query_clock(changed, query) == changed


def test_should_clear_admitted_exact_results_on_planning_invalidation() -> None:
    executor = CompletingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(executor)
    )
    fsm.step(model(), CycleInputs(0, 0.05, False))
    executor.complete_latest()
    fsm.step(model(0.05), CycleInputs(0.05, 0.05, False))
    assert fsm._planning_results
    fsm.invalidate_planning()
    assert not fsm._planning_results


def test_should_revoke_accepted_push_before_fresh_query_after_invalidation() -> None:
    executor = PendingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(executor)
    )
    fsm._state = PlannerState.PUSH
    fsm._target_cube_id = 1
    fsm._push_plan = PushPlan(PushMode.DIRECT, None, ((0.85, 0.35),))
    world = WorldModel(WorldModelConfig("phineas", "ferb"))
    world.update_world(
        WorldSnapshot(
            0,
            (CubeObservation(1, CubeColor.BLUE, 0.52, 0.35, 1),),
            (RobotObservation("phineas", 0.409, 0.35, 0, 1),),
        )
    )
    fsm.invalidate_planning()
    out = fsm.step(world, CycleInputs(0, 0.05, False, zone_granted=True))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert out.want_zone and not out.release_zone
    assert len(executor.requests) == 1


def test_should_revoke_pending_query_when_mission_is_reset() -> None:
    executor = PendingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(executor)
    )
    fsm.step(model(), CycleInputs(0, 0.05, False))
    fsm._reset_to_idle(0.05)
    assert executor.invalidations == 1
    assert fsm._planning_scene is None


def test_should_invalidate_pose_loss_even_after_line_escape_stopped_state() -> None:
    executor = PendingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(executor)
    )
    world = model()
    fsm.step(world, CycleInputs(0, 0.05, False))
    fsm.step(world, CycleInputs(0.05, 0.05, True))
    fsm.step(world, CycleInputs(1, 0.05, False))
    assert executor.invalidations >= 1
    assert fsm._planning_scene is None
    previous = executor.invalidations
    fsm.step(world, CycleInputs(1.05, 0.05, False))
    assert executor.invalidations == previous


def test_should_keep_queued_zone_intent_during_deferred_staging_clearance() -> None:
    executor = PendingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(executor)
    )
    fsm._state = PlannerState.REQUEST_ZONE
    fsm._target_cube_id = 1
    world = WorldModel(WorldModelConfig("phineas", "ferb"))
    world.update_world(
        WorldSnapshot(
            0,
            (CubeObservation(1, CubeColor.BLUE, 0.81, 0.35, 1),),
            (RobotObservation("phineas", 0.7, 0.35, 0, 1),),
        )
    )
    peer = PlanSnapshot("ferb", PlannerState.DELIVER, 2, Pose2D(1, 0.35, 0), (), 0)
    out = fsm.step(world, CycleInputs(0, 0.05, False, peer_plan=peer, zone_ready=True))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert out.want_zone and not out.release_zone
    assert out.state == PlannerState.REQUEST_ZONE


def test_should_skip_expensive_mission_search_when_no_eligible_cube_exists() -> None:
    executor = PendingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(executor)
    )
    world = WorldModel(WorldModelConfig("phineas", "ferb"))
    world.update_world(WorldSnapshot(0, (), (RobotObservation("phineas", 0.7, 0.5, 0, 1),)))
    out = fsm.step(world, CycleInputs(0, 0.05, False))
    assert out.state == PlannerState.PARKED
    assert out.cmd == ZERO_VELOCITY_CMD
    assert len(executor.requests) == 1
    assert executor.requests[0].kind == PlanningKind.TRANSIT


@pytest.mark.parametrize("oriented", [False, True])
def test_should_reuse_accepted_transit_after_motion_with_validated_connector(
    monkeypatch, oriented
) -> None:
    executor = CompletingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(executor)
    )
    fsm._state = PlannerState.GO_TO_APPROACH
    fsm._target_cube_id = 1
    fsm._push_plan = PushPlan(PushMode.DIRECT, None, ((0.85, 0.48),))
    if oriented:
        monkeypatch.setattr(
            fsm, "_prepare_target_ingress", lambda own, goal, **kwargs: (goal, kwargs["target"])
        )
    world = model()
    fsm.step(world, CycleInputs(0, 0.05, False))
    executor.complete_latest()
    first = fsm.step(model(0.05), CycleInputs(0.05, 0.05, False))
    assert first.cmd != ZERO_VELOCITY_CMD
    moved = model(0.1)
    moved.update_world(
        WorldSnapshot(
            0.1,
            (CubeObservation(1, CubeColor.BLUE, 0.52, 0.48, 1),),
            (RobotObservation("phineas", 0.225, 0.499, 0, 1),),
        )
    )
    second = fsm.step(moved, CycleInputs(0.1, 0.05, False))
    assert second.cmd != ZERO_VELOCITY_CMD
    assert len(executor.requests) == 1


@pytest.mark.parametrize("change", ["obstacle", "blocked_connector", "border", "phase"])
def test_should_reject_reused_route_when_context_or_connector_is_invalid(change) -> None:
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    accepted = TransitQuery((0.2, 0.2), (0.8, 0.2), ((0.5, 0.5, 0.1),), NavigationConfig())
    fsm._accepted_route_query = accepted
    fsm._accepted_route = ((0.8, 0.2),)
    fsm._accepted_route_context = (fsm.state, None, 0)
    query = replace(accepted, start_xy=(0.25, 0.2))
    if change == "obstacle":
        query = replace(query, obstacles=((0.5, 0.2, 0.1),))
    elif change == "blocked_connector":
        query = replace(query, start_xy=(0.5, 0.48))
    elif change == "border":
        query = replace(query, start_xy=(-0.1, 0.2))
    else:
        fsm._state = PlannerState.GO_TO_APPROACH
    assert fsm._reuse_transit_route(query) == ()


def test_should_not_reuse_oriented_route_after_yaw_or_target_changes() -> None:
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    query = OrientedIngressQuery(
        Pose2D(0.22, 0.5, 0),
        Pose2D(0.38, 0.48, 0),
        CubeObservation(1, CubeColor.BLUE, 0.52, 0.48, 1),
        (),
        0.11,
    )
    fsm._accepted_route_query = query
    fsm._accepted_route = ((0.38, 0.48),)
    fsm._accepted_route_context = (fsm.state, None, 0)
    assert not fsm._reuse_transit_route(replace(query, start=Pose2D(0.225, 0.499, 0.01)))
    assert not fsm._reuse_transit_route(replace(query, target=replace(query.target, y_m=0.47)))


def test_should_latch_invalidated_critical_maneuver_without_automatic_fresh_pose_restart() -> None:
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    own = Pose2D(0.74, 0.355, 0)
    cube = CubeObservation(1, CubeColor.BLUE, 0.851, 0.355, 1)
    fsm._target_cube_id = 1
    inputs = CycleInputs(
        0, 0.05, False, zone_granted=True, zone_ready=True, delivery_slot_xy=(1.165, 0.355)
    )
    fsm._enter_deliver(own, cube, inputs=inputs)
    fsm.invalidate_planning()
    world = WorldModel(WorldModelConfig("phineas", "ferb"))
    for now in (0, 0.05, 1.0):
        world.update_world(
            WorldSnapshot(now, (cube,), (RobotObservation("phineas", own.x_m, own.y_m, 0, 1),))
        )
        out = fsm.step(world, replace(inputs, now_s=now))
        assert out.cmd == ZERO_VELOCITY_CMD
        assert out.state == PlannerState.DELIVER
        assert out.want_zone and not out.release_zone
        assert out.delivered_color is None
    assert fsm.execution_revoked
    assert fsm._centered_delivery is None


def test_should_not_latch_execution_on_ordinary_completed_mission_reset() -> None:
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    fsm._state = PlannerState.LEAVE
    fsm._reset_to_idle(1.0)
    assert not fsm.execution_revoked


@pytest.mark.parametrize("phase", [PlannerState.DELIVER, PlannerState.LEAVE, PlannerState.RECOVER])
def test_should_not_admit_late_result_after_critical_execution_revocation(phase) -> None:
    executor = CompletingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(executor)
    )
    fsm.step(model(), CycleInputs(0, 0.05, False))
    fsm._state = PlannerState.WAIT
    fsm._resume_state = phase
    fsm.invalidate_planning()
    executor.complete_latest()
    out = fsm.step(model(0.05), CycleInputs(0.05, 0.05, False, zone_granted=True))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert out.want_zone and not out.release_zone
    assert fsm.execution_revoked
    assert len(executor.requests) == 1


def test_should_keep_revoked_recovery_zone_intent_after_grant_heartbeat_expires() -> None:
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    fsm._state = PlannerState.RECOVER
    fsm.invalidate_planning()
    zone = ZoneClient("phineas")
    heartbeat = ZoneHeartbeat()
    heartbeat.beat(0)
    zone.update(occupant="phineas", want=True)
    first = fsm.step(
        model(), CycleInputs(0, 0.05, False, zone_granted=zone.is_granted(heartbeat, 0))
    )
    zone.update(want=first.want_zone)
    assert first.want_zone
    assert not zone.is_granted(heartbeat, 3)
    stale_grant = fsm.step(
        model(3), CycleInputs(3, 0.05, False, zone_granted=zone.is_granted(heartbeat, 3))
    )
    zone.update(want=stale_grant.want_zone)
    assert stale_grant.cmd == ZERO_VELOCITY_CMD
    assert stale_grant.want_zone and not stale_grant.release_zone
    assert not zone.should_release()


def test_should_retain_pre_revocation_ownership_when_first_latched_tick_has_stale_grant() -> None:
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(PendingExecutor())
    )
    fsm.step(model(), CycleInputs(0, 0.05, False, zone_granted=True))
    fsm._state = PlannerState.RECOVER
    fsm.invalidate_planning()
    out = fsm.step(model(3), CycleInputs(3, 0.05, False, zone_granted=False))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert out.want_zone and not out.release_zone


def test_should_retry_expired_second_query_even_after_first_query_cache_hit() -> None:
    executor = CompletingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(executor)
    )
    first = TransitQuery((0.22, 0.5), (0.4, 0.4), (), NavigationConfig())
    second = replace(first, goal_xy=(0.5, 0.3))
    fsm._query_planner(first, PlanningKind.TRANSIT, world_model=model(), now_s=0)
    executor.complete_latest()
    fsm._query_planner(first, PlanningKind.TRANSIT, world_model=model(0.05), now_s=0.05)
    fsm._query_planner(second, PlanningKind.TRANSIT, world_model=model(0.05), now_s=0.05)
    executor.complete_latest()
    fsm._query_planner(first, PlanningKind.TRANSIT, world_model=model(1), now_s=1)
    result = fsm._query_planner(second, PlanningKind.TRANSIT, world_model=model(1), now_s=1)
    assert result.status == PlanningStatus.PENDING
    assert len(executor.requests) == 3


@pytest.mark.parametrize(
    "peer_xy,allowed",
    [
        ((0.8754937359543981, 0.35976576681158295), False),
        ((0.5484173494498695, 0.34440132268177515), False),
        (DEFAULT_PARK_UPPER_XY, True),
        ((0.13550101625596433, 0.5644989837440356), True),
        ((0.13550101625596433, 0.13550101625596433), True),
    ],
)
def test_should_admit_peer_empty_hold_only_at_approved_handoff_location(peer_xy, allowed) -> None:
    executor = PendingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("ferb"), planning_gateway=PlanningGateway(executor)
    )
    world = WorldModel(WorldModelConfig("ferb", "phineas"))
    peer_pose = Pose2D(*peer_xy, 0)
    world.update_world(
        WorldSnapshot(
            0,
            (CubeObservation(2, CubeColor.YELLOW, 0.52, 0.22, 1),),
            (
                RobotObservation("ferb", 0.22, 0.2, 0, 1),
                RobotObservation("phineas", *peer_xy, 0, 1),
            ),
        )
    )
    peer = PlanSnapshot("phineas", PlannerState.PARKED, 0, peer_pose, (peer_xy,), 0)
    out = fsm.step(world, CycleInputs(0, 0.05, False, peer_plan=peer))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert out.state == (PlannerState.IDLE if allowed else PlannerState.WAIT)
    assert executor.requests[0].kind == (
        PlanningKind.MISSION if allowed else PlanningKind.COOPERATIVE_HOLD
    )


def test_should_keep_intended_park_destination_while_route_is_pending() -> None:
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(PendingExecutor())
    )
    world = WorldModel(WorldModelConfig("phineas", "ferb"))
    own = Pose2D(0.8754937359543981, 0.35976576681158295, 0)
    world.update_world(WorldSnapshot(0, (), (RobotObservation("phineas", own.x_m, own.y_m, 0, 1),)))
    out = fsm.step(world, CycleInputs(0, 0.05, False))
    assert out.state == PlannerState.PARKED
    assert out.cmd == ZERO_VELOCITY_CMD
    assert out.plan.target_pose == default_state_machine_config("phineas").mission.park_pose
    assert out.plan.path == ((own.x_m, own.y_m),)


@pytest.mark.parametrize("invalid_intent", ["missing", "stale", "unknown_name"])
def test_should_not_certify_handoff_from_stale_or_unknown_peer_intent(invalid_intent) -> None:
    fsm = CollectorStateMachine(default_state_machine_config("ferb"))
    world = WorldModel(WorldModelConfig("ferb", "phineas"))
    pose = Pose2D(0.18, 0.52, 0)
    world.update_world(
        WorldSnapshot(
            1,
            (),
            (
                RobotObservation("ferb", 0.22, 0.2, 0, 1),
                RobotObservation("phineas", 0.18, 0.52, 0, 1),
            ),
        )
    )
    peer = PlanSnapshot("phineas", PlannerState.PARKED, 0, pose, ((0.18, 0.52),), 1)
    if invalid_intent == "missing":
        peer = None
    elif invalid_intent == "stale":
        peer = replace(peer, received_at_s=0)
    else:
        peer = replace(peer, name="unknown")
    assert not fsm._peer_ready_for_handoff(world, CycleInputs(1, 0.05, False, peer_plan=peer))


def test_should_retain_validated_oriented_ingress_inside_soft_target_circle() -> None:
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    fsm._state = PlannerState.GO_TO_APPROACH
    fsm._target_cube_id = 1
    target = CubeObservation(1, CubeColor.BLUE, 0.52, 0.48, 1)
    goal = Pose2D(0.38, 0.48, 0)
    prior = OrientedIngressQuery(Pose2D(0.35, 0.55, 0), goal, target, (), 0.11)
    fsm._accepted_route_query = prior
    fsm._accepted_route = ((0.38, 0.48),)
    fsm._accepted_route_context = (fsm.state, 1, 0)
    own = Pose2D(0.37, 0.53, 0)
    prepared, oriented = fsm._prepare_target_ingress(
        own,
        goal,
        target=target,
        precision=fsm._config.controller,
        stand_off_blockers=(),
        obstacles=[],
    )
    assert prepared == goal
    assert oriented == target


@pytest.mark.parametrize("change", ["target", "goal", "yaw", "obstacle", "stage"])
def test_should_not_retain_ingress_when_exact_context_or_connector_changes(change) -> None:
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    fsm._state = PlannerState.GO_TO_APPROACH
    fsm._target_cube_id = 1
    target = CubeObservation(1, CubeColor.BLUE, 0.52, 0.48, 1)
    goal = Pose2D(0.38, 0.48, 0)
    own = Pose2D(0.37, 0.53, 0)
    query = OrientedIngressQuery(Pose2D(0.35, 0.55, 0), goal, target, (), 0.11)
    fsm._accepted_route_query = query
    fsm._accepted_route = ((0.38, 0.48),)
    fsm._accepted_route_context = (fsm.state, 1, 0)
    obstacles = ()
    if change == "target":
        target = replace(target, y_m=0.479)
    elif change == "goal":
        goal = replace(goal, x_m=0.379)
    elif change == "yaw":
        own = replace(own, theta_rad=0.001)
    elif change == "obstacle":
        obstacles = ((0.375, 0.505, 0.05),)
    else:
        fsm._stage_idx = 1
    assert not fsm._retain_oriented_ingress(own, goal, target=target, obstacles=obstacles)
