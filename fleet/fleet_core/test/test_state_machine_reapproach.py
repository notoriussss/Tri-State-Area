"""Ensures an explicit transition is admitted before any push-stage advancement."""

import math
from dataclasses import replace

import pytest
from fleet_core.constants import CubeColor, PlannerState, PushMode
from fleet_core.navigation import PushPlan
from fleet_core.peer_intent import HOLD_PEER_CLEARANCE_M
from fleet_core.planner_broker import PlanningKind, ReapproachQuery
from fleet_core.planner_dispatcher import execute_planning_request
from fleet_core.planner_gateway import PlanningGateway
from fleet_core.planner_process import ExecutionOutcome, ExecutionStatus
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    _PlanningDeferredError,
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


class PendingExecutor:
    def __init__(self):
        self.requests = []

    def submit(self, request):
        self.requests.append(request)
        return True

    def poll(self):
        return None

    def cancel(self):
        pass

    def invalidate(self):
        pass


class CompletingExecutor(PendingExecutor):
    def __init__(self):
        super().__init__()
        self.ready = None

    def poll(self):
        result, self.ready = self.ready, None
        return result

    def complete(self):
        self.ready = ExecutionOutcome(
            ExecutionStatus.RESULT, execute_planning_request(self.requests[-1])
        )


def world(now=0):
    model = WorldModel(WorldModelConfig("phineas", "ferb"))
    model.update_world(
        WorldSnapshot(
            now,
            (CubeObservation(1, CubeColor.BLUE, 0.52, 0.48, 1),),
            (RobotObservation("phineas", 0.409, 0.48, 0, 1),),
        )
    )
    return model


def test_should_defer_explicit_reapproach_without_advancing_stage_or_losing_lease():
    backend = PendingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(backend)
    )
    fsm._state = PlannerState.PUSH
    fsm._target_cube_id = 1
    plan = PushPlan(PushMode.TWO_STAGE, None, ((0.52, 0.48), (0.85, 0.45)))
    fsm._push_plan = plan
    for now in (0, 0.05, 0.10):
        out = fsm.step(world(now), CycleInputs(now, 0.05, False, zone_granted=True))
        assert out.cmd == ZERO_VELOCITY_CMD
        assert out.want_zone and not out.release_zone
        assert fsm._stage_idx == 0
        assert fsm._push_plan == plan
        assert fsm._recover_retries == 0
    assert len(backend.requests) == 1
    assert backend.requests[0].kind == PlanningKind.REAPPROACH


def test_should_execute_observed_transition_with_one_proposal_and_no_pickup_retry():

    backend = CompletingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(backend)
    )
    fsm._state = PlannerState.PUSH
    fsm._target_cube_id = 1
    fsm._push_plan = PushPlan(PushMode.TWO_STAGE, None, ((0.52, 0.48), (0.85, 0.45)))
    x, y, theta = 0.409, 0.48, 0.0
    dt = 0.05
    fsm.step(world(), CycleInputs(0, dt, False))
    backend.complete()
    phases = []
    for index in range(1, 301):
        now = index * dt
        model = WorldModel(WorldModelConfig("phineas", "ferb"))
        model.update_world(
            WorldSnapshot(
                now,
                (CubeObservation(1, CubeColor.BLUE, 0.52, 0.48, 1),),
                (RobotObservation("phineas", x, y, theta, 1),),
            )
        )
        out = fsm.step(model, CycleInputs(now, dt, False))
        if fsm._reapproach_cursor is not None:
            phases.append(fsm._reapproach_cursor.phase)
        if fsm._stage_idx == 1:
            assert out.cmd == ZERO_VELOCITY_CMD
            break
        cmd = out.cmd
        x += dt * (math.cos(theta) * cmd.vx_mps - math.sin(theta) * cmd.vy_mps)
        y += dt * (math.sin(theta) * cmd.vx_mps + math.cos(theta) * cmd.vy_mps)
        theta += dt * cmd.wz_radps
    assert fsm._stage_idx == 1
    assert len(backend.requests) == 1
    assert fsm._recover_retries == 0
    assert fsm._reapproach_cursor is None
    assert len(set(phases)) == 4


def admitted_transition():
    backend = CompletingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(backend)
    )
    fsm._state = PlannerState.PUSH
    fsm._target_cube_id = 1
    fsm._push_plan = PushPlan(PushMode.TWO_STAGE, None, ((0.52, 0.48), (0.85, 0.45)))
    fsm.step(world(), CycleInputs(0, 0.05, False, zone_granted=True))
    backend.complete()
    fsm.step(world(0.05), CycleInputs(0.05, 0.05, False, zone_granted=True))
    return fsm, backend


def observed_released(now, *, cube_id=1, cube_x=0.52):
    model = WorldModel(WorldModelConfig("phineas", "ferb"))
    model.update_world(
        WorldSnapshot(
            now,
            (CubeObservation(cube_id, CubeColor.BLUE, cube_x, 0.48, 1),),
            (RobotObservation("phineas", 0.289, 0.48, 0, 1),),
        )
    )
    return model


def test_should_replan_from_observed_release_without_repeating_backoff():
    fsm, backend = admitted_transition()
    fsm.step(observed_released(0.1), CycleInputs(0.1, 0.05, False))
    assert fsm._reapproach_released
    out = fsm.step(observed_released(0.15, cube_x=0.521), CycleInputs(0.15, 0.05, False))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert fsm._reapproach_cursor is None
    out = fsm.step(observed_released(0.2, cube_x=0.521), CycleInputs(0.2, 0.05, False))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert backend.requests[-1].scene.query.backoff_distance_m == 0
    assert fsm._stage_idx == 0
    assert fsm._recover_retries == 0


def test_should_discard_transition_and_keep_lease_when_explicitly_revoked():
    fsm, backend = admitted_transition()
    fsm.invalidate_planning()
    assert fsm.execution_revoked
    assert fsm._reapproach_cursor is None
    backend.complete()
    for now in (0.1, 0.15, 0.2):
        out = fsm.step(world(now), CycleInputs(now, 0.05, False, zone_granted=False))
        assert out.cmd == ZERO_VELOCITY_CMD
        assert out.want_zone and not out.release_zone
    assert fsm._reapproach_cursor is None


def test_should_revoke_transition_on_target_identity_loss_not_reidentify():
    fsm, _ = admitted_transition()
    out = fsm.step(observed_released(0.1, cube_id=2), CycleInputs(0.1, 0.05, False))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert fsm.execution_revoked
    assert fsm.target_cube_id == 1
    assert fsm._reapproach_cursor is None


def test_should_refuse_legacy_eleven_centimeter_penetrating_release_fixture():
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    fsm._state = PlannerState.PUSH
    fsm._target_cube_id = 1
    fsm._push_plan = PushPlan(PushMode.TWO_STAGE, None, ((0.6, 0.35), (0.85, 0.45)))
    model = WorldModel(WorldModelConfig("phineas", "ferb"))
    model.update_world(
        WorldSnapshot(
            0,
            (CubeObservation(1, CubeColor.BLUE, 0.6, 0.35, 1),),
            (RobotObservation("phineas", 0.49, 0.35, 0, 1),),
        )
    )
    out = fsm.step(model, CycleInputs(0, 0.05, False))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert fsm._stage_idx == 0
    assert fsm._reapproach_cursor is None
    assert fsm._reapproach_failed_query is not None


def test_should_use_existing_hold_clearance_only_for_fresh_empty_stationary_peer():
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    peer = Pose2D(0.16, 0.14, 0)
    fsm._last_peer_pose = peer
    fsm._last_peer_received_s = 1
    plan = PlanSnapshot("ferb", PlannerState.WAIT, 0, peer, ((peer.x_m, peer.y_m),), 1)
    circles = fsm._reapproach_peer_circles(CycleInputs(1, 0.05, False, peer_plan=plan))
    assert circles[0][2] == HOLD_PEER_CLEARANCE_M


def test_should_hold_peer_blocked_goal_without_spending_search_budget():
    backend = PendingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(backend)
    )
    fsm._reapproach_next_plan = PushPlan(PushMode.TWO_STAGE, None, ((0.52, 0.48), (0.85, 0.45)))
    q = ReapproachQuery(
        Pose2D(0.57, 0.43, -2.5),
        CubeObservation(1, CubeColor.BLUE, 0.48, 0.37, 1),
        Pose2D(0.344, 0.340, 0.21),
        (),
        ((0.16, 0.14, 0.34),),
        0.03,
        0.12,
    )
    for _ in range(10):
        assert fsm._admit_reapproach(q, world(), CycleInputs(0, 0.05, False)) is None
    assert not backend.requests
    assert fsm._reapproach_queries == 0
    assert fsm.reapproach_block_reason == "peer_blocks_transition_goal"
    clear = replace(q, peer_obstacles=((0.1, 0.1, HOLD_PEER_CLEARANCE_M),))
    with pytest.raises(_PlanningDeferredError):
        fsm._admit_reapproach(clear, world(), CycleInputs(0, 0.05, False))
    assert len(backend.requests) == 1
    assert fsm._reapproach_queries == 0
    assert fsm.reapproach_block_reason is None


def test_should_retain_observed_zone_ownership_while_reapproach_result_is_pending():
    backend = PendingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(backend)
    )
    fsm._state = PlannerState.PUSH
    fsm._target_cube_id = 1
    fsm._push_plan = PushPlan(PushMode.TWO_STAGE, None, ((0.52, 0.48), (0.85, 0.45)))
    first = fsm.step(world(), CycleInputs(0, 0.05, False, zone_granted=True))
    assert first.want_zone
    second = fsm.step(world(0.05), CycleInputs(0.05, 0.05, False, zone_granted=False))
    assert second.cmd == ZERO_VELOCITY_CMD
    assert second.want_zone
    assert not second.release_zone


def test_should_revoke_reapproach_when_target_id_is_ambiguous():
    fsm, _ = admitted_transition()
    model = world(0.1)
    model.update_world(
        WorldSnapshot(
            0.1,
            (
                CubeObservation(1, CubeColor.BLUE, 0.52, 0.48, 1),
                CubeObservation(1, CubeColor.BLUE, 0.9, 0.1, 1),
            ),
            (RobotObservation("phineas", 0.409, 0.48, 0, 1),),
        )
    )
    out = fsm.step(model, CycleInputs(0.1, 0.05, False))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert fsm.execution_revoked
    assert fsm._reapproach_cursor is None


@pytest.mark.parametrize("change", ["moving", "stale", "cargo"])
def test_should_not_reduce_clearance_for_nonholding_peer(change):
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    peer = Pose2D(0.16, 0.14, 0)
    fsm._last_peer_pose = peer
    fsm._last_peer_received_s = 1
    plan = PlanSnapshot("ferb", PlannerState.WAIT, 0, peer, ((peer.x_m, peer.y_m),), 1)
    if change == "moving":
        plan = replace(plan, target_pose=Pose2D(0.4, 0.14, 0), path=((0.16, 0.14), (0.4, 0.14)))
    elif change == "stale":
        plan = replace(plan, received_at_s=0)
    else:
        plan = replace(plan, target_cube_id=2)
    circles = fsm._reapproach_peer_circles(CycleInputs(1, 0.05, False, peer_plan=plan))
    assert circles[0][2] > HOLD_PEER_CLEARANCE_M


def test_should_admit_static_geometry_despite_above_threshold_confidence_noise():
    backend = CompletingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(backend)
    )
    for index in range(12):
        now = index * 0.05
        confidence = 0.95 if index % 2 == 0 else 0.96
        model = WorldModel(WorldModelConfig("phineas", "ferb"))
        model.update_world(
            WorldSnapshot(
                now,
                (CubeObservation(1, CubeColor.BLUE, 0.52, 0.48, confidence),),
                (RobotObservation("phineas", 0.22, 0.5, 0, 1),),
            )
        )
        before = len(backend.requests)
        fsm.step(model, CycleInputs(now, 0.05, False))
        if len(backend.requests) > before:
            backend.complete()
    assert fsm.state == PlannerState.GO_TO_APPROACH
    assert len(backend.requests) == 2
    assert backend.requests[0].scene.query.cubes[0].confidence == 0.95


def test_should_not_admit_old_target_when_confidence_falls_below_world_filter():
    backend = CompletingExecutor()
    fsm = CollectorStateMachine(
        default_state_machine_config("phineas"), planning_gateway=PlanningGateway(backend)
    )
    first = world()
    fsm.step(first, CycleInputs(0, 0.05, False))
    backend.complete()
    low = WorldModel(WorldModelConfig("phineas", "ferb"))
    low.update_world(
        WorldSnapshot(
            0.05,
            (CubeObservation(1, CubeColor.BLUE, 0.52, 0.48, 0.01),),
            (RobotObservation("phineas", 0.409, 0.48, 0, 1),),
        )
    )
    fsm.step(low, CycleInputs(0.05, 0.05, False))
    assert fsm.target_cube_id is None
    assert fsm.state != PlannerState.GO_TO_APPROACH


@pytest.mark.parametrize(
    "arrival_reserve,extra_corridor,border_margin,expected_kind",
    [
        (0.0, 0.0, 0.08, PlanningKind.REAPPROACH),
        (0.0125, 0.0, 0.08, PlanningKind.PUSH),
        (0.0, 0.1, 0.08, PlanningKind.PUSH),
        (0.0, 0.0, 0.35, PlanningKind.PUSH),
    ],
)
def test_should_request_explicit_transition_for_exact_clear_observed_push_corridor(
    *, arrival_reserve, extra_corridor, border_margin, expected_kind
):
    backend = PendingExecutor()
    config = default_state_machine_config("ferb")
    config = replace(
        config,
        navigation=replace(
            config.navigation,
            stage_arrival_reserve_m=arrival_reserve,
            corridor_half_width_m=config.navigation.corridor_half_width_m + extra_corridor,
            border_margin_m=border_margin,
        ),
    )
    fsm = CollectorStateMachine(config, planning_gateway=PlanningGateway(backend))
    fsm._state = PlannerState.PUSH
    fsm._target_cube_id = 4
    fsm._stage_idx = 1
    plan = PushPlan(PushMode.BORDER_SWEEP, None, ((0.685, 0.21), (0.56, 0.31), (0.85, 0.25)))
    fsm._push_plan = plan
    cube = CubeObservation(4, CubeColor.YELLOW, 0.5605129508735012, 0.2980892672435013, 1)
    model = WorldModel(WorldModelConfig("ferb", "phineas"))
    model.update_world(
        WorldSnapshot(
            0,
            (
                cube,
                CubeObservation(3, CubeColor.YELLOW, 0.41591274034646114, 0.16402492436597554, 1),
                CubeObservation(5, CubeColor.RED, 0.06, 0.35, 1),
            ),
            (
                RobotObservation(
                    "ferb", 0.6525770587733053, 0.2366247168724043, 2.571316662537251, 1
                ),
            ),
        )
    )
    out = fsm.step(model, CycleInputs(0, 0.05, False))
    assert out.cmd == ZERO_VELOCITY_CMD
    assert fsm._stage_idx == 1
    assert fsm._push_plan == plan
    assert len(backend.requests) == 1
    assert backend.requests[0].kind == expected_kind
