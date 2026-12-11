"""Regressions for the physical-arrival cooperative admission handshake."""

from fleet_core.constants import CubeColor, PlannerState, PushMode
from fleet_core.navigation import PushPlan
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

HOLD = Pose2D(0.13550101625596433, 0.5644989837440356, 0)
OWN = Pose2D(0.229, 0.185, 0.58)


def scene(now, peer):
    model = WorldModel(WorldModelConfig("ferb", "phineas"))
    model.update_world(
        WorldSnapshot(
            now,
            (CubeObservation(1, CubeColor.YELLOW, 0.416, 0.164, 1),),
            (
                RobotObservation("ferb", OWN.x_m, OWN.y_m, OWN.theta_rad, 1),
                RobotObservation("phineas", peer.x_m, peer.y_m, peer.theta_rad, 1),
            ),
        )
    )
    return model


def test_should_keep_paused_assignment_until_priority_peer_finishes_courtesy_move(monkeypatch):
    fsm = CollectorStateMachine(default_state_machine_config("ferb"))
    fsm._state = PlannerState.GO_TO_APPROACH
    fsm._target_cube_id = 1
    plan = PushPlan(PushMode.DIRECT, None, ((0.85, 0.45),))
    fsm._push_plan = plan
    monkeypatch.setattr(fsm, "_select_hold_query", lambda *a, **k: OWN)
    monkeypatch.setattr(fsm, "_drive_transit", lambda *a, **k: ZERO_VELOCITY_CMD)
    moving = Pose2D(0.158264, 0.541736, 0)
    peer = PlanSnapshot(
        "phineas", PlannerState.PARKED, 0, HOLD, ((moving.x_m, moving.y_m), (HOLD.x_m, HOLD.y_m)), 1
    )
    out = fsm.step(scene(1, moving), CycleInputs(1, 0.05, False, peer_plan=peer))
    assert out.state == PlannerState.WAIT
    assert out.plan.target_cube_id == 1
    assert fsm._resume_state == PlannerState.GO_TO_APPROACH
    assert fsm._push_plan == plan
    arrived = PlanSnapshot("phineas", PlannerState.PARKED, 0, HOLD, ((HOLD.x_m, HOLD.y_m),), 1.05)
    monkeypatch.setattr(
        fsm,
        "_select_mission",
        lambda *a, **k: (_ for _ in ()).throw(AssertionError("Mission reselected")),
    )
    resumed = fsm.step(scene(1.05, HOLD), CycleInputs(1.05, 0.05, False, peer_plan=arrived))
    assert resumed.state == PlannerState.GO_TO_APPROACH
    assert fsm.target_cube_id == 1


def test_should_keep_assigned_cube_as_obstacle_during_cooperative_holding(monkeypatch):
    fsm = CollectorStateMachine(default_state_machine_config("ferb"))
    fsm._state = PlannerState.WAIT
    fsm._target_cube_id = 1
    captured = []

    def route(start, goal, obstacles, **kwargs):
        captured.extend(obstacles)
        return ()

    monkeypatch.setattr("fleet_core.state_machine.plan_transit_waypoints", route)
    fsm._drive_transit(
        OWN,
        Pose2D(0.135, 0.135, 0),
        world_model=scene(1, Pose2D(0.8, 0.5, 0)),
        inputs=CycleInputs(1, 0.05, False),
    )
    assert any(x == 0.416 and y == 0.164 for x, y, _ in captured)
