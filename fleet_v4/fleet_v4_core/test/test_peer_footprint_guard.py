"""Unit tests for the outline guard that keeps scoops away from the peer robot."""

import math

import pytest
from fleet_v4_core.constants import (
    PEER_FOOTPRINT_STOP_GAP_M,
    PEER_STEP_AWAY_CARRYING_DELAY_S,
    PEER_STEP_AWAY_DELAY_S,
    ObstacleKind,
    PlannerState,
    RobotName,
)
from fleet_v4_core.footprint_guard import predict_pose_after
from fleet_v4_core.peer_footprint_guard import (
    PeerFootprintGuard,
    PeerFootprintGuardConfig,
    peer_footprint_gap_m,
)
from fleet_v4_core.robot_geometry import measured_geometry_for
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    ArenaMapConfig,
    Pose2D,
    VelocityCmd,
)

FERB = measured_geometry_for(RobotName.FERB.value)
PHINEAS = measured_geometry_for(RobotName.PHINEAS.value)
OWN_POSE = Pose2D(0.60, 0.35, 0.0)
CLOSE_GAP_M = PEER_FOOTPRINT_STOP_GAP_M + 0.002
TOLERANCE_M = 1e-6
CONTROL_PERIOD_S = 0.05


def _ferb_guard() -> PeerFootprintGuard:
    return PeerFootprintGuard(
        PeerFootprintGuardConfig(
            peer_geometry=PHINEAS,
            arena=ArenaMapConfig(geometry=FERB),
        )
    )


def _gap_m(own_pose: Pose2D, peer_pose: Pose2D) -> float:
    return peer_footprint_gap_m(
        own_pose,
        peer_pose,
        own_geometry=FERB,
        peer_geometry=PHINEAS,
    )


def _peer_ahead(gap_m: float) -> Pose2D:
    """Returns a peer driving the same way, its rear ``gap_m`` ahead of the own scoop tips."""
    offset_m = FERB.scoop_tip_x_m + gap_m + PHINEAS.rear_reach_m
    return Pose2D(OWN_POSE.x_m + offset_m, OWN_POSE.y_m, 0.0)


def test_should_measure_gap_from_scoop_tip_to_rear_of_peer() -> None:
    assert _gap_m(OWN_POSE, _peer_ahead(0.03)) == pytest.approx(0.03, abs=TOLERANCE_M)


def test_should_measure_gap_between_facing_scoops() -> None:
    offset_m = FERB.scoop_tip_x_m + 0.04 + PHINEAS.scoop_tip_x_m
    peer_pose = Pose2D(OWN_POSE.x_m + offset_m, OWN_POSE.y_m, math.pi)

    assert _gap_m(OWN_POSE, peer_pose) == pytest.approx(0.04, abs=TOLERANCE_M)


def test_should_report_no_gap_when_outlines_cross_without_corners_inside() -> None:
    peer_pose = Pose2D(OWN_POSE.x_m, OWN_POSE.y_m, math.pi / 2.0)

    assert _gap_m(OWN_POSE, peer_pose) <= 0.0


@pytest.mark.parametrize(
    ("state", "cmd"),
    [
        (PlannerState.PUSH, VelocityCmd(0.12, 0.0, 0.0)),
        (PlannerState.GO_TO_APPROACH, VelocityCmd(0.12, 0.0, 0.0)),
        (PlannerState.IDLE, VelocityCmd(0.10, 0.0, 0.0)),
    ],
)
def test_should_stop_scoop_before_it_touches_rear_of_peer(
    state: PlannerState,
    cmd: VelocityCmd,
) -> None:
    decision = _ferb_guard().filter(
        cmd,
        now_s=1.0,
        own_pose=OWN_POSE,
        peer_pose=_peer_ahead(CLOSE_GAP_M),
        own_state=state,
    )

    assert decision is not None
    assert decision.cmd == ZERO_VELOCITY_CMD
    assert decision.nearest_kind == ObstacleKind.ROBOT.value


def test_should_stop_reversing_out_of_zone_into_scoop_of_waiting_peer() -> None:
    offset_m = FERB.rear_reach_m + CLOSE_GAP_M + PHINEAS.scoop_tip_x_m
    peer_pose = Pose2D(OWN_POSE.x_m - offset_m, OWN_POSE.y_m, 0.0)

    decision = _ferb_guard().filter(
        VelocityCmd(-0.10, 0.0, 0.0),
        now_s=1.0,
        own_pose=OWN_POSE,
        peer_pose=peer_pose,
        own_state=PlannerState.LEAVE,
    )

    assert decision is not None
    assert decision.cmd == ZERO_VELOCITY_CMD


def test_should_stop_sideways_evasion_into_peer() -> None:
    offset_m = FERB.body_width_m / 2.0 + CLOSE_GAP_M + PHINEAS.body_width_m / 2.0
    peer_pose = Pose2D(OWN_POSE.x_m - 0.10, OWN_POSE.y_m - offset_m, 0.0)

    decision = _ferb_guard().filter(
        VelocityCmd(0.0, -0.12, 0.0),
        now_s=1.0,
        own_pose=OWN_POSE,
        peer_pose=peer_pose,
        own_state=PlannerState.IDLE,
    )

    assert decision is not None
    assert decision.cmd == ZERO_VELOCITY_CMD


def test_should_never_swing_scoop_into_peer_while_turning_in_place() -> None:
    peer_pose = Pose2D(OWN_POSE.x_m + 0.05, OWN_POSE.y_m + 0.23, 0.0)
    guard = _ferb_guard()
    pose = OWN_POSE
    min_gap_m = _gap_m(pose, peer_pose)
    has_been_stopped = False

    for tick in range(100):
        cmd = VelocityCmd(0.0, 0.0, 0.8)
        decision = guard.filter(
            cmd,
            now_s=tick * CONTROL_PERIOD_S,
            own_pose=pose,
            peer_pose=peer_pose,
            own_state=PlannerState.GO_TO_APPROACH,
            can_step_away=False,
        )
        if decision is not None:
            cmd = decision.cmd
            has_been_stopped = has_been_stopped or cmd == ZERO_VELOCITY_CMD
        pose = predict_pose_after(pose, cmd, CONTROL_PERIOD_S)
        min_gap_m = min(min_gap_m, _gap_m(pose, peer_pose))

    assert has_been_stopped
    assert min_gap_m >= PEER_FOOTPRINT_STOP_GAP_M - TOLERANCE_M


def test_should_not_touch_commands_that_separate_or_pass_clear_of_peer() -> None:
    guard = _ferb_guard()
    reverse_cmd = VelocityCmd(-0.10, 0.0, 0.0)
    forward_cmd = VelocityCmd(0.12, 0.0, 0.0)

    separating = guard.filter(
        reverse_cmd,
        now_s=1.0,
        own_pose=OWN_POSE,
        peer_pose=_peer_ahead(0.005),
        own_state=PlannerState.PUSH,
    )
    far = guard.filter(
        forward_cmd,
        now_s=1.1,
        own_pose=OWN_POSE,
        peer_pose=_peer_ahead(0.20),
        own_state=PlannerState.PUSH,
    )

    assert separating is None
    assert far is None


def test_should_let_overlapping_outlines_separate() -> None:
    decision = _ferb_guard().filter(
        VelocityCmd(-0.10, 0.0, 0.0),
        now_s=1.0,
        own_pose=OWN_POSE,
        peer_pose=_peer_ahead(-0.02),
        own_state=PlannerState.PUSH,
    )

    assert decision is None


@pytest.mark.parametrize(
    ("state", "delay_s"),
    [
        (PlannerState.GO_TO_APPROACH, PEER_STEP_AWAY_DELAY_S),
        (PlannerState.PUSH, PEER_STEP_AWAY_CARRYING_DELAY_S),
    ],
)
def test_should_make_room_only_after_waiting(state: PlannerState, delay_s: float) -> None:
    guard = _ferb_guard()
    peer_pose = _peer_ahead(CLOSE_GAP_M)
    cmd = VelocityCmd(0.12, 0.0, 0.0)

    decisions = [
        guard.filter(
            cmd,
            now_s=now_s,
            own_pose=OWN_POSE,
            peer_pose=peer_pose,
            own_state=state,
        )
        for now_s in (0.0, delay_s - 0.1, delay_s + 0.1)
    ]

    assert all(decision is not None for decision in decisions)
    assert decisions[1].cmd == ZERO_VELOCITY_CMD
    assert decisions[2].is_retreating
    assert decisions[2].cmd.vx_mps < 0.0


def test_should_make_room_when_only_a_crawl_is_left_of_a_blocked_turn() -> None:
    guard = _ferb_guard()
    # Side by side, with the peer next to the left wing: turning left is what gets blocked.
    offset_m = (FERB.scoop_width_m + PHINEAS.body_width_m) / 2.0 + CLOSE_GAP_M
    peer_pose = Pose2D(OWN_POSE.x_m + 0.15, OWN_POSE.y_m + offset_m, 0.0)

    for now_s in (0.0, PEER_STEP_AWAY_DELAY_S + 0.1):
        decision = guard.filter(
            VelocityCmd(-0.003, 0.0, 0.85),
            now_s=now_s,
            own_pose=OWN_POSE,
            peer_pose=peer_pose,
            own_state=PlannerState.GO_TO_APPROACH,
        )

    assert decision is not None
    assert decision.is_retreating


def test_should_only_hold_inside_delivery_zone_however_long_it_waits() -> None:
    guard = _ferb_guard()
    for now_s in (0.0, 30.0):
        decision = guard.filter(
            VelocityCmd(0.12, 0.0, 0.0),
            now_s=now_s,
            own_pose=OWN_POSE,
            peer_pose=_peer_ahead(CLOSE_GAP_M),
            own_state=PlannerState.DELIVER,
        )

    assert decision is not None
    assert decision.cmd == ZERO_VELOCITY_CMD


def test_should_leave_command_alone_when_a_pose_is_missing() -> None:
    cmd = VelocityCmd(0.12, 0.0, 0.0)
    guard = _ferb_guard()

    for own_pose, peer_pose in ((None, OWN_POSE), (OWN_POSE, None)):
        decision = guard.filter(
            cmd,
            now_s=1.0,
            own_pose=own_pose,
            peer_pose=peer_pose,
            own_state=PlannerState.PUSH,
        )
        assert decision is None
