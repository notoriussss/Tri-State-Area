"""Unit tests for navigation-light P2P anti-collision and 20 Hz step validation."""

import math

import pytest
from fleet_core.constants import (
    PlannerState,
    RobotName,
    TrafficAction,
    TrafficSituation,
)
from fleet_core.traffic import (
    TrafficConfig,
    TrafficCoordinator,
    _step_increases_peer_distance,
    classify_encounter,
    is_step_safe,
)
from fleet_core.types import (
    PlanSnapshot,
    Pose2D,
)


def test_should_give_priority_to_restricted_robot_carrying_cube() -> None:
    own = Pose2D(x_m=0.50, y_m=0.35, theta_rad=0.0)
    peer = Pose2D(x_m=0.60, y_m=0.15, theta_rad=math.pi / 2.0)

    own_pushing = classify_encounter(
        own,
        peer,
        own_state=PlannerState.PUSH,
        peer_state=PlannerState.GO_TO_APPROACH,
    )
    peer_pushing = classify_encounter(
        own,
        peer,
        own_state=PlannerState.GO_TO_APPROACH,
        peer_state=PlannerState.DELIVER,
    )

    assert own_pushing == TrafficSituation.HOLD_PRIORITY
    assert peer_pushing == TrafficSituation.SEE_RED


def test_should_yield_on_red_and_hold_on_green_when_equal_priority() -> None:
    own = Pose2D(x_m=0.50, y_m=0.35, theta_rad=0.0)
    peer_on_right = Pose2D(x_m=0.60, y_m=0.15, theta_rad=math.pi / 2.0)
    peer_on_left = Pose2D(x_m=0.60, y_m=0.55, theta_rad=-math.pi / 2.0)

    right_sit = classify_encounter(
        own,
        peer_on_right,
        own_state=PlannerState.GO_TO_APPROACH,
        peer_state=PlannerState.GO_TO_APPROACH,
    )
    left_sit = classify_encounter(
        own,
        peer_on_left,
        own_state=PlannerState.GO_TO_APPROACH,
        peer_state=PlannerState.GO_TO_APPROACH,
    )

    assert right_sit == TrafficSituation.SEE_RED
    assert left_sit == TrafficSituation.SEE_GREEN


def test_should_command_starboard_sidestep_when_head_on_and_starboard_clear() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name=RobotName.FERB.value))
    own = Pose2D(x_m=0.50, y_m=0.45, theta_rad=0.0)
    peer = Pose2D(x_m=0.72, y_m=0.45, theta_rad=math.pi)

    decision = coord.evaluate(
        own,
        peer,
        own_state=PlannerState.GO_TO_APPROACH,
        red_positions=(),
        now_s=1.0,
    )

    assert decision.situation == TrafficSituation.HEAD_ON
    assert decision.action == TrafficAction.SIDESTEP_STARBOARD
    assert decision.must_wait is False
    assert decision.evasion_cmd is not None
    assert decision.evasion_cmd.vy_mps < 0.0
    assert decision.evasion_cmd.vx_mps == pytest.approx(0.0)


def test_should_wait_instead_of_sidestep_when_red_cube_blocks_starboard() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name=RobotName.FERB.value))
    own = Pose2D(x_m=0.50, y_m=0.45, theta_rad=0.0)
    peer = Pose2D(x_m=0.72, y_m=0.45, theta_rad=math.pi)
    red_on_starboard = ((0.50, 0.34),)

    safe = is_step_safe(own, (0.0, -0.18), red_on_starboard)
    decision = coord.evaluate(
        own,
        peer,
        own_state=PlannerState.GO_TO_APPROACH,
        red_positions=red_on_starboard,
        now_s=1.0,
    )

    assert safe is False
    assert decision.situation == TrafficSituation.HEAD_ON
    assert decision.action != TrafficAction.HOLD_COURSE
    assert decision.evasion_cmd is None


def test_should_reverse_after_deadlock_timeout_on_ferb_before_phineas() -> None:
    ferb_coord = TrafficCoordinator(TrafficConfig(robot_name=RobotName.FERB.value))
    phineas_coord = TrafficCoordinator(TrafficConfig(robot_name=RobotName.PHINEAS.value))
    own = Pose2D(x_m=0.50, y_m=0.20, theta_rad=0.0)
    peer = Pose2D(x_m=0.72, y_m=0.20, theta_rad=math.pi)
    # Starboard (-y) hits bottom border margin (y = 0.02 < 0.11).

    ferb_t0 = ferb_coord.evaluate(
        own,
        peer,
        own_state=PlannerState.GO_TO_APPROACH,
        red_positions=(),
        now_s=10.0,
    )
    ferb_t3 = ferb_coord.evaluate(
        own,
        peer,
        own_state=PlannerState.GO_TO_APPROACH,
        red_positions=(),
        now_s=13.1,
    )
    phineas_coord.evaluate(
        own,
        peer,
        own_state=PlannerState.GO_TO_APPROACH,
        red_positions=(),
        now_s=10.0,
    )
    phineas_t3 = phineas_coord.evaluate(
        own,
        peer,
        own_state=PlannerState.GO_TO_APPROACH,
        red_positions=(),
        now_s=13.1,
    )

    assert ferb_t0.action == TrafficAction.WAIT
    assert ferb_t3.action == TrafficAction.DEADLOCK_REVERSE
    assert ferb_t3.evasion_cmd is not None
    assert ferb_t3.evasion_cmd.vx_mps < 0.0
    assert phineas_t3.action == TrafficAction.WAIT


def test_should_operate_without_peer_plan_when_peer_plan_is_stale() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name=RobotName.PHINEAS.value))
    own = Pose2D(x_m=0.50, y_m=0.45, theta_rad=0.0)
    peer = Pose2D(x_m=0.60, y_m=0.25, theta_rad=math.pi / 2.0)
    stale_plan = PlanSnapshot(
        name=RobotName.FERB.value,
        state=PlannerState.DELIVER,
        target_cube_id=1,
        target_pose=Pose2D(1.20, 0.35, 0.0),
        path=(),
        received_at_s=1.0,
    )

    decision = coord.evaluate(
        own,
        peer,
        own_state=PlannerState.PUSH,
        red_positions=(),
        now_s=5.0,
        peer_plan=stale_plan,
    )

    assert decision.situation == TrafficSituation.HOLD_PRIORITY
    assert decision.action == TrafficAction.WAIT
    assert decision.must_wait is True


def test_should_avoid_priority_course_when_peer_is_urgently_close() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name=RobotName.PHINEAS.value))
    decision = coord.evaluate(
        Pose2D(0.5, 0.35, 0.0),
        Pose2D(0.65, 0.35, 0.0),
        own_state=PlannerState.DELIVER,
        red_positions=(),
        now_s=1.0,
    )
    assert decision.action != TrafficAction.HOLD_COURSE


def test_should_reverse_urgent_conflict_when_lateral_escape_is_border_blocked() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name=RobotName.PHINEAS.value))
    own = Pose2D(0.635612, 0.463731, 0.0)
    peer = Pose2D(0.801882, 0.231208, 0.13125)
    coord.evaluate(own, peer, own_state=PlannerState.REQUEST_ZONE, red_positions=(), now_s=1.0)
    decision = coord.evaluate(
        own,
        peer,
        own_state=PlannerState.REQUEST_ZONE,
        red_positions=(),
        now_s=5.0,
    )
    assert decision.evasion_cmd is not None
    assert decision.evasion_cmd.vx_mps < 0.0


def test_should_reject_escape_that_initially_moves_toward_peer() -> None:

    assert not _step_increases_peer_distance(
        Pose2D(0.5, 0.35, 0.0),
        Pose2D(0.45, 0.35, 0.0),
        (-0.2, 0.0),
    )


def test_should_escape_diagonally_when_cardinals_are_blocked_by_red_and_border() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name=RobotName.PHINEAS.value))
    own = Pose2D(0.635612, 0.463731, 0.0)
    peer = Pose2D(0.801882, 0.231208, 0.13125)
    reds = ((0.45, 0.35),)
    coord.evaluate(own, peer, own_state=PlannerState.REQUEST_ZONE, red_positions=reds, now_s=1.0)
    decision = coord.evaluate(
        own,
        peer,
        own_state=PlannerState.REQUEST_ZONE,
        red_positions=reds,
        now_s=5.0,
    )
    assert decision.evasion_cmd is not None
    assert decision.evasion_cmd.vx_mps < 0.0
    assert decision.evasion_cmd.vy_mps > 0.0


def test_should_continue_urgent_yield_until_full_alert_clearance() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name=RobotName.PHINEAS.value))
    own = Pose2D(0.5, 0.35, 0.0)
    coord.evaluate(
        own, Pose2D(0.65, 0.35, 0.0), own_state=PlannerState.PUSH, red_positions=(), now_s=1.0
    )
    decision = coord.evaluate(
        own, Pose2D(0.81, 0.35, 0.0), own_state=PlannerState.PUSH, red_positions=(), now_s=1.05
    )
    assert decision.action != TrafficAction.HOLD_COURSE


def test_should_use_safe_half_radial_retreat_when_full_endpoint_leaves_floor() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name="phineas", alert_distance_m=0.34))
    own = Pose2D(0.9243001960349707, 0.46355507034304166, 0.002719849903580318)
    peer = Pose2D(0.7827081469327257, 0.22266709449471087, 0.6365605162204324)
    coord._blocked_since_s = 0.0
    decision = coord._resolve_evasion(
        own, peer, TrafficSituation.SEE_RED, red_positions=((0.95, 0.1),), now_s=5.0
    )
    assert decision.action == TrafficAction.RADIAL_RETREAT
    assert decision.evasion_cmd is not None
    assert math.hypot(decision.evasion_cmd.vx_mps, decision.evasion_cmd.vy_mps) == pytest.approx(
        0.1
    )
    assert _step_increases_peer_distance(
        own, peer, (decision.evasion_cmd.vx_mps * 0.75, decision.evasion_cmd.vy_mps * 0.75)
    )


def test_should_reject_half_retreat_shorter_than_projection_horizon() -> None:
    coord = TrafficCoordinator(
        TrafficConfig(robot_name="phineas", alert_distance_m=0.34, deadlock_reverse_distance_m=0.08)
    )
    own = Pose2D(0.9243, 0.54, 0.0)
    peer = Pose2D(0.7827, 0.2991, 0.63656)
    coord._blocked_since_s = 0.0
    assert coord._radial_retreat_cmd(own, peer, red_positions=()) is None


def test_should_reject_full_and_half_radial_retreats_that_hit_red_or_border() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name="phineas", alert_distance_m=0.34))
    own = Pose2D(0.9243, 0.463555, 0.0)
    peer = Pose2D(0.7827, 0.222667, 0.63656)
    coord._blocked_since_s = 0.0
    assert coord._radial_retreat_cmd(own, peer, red_positions=((0.8459, 0.5966),)) is None


@pytest.mark.parametrize(
    "own_y, expected_distances",
    [
        (0.46355507034304166, (0.15, 0.075)),
        (0.4, (0.15,)),
    ],
)
def test_should_try_radial_lengths_in_reproducible_full_then_half_order(
    monkeypatch: pytest.MonkeyPatch, own_y: float, expected_distances: tuple[float, ...]
) -> None:
    calls = []

    def record_step(*args: object, **kwargs: object) -> bool:
        calls.append(math.hypot(*args[1]))
        return is_step_safe(*args, **kwargs)

    monkeypatch.setattr("fleet_core.traffic.is_step_safe", record_step)
    coord = TrafficCoordinator(TrafficConfig(robot_name="phineas"))
    own = Pose2D(0.9243001960349707, own_y, 0.002719849903580318)
    peer = Pose2D(0.7827081469327257, own_y - 0.2408879758483308, 0.6365605162204324)
    first = coord._radial_retreat_cmd(own, peer, red_positions=())
    second = coord._radial_retreat_cmd(own, peer, red_positions=())
    assert first == second
    assert first is not None
    assert calls == pytest.approx(expected_distances + expected_distances)


def test_should_reject_both_radial_lengths_that_cross_upper_border() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name="phineas"))
    coord._blocked_since_s = 0.0
    assert (
        coord._radial_retreat_cmd(
            Pose2D(0.9243, 0.58, 0.0), Pose2D(0.7827, 0.3391, 0.63656), red_positions=()
        )
        is None
    )


def test_should_follow_safe_peer_tangent_when_radial_escape_hits_corner() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name="phineas", alert_distance_m=0.34))
    own = Pose2D(0.9573224051474638, 0.5252414265419533, 0.002719849903580318)
    peer = Pose2D(0.8461350880241417, 0.2695530067582689, 0.6365605162204324)
    coord._blocked_since_s = 0.0
    decision = coord._resolve_evasion(
        own, peer, TrafficSituation.SEE_RED, red_positions=((0.95, 0.1),), now_s=5.0
    )
    assert decision.action.value == "tangential_retreat"
    assert decision.evasion_cmd is not None
    assert decision.evasion_cmd.vx_mps < 0.0
    assert decision.evasion_cmd.vy_mps > 0.0
    assert math.hypot(decision.evasion_cmd.vx_mps, decision.evasion_cmd.vy_mps) == pytest.approx(
        0.1
    )


def test_should_keep_tangent_side_until_conflict_clears_then_reset() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name="phineas"))
    first = coord._tangential_retreat_cmd(
        Pose2D(0.5, 0.57, 0.0), Pose2D(0.3, 0.57, 0.0), red_positions=()
    )
    assert first is not None and first.vy_mps < 0.0
    assert coord._tangent_side == -1
    second = coord._tangential_retreat_cmd(
        Pose2D(0.5, 0.35, 0.0), Pose2D(0.3, 0.35, 0.0), red_positions=()
    )
    assert second is not None and second.vy_mps < 0.0
    coord.evaluate(
        Pose2D(0.5, 0.35, 0.0),
        Pose2D(1.0, 0.35, 0.0),
        own_state=PlannerState.PARKED,
        red_positions=(),
        now_s=1.0,
    )
    assert coord._tangent_side is None
    reset_choice = coord._tangential_retreat_cmd(
        Pose2D(0.5, 0.35, 0.0), Pose2D(0.3, 0.35, 0.0), red_positions=()
    )
    assert reset_choice is not None and reset_choice.vy_mps > 0.0


def test_should_hold_instead_of_flipping_a_blocked_latched_tangent_side() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name="phineas"))
    coord._tangent_side = -1
    decision = coord._resolve_evasion(
        Pose2D(1.02, 0.12, 0.0),
        Pose2D(0.82, 0.12, 0.0),
        TrafficSituation.SEE_RED,
        red_positions=(),
        now_s=5.0,
    )
    assert decision.must_wait and decision.evasion_cmd is None
    assert coord._tangent_side == -1


def test_should_hold_when_every_radial_and_tangent_candidate_is_unsafe() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name="phineas"))
    coord._blocked_since_s = 0.0
    decision = coord._resolve_evasion(
        Pose2D(0.5, 0.35, 0.0),
        Pose2D(0.3, 0.35, 0.0),
        TrafficSituation.SEE_RED,
        red_positions=((0.5, 0.35),),
        now_s=5.0,
    )
    assert decision.must_wait and decision.evasion_cmd is None
    assert coord._tangent_side is None


def test_should_give_tangent_a_genuine_outward_velocity_component() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name="phineas"))
    command = coord._tangential_retreat_cmd(
        Pose2D(0.5, 0.35, 0.0), Pose2D(0.3, 0.35, 0.0), red_positions=()
    )
    assert command is not None
    assert command.vx_mps > 0.0
    assert command.vy_mps > 0.0
    assert math.hypot(command.vx_mps, command.vy_mps) == pytest.approx(0.1)


def test_should_allow_safe_radial_exit_without_flipping_latched_orbit_side() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name="phineas"))
    coord._tangent_side = 1
    decision = coord._resolve_evasion(
        Pose2D(0.548417349, 0.344401323, 0.00271985),
        Pose2D(0.757712119, 0.164661723, 0.63656),
        TrafficSituation.SEE_RED,
        red_positions=((0.95, 0.1),),
        now_s=5.0,
    )
    assert decision.action == TrafficAction.RADIAL_RETREAT
    assert decision.evasion_cmd is not None
    assert coord._tangent_side == 1


def test_should_reject_all_retreat_directions_below_validated_horizon_distance() -> None:
    coord = TrafficCoordinator(
        TrafficConfig(robot_name="phineas", deadlock_reverse_distance_m=0.04)
    )
    assert (
        coord._bounded_retreat_decision(
            Pose2D(0.5, 0.35, 0.0),
            Pose2D(0.3, 0.35, 0.0),
            TrafficSituation.SEE_RED,
            red_positions=(),
        )
        is None
    )


def test_should_not_wait_for_stopped_peer_in_traffic_coordinator() -> None:
    coord = TrafficCoordinator(TrafficConfig(robot_name=RobotName.FERB.value))
    own = Pose2D(0.50, 0.35, 0.0)
    peer = Pose2D(0.70, 0.35, 0.0)
    stopped_plan = PlanSnapshot(
        name=RobotName.PHINEAS.value,
        state=PlannerState.STOPPED,
        target_cube_id=0,
        target_pose=peer,
        path=(),
        received_at_s=2.0,
    )

    decision = coord.evaluate(
        own,
        peer,
        own_state=PlannerState.GO_TO_APPROACH,
        red_positions=(),
        now_s=2.0,
        peer_plan=stopped_plan,
    )

    assert decision.action == TrafficAction.HOLD_COURSE
    assert decision.must_wait is False
