"""Unit tests for fleet_v4_core.coordination (P2P traffic & zone exclusion)."""

import math

from fleet_v4_core.constants import (
    PlannerState,
    RobotName,
    TrafficAction,
    TrafficSituation,
)
from fleet_v4_core.coordination import (
    CoordinationConfig,
    PeerCoordinator,
)
from fleet_v4_core.types import PlanSnapshot, Pose2D


def test_should_hold_course_when_peer_is_far_or_absent() -> None:
    coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.FERB.value))
    own = Pose2D(0.30, 0.31, 0.0)

    none_dec = coord.evaluate(own, None, own_state=PlannerState.GO_TO_APPROACH, now_s=1.0)
    far_dec = coord.evaluate(
        own,
        Pose2D(0.90, 0.50, math.pi),
        own_state=PlannerState.GO_TO_APPROACH,
        now_s=1.1,
    )

    assert none_dec.action == TrafficAction.HOLD_COURSE and not none_dec.must_wait
    assert far_dec.situation == TrafficSituation.CLEAR and not far_dec.must_wait


def test_should_give_priority_to_carrying_robot_over_empty_robot() -> None:
    ferb = PeerCoordinator(CoordinationConfig(robot_name=RobotName.FERB.value))
    phineas = PeerCoordinator(CoordinationConfig(robot_name=RobotName.PHINEAS.value))
    ferb_pose = Pose2D(0.40, 0.35, 0.0)
    phineas_pose = Pose2D(0.65, 0.35, math.pi)
    ferb_plan = PlanSnapshot("ferb", PlannerState.PUSH, 1, None, (), 1.0)
    phineas_plan = PlanSnapshot("phineas", PlannerState.GO_TO_APPROACH, 2, None, (), 1.0)

    ferb_dec = ferb.evaluate(
        ferb_pose,
        phineas_pose,
        own_state=PlannerState.PUSH,
        now_s=1.05,
        peer_plan=phineas_plan,
    )
    phineas_dec = phineas.evaluate(
        phineas_pose,
        ferb_pose,
        own_state=PlannerState.GO_TO_APPROACH,
        now_s=1.05,
        peer_plan=ferb_plan,
    )

    assert ferb_dec.situation == TrafficSituation.HOLD_PRIORITY
    assert ferb_dec.action == TrafficAction.HOLD_COURSE
    assert phineas_dec.action in (TrafficAction.SIDESTEP_STARBOARD, TrafficAction.WAIT)


def test_should_yield_on_red_starboard_and_hold_on_green_port() -> None:
    coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.FERB.value))
    own = Pose2D(0.50, 0.35, 0.0)

    # Peer entering from our right at 0.28 m (negative bearing -> seeing RED -> yield).
    red_dec = coord.evaluate(
        own,
        Pose2D(0.55, 0.08, math.pi / 2.0),
        own_state=PlannerState.GO_TO_APPROACH,
        now_s=1.0,
    )
    # Peer entering from our left at 0.28 m (positive bearing -> seeing GREEN -> hold course).
    green_dec = coord.evaluate(
        own,
        Pose2D(0.55, 0.62, -math.pi / 2.0),
        own_state=PlannerState.GO_TO_APPROACH,
        now_s=1.1,
    )

    assert red_dec.situation == TrafficSituation.SEE_RED and red_dec.must_wait is True
    assert green_dec.situation == TrafficSituation.SEE_GREEN and green_dec.must_wait is False


def test_should_sidestep_starboard_on_head_on_unless_red_cube_blocks_starboard() -> None:
    coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.FERB.value))
    own = Pose2D(0.45, 0.40, 0.0)
    peer = Pose2D(0.72, 0.40, math.pi)

    clear_dec = coord.evaluate(
        own,
        peer,
        own_state=PlannerState.GO_TO_APPROACH,
        now_s=1.0,
        red_cubes_xy=(),
    )
    # Red cube at starboard (0.45, 0.22) blocks -vy sidestep -> must WAIT safely.
    blocked_dec = coord.evaluate(
        own,
        peer,
        own_state=PlannerState.GO_TO_APPROACH,
        now_s=1.1,
        red_cubes_xy=((0.45, 0.22),),
    )

    assert clear_dec.action == TrafficAction.SIDESTEP_STARBOARD
    assert clear_dec.evasion_cmd is not None and clear_dec.evasion_cmd.vy_mps < 0.0
    assert blocked_dec.action == TrafficAction.WAIT and blocked_dec.must_wait is True


def test_should_execute_safe_deadlock_reverse_after_waiting_beyond_timeout() -> None:
    coord = PeerCoordinator(
        CoordinationConfig(robot_name=RobotName.FERB.value, deadlock_timeout_s=2.5)
    )
    own = Pose2D(0.50, 0.35, 0.0)
    peer = Pose2D(0.55, 0.15, math.pi / 2.0)

    first = coord.evaluate(own, peer, own_state=PlannerState.GO_TO_APPROACH, now_s=10.0)
    after = coord.evaluate(own, peer, own_state=PlannerState.GO_TO_APPROACH, now_s=12.6)

    assert first.action == TrafficAction.WAIT and first.must_wait is True
    assert after.action == TrafficAction.DEADLOCK_REVERSE
    assert after.evasion_cmd is not None and after.evasion_cmd.vx_mps < 0.0


def test_should_enforce_065m_zone_exclusion_when_peer_holds_delivery_zone() -> None:
    coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.FERB.value))
    near_notch = Pose2D(0.56, 0.31, 0.0)

    dec = coord.evaluate(
        near_notch,
        Pose2D(1.05, 0.38, 0.0),
        own_state=PlannerState.PUSH,
        now_s=2.0,
        zone_occupant=RobotName.PHINEAS.value,
    )

    assert dec.situation == TrafficSituation.ZONE_EXCLUSION
    assert dec.action == TrafficAction.WAIT
    assert dec.must_wait is True


def test_should_clear_zone_with_any_safe_step_when_sidestep_and_reverse_are_blocked() -> None:
    coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.PHINEAS.value))
    # Empty robot facing west near the notch: a red cube blocks the strafe away from the peer
    # and reversing would drive it east into the notch; only stepping forward (west) clears.
    own = Pose2D(0.95, 0.39, math.pi)
    peer = Pose2D(0.72, 0.20, 0.0)
    peer_plan = PlanSnapshot("ferb", PlannerState.DELIVER, 4, None, (), 2.0)

    dec = coord.evaluate(
        own,
        peer,
        own_state=PlannerState.IDLE,
        now_s=2.0,
        red_cubes_xy=((0.95, 0.46),),
        peer_plan=peer_plan,
    )

    assert dec.situation == TrafficSituation.ZONE_EXCLUSION
    assert dec.action == TrafficAction.CLEAR_ZONE
    assert dec.must_wait is False
    assert dec.evasion_cmd is not None
    assert dec.evasion_cmd.vx_mps > 0.0


def test_should_wait_in_zone_exclusion_when_carrying_a_cube() -> None:
    coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.PHINEAS.value))
    peer_plan = PlanSnapshot("ferb", PlannerState.LEAVE, 4, None, (), 2.0)

    dec = coord.evaluate(
        Pose2D(0.70, 0.40, 0.0),
        Pose2D(0.95, 0.31, math.pi),
        own_state=PlannerState.PUSH,
        now_s=2.0,
        peer_plan=peer_plan,
    )

    assert dec.action == TrafficAction.WAIT
    assert dec.evasion_cmd is None


def test_should_ignore_yield_rules_when_peer_is_offline_or_stopped() -> None:
    coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.PHINEAS.value))
    own = Pose2D(0.45, 0.35, 0.0)
    ferb = Pose2D(0.50, 0.12, 0.0)
    stopped_plan = PlanSnapshot("ferb", PlannerState.STOPPED, 0, None, (), 2.0)

    offline_dec = coord.evaluate(
        own,
        ferb,
        own_state=PlannerState.GO_TO_APPROACH,
        now_s=2.0,
        is_peer_offline=True,
    )
    stopped_dec = coord.evaluate(
        own,
        ferb,
        own_state=PlannerState.GO_TO_APPROACH,
        now_s=2.1,
        peer_plan=stopped_plan,
    )
    perry_zone_dec = coord.evaluate(
        Pose2D(0.75, 0.40, 0.0),
        ferb,
        own_state=PlannerState.PUSH,
        now_s=2.2,
        zone_occupant="perry",
        is_peer_offline=True,
    )

    assert offline_dec.situation == TrafficSituation.CLEAR and offline_dec.must_wait is False
    assert stopped_dec.situation == TrafficSituation.CLEAR and stopped_dec.must_wait is False
    assert perry_zone_dec.situation == TrafficSituation.ZONE_EXCLUSION


def test_should_allow_idle_robot_to_retreat_home_past_notch_clear_x_when_perry_holds_zone() -> None:
    coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.FERB.value))
    own = Pose2D(0.675, 0.331, 0.0)
    phineas = Pose2D(0.24, 0.47, 0.0)

    dec = coord.evaluate(
        own,
        phineas,
        own_state=PlannerState.IDLE,
        now_s=5.0,
        zone_occupant="perry",
    )

    assert dec.situation == TrafficSituation.CLEAR
    assert dec.must_wait is False


def test_should_use_world_step_or_creep_clear_zone_when_pinned_diagonal_near_wall() -> None:
    coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.PHINEAS.value))
    own = Pose2D(0.931, 0.520, -2.557)
    peer = Pose2D(0.678, 0.361, 0.01)
    peer_plan = PlanSnapshot("ferb", PlannerState.DELIVER, 4, None, (), 2.0)

    dec = coord.evaluate(
        own,
        peer,
        own_state=PlannerState.IDLE,
        now_s=2.0,
        red_cubes_xy=((0.38, 0.35), (0.82, 0.56)),
        peer_plan=peer_plan,
    )

    assert dec.action == TrafficAction.CLEAR_ZONE
    assert dec.evasion_cmd is not None
    assert math.hypot(dec.evasion_cmd.vx_mps, dec.evasion_cmd.vy_mps) > 0.0


def test_should_pick_safe_deadlock_escape_when_straight_reverse_hits_wall_limit() -> None:
    coord = PeerCoordinator(
        CoordinationConfig(robot_name=RobotName.PHINEAS.value, deadlock_timeout_s=2.5)
    )
    own = Pose2D(0.742, 0.519, -0.64)
    peer = Pose2D(0.601, 0.256, 0.27)

    coord.evaluate(own, peer, own_state=PlannerState.IDLE, now_s=10.0)
    after = coord.evaluate(own, peer, own_state=PlannerState.IDLE, now_s=12.6)

    assert after.action == TrafficAction.DEADLOCK_REVERSE
    assert after.evasion_cmd is not None
    assert abs(after.evasion_cmd.vy_mps) > 0.0 or after.evasion_cmd.vx_mps != 0.0


def test_should_assign_clear_for_peer_to_free_robot_and_wait_to_trapped_peer() -> None:
    free_coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.FERB.value))
    trapped_coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.PHINEAS.value))
    trapped_pose = Pose2D(0.12, 0.13, 0.0)
    free_pose = Pose2D(0.36, 0.25, math.pi)
    red_cubes = ((0.12, 0.30), (0.30, 0.10))

    free_dec = free_coord.evaluate(
        free_pose,
        trapped_pose,
        own_state=PlannerState.GO_TO_APPROACH,
        now_s=1.0,
        red_cubes_xy=red_cubes,
        own_goal_xy=(0.80, 0.35),
    )
    trapped_dec = trapped_coord.evaluate(
        trapped_pose,
        free_pose,
        own_state=PlannerState.GO_TO_APPROACH,
        now_s=1.0,
        red_cubes_xy=red_cubes,
    )

    assert free_dec.action == TrafficAction.CLEAR_FOR_PEER
    assert free_dec.evasion_cmd is not None
    assert free_dec.evasion_cmd.vx_mps != 0.0 or free_dec.evasion_cmd.vy_mps != 0.0
    assert trapped_dec.action == TrafficAction.WAIT
    assert trapped_dec.must_wait is True


def test_should_respect_deliver_priority_over_asymmetric_mobility() -> None:
    coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.FERB.value))
    own = Pose2D(0.75, 0.35, 0.0)
    trapped_peer = Pose2D(0.55, 0.14, 0.0)
    red_cubes = ((0.40, 0.14), (0.55, 0.30))

    dec = coord.evaluate(
        own,
        trapped_peer,
        own_state=PlannerState.DELIVER,
        now_s=1.0,
        red_cubes_xy=red_cubes,
    )

    assert dec.action == TrafficAction.HOLD_COURSE
    assert dec.must_wait is False


def test_should_keep_clearer_role_locked_during_hysteresis_window() -> None:
    coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.FERB.value))
    trapped_pose = Pose2D(0.12, 0.13, 0.0)
    free_pose = Pose2D(0.36, 0.25, math.pi)
    red_cubes = ((0.12, 0.30), (0.30, 0.10))

    first = coord.evaluate(
        free_pose,
        trapped_pose,
        own_state=PlannerState.GO_TO_APPROACH,
        now_s=10.0,
        red_cubes_xy=red_cubes,
    )
    second = coord.evaluate(
        Pose2D(0.34, 0.26, math.pi),
        Pose2D(0.18, 0.16, 0.0),
        own_state=PlannerState.GO_TO_APPROACH,
        now_s=10.5,
        red_cubes_xy=red_cubes,
    )

    assert first.action == TrafficAction.CLEAR_FOR_PEER
    assert second.action == TrafficAction.CLEAR_FOR_PEER


def test_should_bias_clear_direction_toward_own_goal_when_opening_space() -> None:
    coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.FERB.value))
    own = Pose2D(0.36, 0.25, math.pi)
    trapped_peer = Pose2D(0.12, 0.13, 0.0)
    red_cubes = ((0.12, 0.30), (0.30, 0.10))

    dec_north_goal = coord.evaluate(
        own,
        trapped_peer,
        own_state=PlannerState.GO_TO_APPROACH,
        now_s=1.0,
        red_cubes_xy=red_cubes,
        own_goal_xy=(0.85, 0.60),
    )

    assert dec_north_goal.action == TrafficAction.CLEAR_FOR_PEER
    assert dec_north_goal.evasion_cmd is not None
    assert dec_north_goal.evasion_cmd.vx_mps < 0.0
    assert dec_north_goal.evasion_cmd.vy_mps < 0.0
