"""Unit tests for fleet_v3_core.coordination (P2P traffic & zone exclusion)."""

import math

from fleet_v3_core.constants import (
    PlannerState,
    RobotName,
    TrafficAction,
    TrafficSituation,
)
from fleet_v3_core.coordination import (
    CoordinationConfig,
    PeerCoordinator,
)
from fleet_v3_core.types import PlanSnapshot, Pose2D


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


def test_should_enforce_055m_zone_exclusion_when_peer_holds_delivery_zone() -> None:
    coord = PeerCoordinator(CoordinationConfig(robot_name=RobotName.FERB.value))
    near_notch = Pose2D(0.75, 0.31, 0.0)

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
