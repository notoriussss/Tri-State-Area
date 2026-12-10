"""Unit tests for per-robot scoop parameter derivation and scoop-aware fleet behavior."""

import math

import pytest
from fleet_core.constants import (
    PEER_COLLISION_ALERT_M,
    PlannerState,
    RobotName,
    TrafficSituation,
)
from fleet_core.mission import default_mission_config
from fleet_core.navigation import NavigationConfig
from fleet_core.scoop import (
    build_robot_safety_ellipse,
    compute_traffic_alert_distance_m,
    derive_scoop_parameters,
    ellipses_clearance_m,
)
from fleet_core.state_machine import (
    CollectorStateMachine,
    StateMachineConfig,
)
from fleet_core.traffic import (
    TrafficConfig,
    TrafficCoordinator,
)
from fleet_core.types import (
    Pose2D,
    ScoopGeometry,
    VelocityCmd,
)


def test_should_compute_wider_corridor_and_further_approach_when_scoop_is_larger() -> None:
    short_narrow = ScoopGeometry(
        base_x_m=0.093,
        tip_x_m=0.125,
        base_half_width_m=0.070,
        tip_half_width_m=0.075,
        pocket_depth_m=0.032,
    )
    long_wide = ScoopGeometry(
        base_x_m=0.093,
        tip_x_m=0.195,
        base_half_width_m=0.085,
        tip_half_width_m=0.105,
        pocket_depth_m=0.102,
    )

    short_params = derive_scoop_parameters(short_narrow)
    long_params = derive_scoop_parameters(long_wide)

    assert long_params.corridor_half_width_m > short_params.corridor_half_width_m
    assert long_params.approach_offset_m > short_params.approach_offset_m
    assert long_params.scoop_max_ahead_m > short_params.scoop_max_ahead_m
    assert long_params.scoop_max_lateral_m > short_params.scoop_max_lateral_m


def test_should_stop_earlier_before_red_cube_when_scoop_reach_is_longer() -> None:
    short_params = derive_scoop_parameters(
        ScoopGeometry(
            base_x_m=0.093,
            tip_x_m=0.125,
            base_half_width_m=0.070,
            tip_half_width_m=0.075,
        )
    )
    long_params = derive_scoop_parameters(
        ScoopGeometry(
            base_x_m=0.093,
            tip_x_m=0.195,
            base_half_width_m=0.085,
            tip_half_width_m=0.100,
        )
    )

    assert long_params.red_forward_stop_radius_m > short_params.red_forward_stop_radius_m
    assert (
        long_params.scoop_forward_hazard_half_width_m
        > short_params.scoop_forward_hazard_half_width_m
    )


def test_should_require_less_robot_x_advance_to_deliver_when_scoop_is_longer() -> None:
    short_params = derive_scoop_parameters(
        ScoopGeometry(
            base_x_m=0.093,
            tip_x_m=0.125,
            base_half_width_m=0.075,
            tip_half_width_m=0.080,
        )
    )
    long_params = derive_scoop_parameters(
        ScoopGeometry(
            base_x_m=0.093,
            tip_x_m=0.195,
            base_half_width_m=0.075,
            tip_half_width_m=0.080,
        )
    )
    short_fsm = CollectorStateMachine(
        StateMachineConfig(
            mission=default_mission_config(RobotName.PHINEAS.value),
            navigation=NavigationConfig(corridor_half_width_m=short_params.corridor_half_width_m),
            deliver_scoop_reach_m=short_params.deliver_scoop_reach_m,
        )
    )
    long_fsm = CollectorStateMachine(
        StateMachineConfig(
            mission=default_mission_config(RobotName.FERB.value),
            navigation=NavigationConfig(corridor_half_width_m=long_params.corridor_half_width_m),
            deliver_scoop_reach_m=long_params.deliver_scoop_reach_m,
        )
    )
    slot_xy = (1.21, 0.355)

    short_end_x = short_fsm._deliver_push_end_x(slot_xy)
    long_end_x = long_fsm._deliver_push_end_x(slot_xy)

    assert long_end_x < short_end_x
    assert long_params.deliver_scoop_reach_m == pytest.approx(0.195 - 0.093, abs=1e-6)


def test_should_increase_traffic_alert_distance_when_peer_has_longer_scoop() -> None:
    own_scoop = ScoopGeometry(
        base_x_m=0.093,
        tip_x_m=0.18,
    )

    short_peer_alert = compute_traffic_alert_distance_m(
        own_scoop,
        peer_scoop_tip_x_m=0.12,
    )
    long_peer_alert = compute_traffic_alert_distance_m(
        own_scoop,
        peer_scoop_tip_x_m=0.20,
    )

    assert short_peer_alert >= PEER_COLLISION_ALERT_M
    assert long_peer_alert > short_peer_alert
    assert long_peer_alert == pytest.approx(0.18 + 0.20 + 0.05, abs=1e-6)


def test_should_not_trigger_traffic_conflict_side_by_side_but_trigger_head_on_with_ellipses() -> (
    None
):
    phineas_scoop = ScoopGeometry(
        base_x_m=0.093,
        tip_x_m=0.155,
        base_half_width_m=0.072,
        tip_half_width_m=0.072,
    )
    ferb_scoop = ScoopGeometry(
        base_x_m=0.093,
        tip_x_m=0.117,
        base_half_width_m=0.066,
        tip_half_width_m=0.065,
    )
    coordinator = TrafficCoordinator(
        TrafficConfig(
            robot_name=RobotName.PHINEAS.value,
            own_scoop=phineas_scoop,
            peer_scoop=ferb_scoop,
            own_rear_overhang_m=0.15,
            peer_rear_overhang_m=0.15,
        )
    )
    own_pose = Pose2D(x_m=0.40, y_m=0.49, theta_rad=0.0)
    parallel_peer = Pose2D(x_m=0.40, y_m=0.18, theta_rad=0.0)
    head_on_peer = Pose2D(x_m=0.80, y_m=0.49, theta_rad=math.pi)

    parallel_decision = coordinator.evaluate(
        own_pose,
        parallel_peer,
        own_state=PlannerState.GO_TO_APPROACH,
        red_positions=(),
        now_s=1.0,
        own_cmd=VelocityCmd(vx_mps=0.10, vy_mps=0.0, wz_radps=0.0),
    )
    head_on_decision = coordinator.evaluate(
        own_pose,
        head_on_peer,
        own_state=PlannerState.GO_TO_APPROACH,
        red_positions=(),
        now_s=1.1,
        own_cmd=VelocityCmd(vx_mps=0.10, vy_mps=0.0, wz_radps=0.0),
    )

    assert parallel_decision.situation == TrafficSituation.CLEAR
    assert parallel_decision.must_wait is False
    assert head_on_decision.situation == TrafficSituation.HEAD_ON


def test_should_enclose_rear_overhang_and_scoop_tips_in_fleet_safety_ellipse() -> None:
    scoop = ScoopGeometry(
        base_x_m=0.093,
        tip_x_m=0.155,
        base_half_width_m=0.072,
        tip_half_width_m=0.072,
    )
    pose_a = Pose2D(x_m=0.40, y_m=0.50, theta_rad=0.0)
    pose_b = Pose2D(x_m=0.40, y_m=0.17, theta_rad=0.0)

    e_a = build_robot_safety_ellipse(pose_a, scoop, rear_overhang_m=0.15)
    e_b = build_robot_safety_ellipse(pose_b, scoop, rear_overhang_m=0.15)

    assert ellipses_clearance_m(e_a, e_b) > 0.05
