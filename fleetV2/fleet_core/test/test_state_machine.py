"""Unit tests for the unified autonomous CollectorStateMachine."""

import math
from dataclasses import replace

import pytest
from fleet_core.constants import (
    DEFAULT_ENABLED_OUTER_EXCURSION_M,
    DEFAULT_PARK_LOWER_XY,
    DEFAULT_PARK_UPPER_XY,
    DEFAULT_PRE_ZONE_LOWER_Y_M,
    DEFAULT_PRE_ZONE_UPPER_Y_M,
    ZONE_GREEN_LINE_X_M,
    CubeColor,
    DeliverPhase,
    ExclusionReason,
    ExtractMotion,
    ObstacleKind,
    ObstacleLevel,
    PlannerLogEventKind,
    PlannerState,
    PlanResultKind,
    PoseSource,
    PushMode,
    RobotName,
    StallReason,
    VirtualSensorEvent,
)
from fleet_core.navigation import (
    NavigationConfig,
    PushPlan,
    compute_approach_pose,
    is_inside_virtual_margin,
    is_rear_clear_for_camera,
)
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    StateMachineConfig,
    apply_obstacle_guard,
    compute_line_escape_cmd,
    default_state_machine_config,
)
from fleet_core.types import (
    ZERO_VELOCITY_CMD,
    CubeObservation,
    Pose2D,
    RobotObservation,
    RobotObstacles,
    RobotSensors,
    VelocityCmd,
    VirtualSensorsSnapshot,
    WorldSnapshot,
)
from fleet_core.world_model import (
    WorldModel,
    WorldModelConfig,
)


def _make_world_model(
    robot_name: str = RobotName.PHINEAS.value,
    peer_name: str = RobotName.FERB.value,
) -> WorldModel:
    return WorldModel(
        WorldModelConfig(
            robot_name=robot_name,
            peer_name=peer_name,
        )
    )


def _update_scene(
    model: WorldModel,
    *,
    now_s: float,
    robot_pose: Pose2D,
    cubes: tuple[CubeObservation, ...],
    events: tuple[str, ...] = (),
    in_zone: bool = False,
    robot_name: str = RobotName.PHINEAS.value,
) -> None:
    model.update_world(
        WorldSnapshot(
            received_at_s=now_s,
            cubes=cubes,
            robots=(
                RobotObservation(
                    name=robot_name,
                    x_m=robot_pose.x_m,
                    y_m=robot_pose.y_m,
                    theta_rad=robot_pose.theta_rad,
                    confidence=0.95,
                ),
            ),
        )
    )
    model.update_sensors(
        VirtualSensorsSnapshot(
            received_at_s=now_s,
            robot_distance_m=-1.0,
            robots_in_zone=(robot_name,) if in_zone else (),
            per_robot={
                robot_name: RobotSensors(
                    name=robot_name,
                    nearest_red_id=0,
                    nearest_red_dist_m=-1.0,
                    events=events,
                ),
            },
        )
    )


def test_should_enter_stopped_with_zero_velocity_when_camera_is_stale() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.30, 0.45, 0.0),
        cubes=(CubeObservation(1, CubeColor.BLUE, 0.50, 0.45, 0.95),),
    )

    out = fsm.step(
        model,
        CycleInputs(now_s=1.6, dt_s=0.05, line_detected=False),
    )

    assert out.state == PlannerState.STOPPED
    assert out.cmd == ZERO_VELOCITY_CMD


def test_should_command_inward_non_forward_escape_when_line_is_detected() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    pose_at_left_edge = Pose2D(0.08, 0.35, 3.14159)
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=pose_at_left_edge,
        cubes=(CubeObservation(1, CubeColor.BLUE, 0.50, 0.45, 0.95),),
    )

    escape_out = fsm.step(
        model,
        CycleInputs(now_s=2.0, dt_s=0.05, line_detected=True),
    )
    direct_cmd = compute_line_escape_cmd(Pose2D(0.58, 0.05, 0.0))

    assert escape_out.allow_line_escape is True
    assert escape_out.cmd.vx_mps <= 0.0
    assert direct_cmd.vx_mps <= 0.0
    assert direct_cmd.vy_mps > 0.0


def test_should_complete_full_delivery_cycle_when_nominal() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    lane_y = DEFAULT_PRE_ZONE_UPPER_Y_M

    # 1) IDLE -> GO_TO_APPROACH
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.20, lane_y, 0.0),
        cubes=(CubeObservation(7, CubeColor.BLUE, 0.50, lane_y, 0.95),),
    )
    out_approach = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # 2) At approach pose A=(0.36, lane_y, 0.0) -> PUSH
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(0.36, lane_y, 0.0),
        cubes=(CubeObservation(7, CubeColor.BLUE, 0.50, lane_y, 0.95),),
    )
    out_push = fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))

    # 3) Cube reaches pre-zone (x >= 0.80) -> REQUEST_ZONE (waiting for Perry)
    _update_scene(
        model,
        now_s=3.0,
        robot_pose=Pose2D(0.73, lane_y, 0.0),
        cubes=(CubeObservation(7, CubeColor.BLUE, 0.85, lane_y, 0.95),),
    )
    out_req = fsm.step(
        model,
        CycleInputs(now_s=3.0, dt_s=0.05, line_detected=False, zone_granted=False),
    )

    # 4) Perry grants turn -> DELIVER
    out_deliver = fsm.step(
        model,
        CycleInputs(now_s=3.1, dt_s=0.05, line_detected=False, zone_granted=True),
    )

    # 5) Cube crosses green line deeply (>= 1.19 m) -> LEAVE (straight reverse, no rotation)
    _update_scene(
        model,
        now_s=4.0,
        robot_pose=Pose2D(1.08, 0.355, 0.0),
        cubes=(CubeObservation(7, CubeColor.BLUE, 1.20, 0.355, 0.95),),
        in_zone=True,
    )
    out_leave = fsm.step(
        model,
        CycleInputs(now_s=4.0, dt_s=0.05, line_detected=False, zone_granted=True),
    )

    # 6) Overhead emits left:zone once past leave_clear_x_m -> release_zone=True & back to IDLE
    _update_scene(
        model,
        now_s=5.0,
        robot_pose=Pose2D(0.78, 0.355, 0.0),
        cubes=(CubeObservation(7, CubeColor.BLUE, 1.20, 0.355, 0.95),),
        events=(VirtualSensorEvent.LEFT_ZONE.value,),
        in_zone=False,
    )
    out_done = fsm.step(
        model,
        CycleInputs(now_s=5.0, dt_s=0.05, line_detected=False, zone_granted=True),
    )

    assert out_approach.state == PlannerState.GO_TO_APPROACH
    assert out_push.state == PlannerState.PUSH
    assert out_req.state == PlannerState.REQUEST_ZONE
    assert out_req.want_zone is True
    assert out_deliver.state == PlannerState.DELIVER
    assert out_leave.state == PlannerState.LEAVE
    assert out_leave.cmd.vx_mps < 0.0
    assert out_leave.cmd.vy_mps == pytest.approx(0.0)
    assert out_leave.cmd.wz_radps == pytest.approx(0.0)
    assert out_done.state == PlannerState.IDLE
    assert out_done.release_zone is True
    assert out_done.delivered_color == CubeColor.BLUE


def test_should_recover_and_retry_when_cube_slips_off_scoop() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    lane_y = DEFAULT_PRE_ZONE_UPPER_Y_M

    # Enter PUSH at approach pose
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.36, lane_y, 0.0),
        cubes=(CubeObservation(3, CubeColor.BLUE, 0.50, lane_y, 0.95),),
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # Cube slips 15 cm sideways out of scoop -> debounced until >= 0.35 s, then RECOVER
    _update_scene(
        model,
        now_s=1.1,
        robot_pose=Pose2D(0.38, lane_y, 0.0),
        cubes=(CubeObservation(3, CubeColor.BLUE, 0.50, lane_y + 0.15, 0.95),),
    )
    out_debouncing = fsm.step(model, CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False))
    _update_scene(
        model,
        now_s=1.5,
        robot_pose=Pose2D(0.38, lane_y, 0.0),
        cubes=(CubeObservation(3, CubeColor.BLUE, 0.50, lane_y + 0.15, 0.95),),
    )
    out_slip = fsm.step(model, CycleInputs(now_s=1.5, dt_s=0.05, line_detected=False))
    out_backing = fsm.step(model, CycleInputs(now_s=1.55, dt_s=0.05, line_detected=False))

    # Robot completes 12 cm straight backup -> GO_TO_APPROACH
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(0.25, lane_y, 0.0),
        cubes=(CubeObservation(3, CubeColor.BLUE, 0.50, lane_y + 0.15, 0.95),),
    )
    out_recovered = fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))

    assert out_debouncing.state == PlannerState.PUSH
    assert out_slip.state == PlannerState.RECOVER
    assert out_backing.cmd.vx_mps < 0.0
    assert out_recovered.state == PlannerState.GO_TO_APPROACH


def test_should_realign_without_cube_in_deliver_when_heading_50deg_off_slot() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    cfg = default_state_machine_config(RobotName.FERB.value)
    fsm = CollectorStateMachine(cfg)
    slot_xy = (1.205, 0.355)

    # 1) Ferb arrives at cube-aligned approach pose and starts pushing toward pre-zone
    start_cube = CubeObservation(35, CubeColor.YELLOW, 0.77, 0.38, 0.95)
    start_approach = compute_approach_pose(
        (start_cube.x_m, start_cube.y_m),
        cfg.mission.pre_zone_goal_xy,
        offset_m=cfg.navigation.approach_offset_m,
    )
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=start_approach,
        cubes=(start_cube,),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # 2) Pre-zone reached inside zone y range with robot heading -0.95 rad (~54 deg off slot)
    cube_at_pre_zone = CubeObservation(35, CubeColor.YELLOW, 0.85, 0.30, 0.95)
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(0.76, 0.39, -0.95),
        cubes=(cube_at_pre_zone,),
        robot_name=RobotName.FERB.value,
    )
    out_req = fsm.step(
        model,
        CycleInputs(
            now_s=2.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=False,
            delivery_slot_xy=slot_xy,
        ),
    )

    # 3) Perry grants zone -> DELIVER starts ALIGN_BACKOFF (keeps 0.15 m margin & lease)
    out_backoff = fsm.step(
        model,
        CycleInputs(
            now_s=2.1,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )
    phase_backoff = fsm.deliver_phase

    # 4) Backed off 12 cm straight away from cube -> ALIGN_APPROACH
    _update_scene(
        model,
        now_s=3.0,
        robot_pose=Pose2D(0.69, 0.49, -0.95),
        cubes=(cube_at_pre_zone,),
        robot_name=RobotName.FERB.value,
    )
    out_to_approach = fsm.step(
        model,
        CycleInputs(
            now_s=3.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )
    phase_approach = fsm.deliver_phase

    # 5) Aligned behind cube toward slot -> STRAIGHT_PUSH with zero angular spin
    aligned_pose = compute_approach_pose(
        (cube_at_pre_zone.x_m, cube_at_pre_zone.y_m),
        slot_xy,
        offset_m=cfg.navigation.approach_offset_m,
    )
    _update_scene(
        model,
        now_s=4.0,
        robot_pose=aligned_pose,
        cubes=(cube_at_pre_zone,),
        robot_name=RobotName.FERB.value,
    )
    out_straight = fsm.step(
        model,
        CycleInputs(
            now_s=4.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )
    phase_straight = fsm.deliver_phase

    assert out_req.state == PlannerState.REQUEST_ZONE
    assert out_backoff.state == PlannerState.DELIVER
    assert phase_backoff == DeliverPhase.ALIGN_BACKOFF
    assert out_backoff.want_zone is True
    assert out_backoff.cmd.vx_mps < 0.0
    assert out_backoff.cmd.wz_radps == pytest.approx(0.0)
    assert out_to_approach.state == PlannerState.DELIVER
    assert phase_approach == DeliverPhase.ALIGN_APPROACH
    assert out_to_approach.want_zone is True
    assert out_straight.state == PlannerState.DELIVER
    assert phase_straight == DeliverPhase.STRAIGHT_PUSH
    assert out_straight.cmd.vx_mps > 0.0
    assert out_straight.cmd.vy_mps == pytest.approx(0.0)
    assert out_straight.cmd.wz_radps == pytest.approx(0.0)


def test_should_push_straight_with_zero_wz_when_aligned_with_delivery_slot() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    slot_xy = (1.205, 0.355)
    lane_y = DEFAULT_PRE_ZONE_UPPER_Y_M

    # 1) Enter PUSH behind blue cube, then reach pre-zone aligned with slot
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.36, lane_y, 0.0),
        cubes=(CubeObservation(10, CubeColor.BLUE, 0.50, lane_y, 0.95),),
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    _update_scene(
        model,
        now_s=1.5,
        robot_pose=Pose2D(0.73, 0.36, 0.0),
        cubes=(CubeObservation(10, CubeColor.BLUE, 0.85, 0.36, 0.95),),
    )
    fsm.step(
        model,
        CycleInputs(
            now_s=1.5,
            dt_s=0.05,
            line_detected=False,
            zone_granted=False,
            delivery_slot_xy=slot_xy,
        ),
    )
    out_deliver = fsm.step(
        model,
        CycleInputs(
            now_s=1.6,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(1.08, 0.355, 0.0),
        cubes=(CubeObservation(10, CubeColor.BLUE, 1.20, 0.355, 0.95),),
        in_zone=True,
    )
    out_leave = fsm.step(
        model,
        CycleInputs(
            now_s=2.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    assert out_deliver.state == PlannerState.DELIVER
    assert fsm.deliver_phase == DeliverPhase.STRAIGHT_PUSH
    assert out_deliver.cmd.vx_mps > 0.0
    assert out_deliver.cmd.vy_mps == pytest.approx(0.0)
    assert out_deliver.cmd.wz_radps == pytest.approx(0.0)
    assert out_deliver.want_zone is True
    assert out_leave.state == PlannerState.LEAVE


def test_should_debounce_scoop_check_in_deliver_before_recovering() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    slot_xy = (1.205, 0.355)
    lane_y = DEFAULT_PRE_ZONE_UPPER_Y_M

    # Enter PUSH -> REQUEST_ZONE -> DELIVER in STRAIGHT_PUSH
    _update_scene(
        model,
        now_s=0.9,
        robot_pose=Pose2D(0.36, lane_y, 0.0),
        cubes=(CubeObservation(11, CubeColor.BLUE, 0.50, lane_y, 0.95),),
    )
    fsm.step(model, CycleInputs(now_s=0.9, dt_s=0.05, line_detected=False))
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.73, lane_y, 0.0),
        cubes=(CubeObservation(11, CubeColor.BLUE, 0.85, lane_y, 0.95),),
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    fsm.step(
        model,
        CycleInputs(
            now_s=1.1,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    # Brief 0.20 s lateral glitch outside 0.11 m scoop limit stays in DELIVER
    _update_scene(
        model,
        now_s=1.2,
        robot_pose=Pose2D(0.80, 0.36, 0.0),
        cubes=(CubeObservation(11, CubeColor.BLUE, 0.92, 0.52, 0.95),),
    )
    out_glitch_start = fsm.step(
        model,
        CycleInputs(
            now_s=1.2,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )
    _update_scene(
        model,
        now_s=1.4,
        robot_pose=Pose2D(0.80, 0.36, 0.0),
        cubes=(CubeObservation(11, CubeColor.BLUE, 0.92, 0.52, 0.95),),
    )
    out_glitch_mid = fsm.step(
        model,
        CycleInputs(
            now_s=1.4,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    # Cube returns inside scoop -> debounce resets
    _update_scene(
        model,
        now_s=1.45,
        robot_pose=Pose2D(0.80, 0.36, 0.0),
        cubes=(CubeObservation(11, CubeColor.BLUE, 0.92, 0.38, 0.95),),
    )
    out_resumed = fsm.step(
        model,
        CycleInputs(
            now_s=1.45,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    # Sustained loss >= 0.35 s transitions to RECOVER
    _update_scene(
        model,
        now_s=1.6,
        robot_pose=Pose2D(0.82, 0.36, 0.0),
        cubes=(CubeObservation(11, CubeColor.BLUE, 0.94, 0.55, 0.95),),
    )
    fsm.step(
        model,
        CycleInputs(
            now_s=1.6,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(0.82, 0.36, 0.0),
        cubes=(CubeObservation(11, CubeColor.BLUE, 0.94, 0.55, 0.95),),
    )
    out_recover = fsm.step(
        model,
        CycleInputs(
            now_s=2.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    assert out_glitch_start.state == PlannerState.DELIVER
    assert out_glitch_start.want_zone is True
    assert out_glitch_mid.state == PlannerState.DELIVER
    assert out_glitch_mid.want_zone is True
    assert out_resumed.state == PlannerState.DELIVER
    assert out_resumed.cmd.vx_mps > 0.0
    assert out_recover.state == PlannerState.RECOVER


def test_should_reidentify_same_color_cube_when_overhead_changes_id() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    lane_y = DEFAULT_PRE_ZONE_LOWER_Y_M

    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.36, lane_y, 0.0),
        cubes=(CubeObservation(35, CubeColor.YELLOW, 0.50, lane_y, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_push = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # Overhead drops ID 35 and assigns ID 59 at nearly the same position
    _update_scene(
        model,
        now_s=1.1,
        robot_pose=Pose2D(0.39, lane_y, 0.0),
        cubes=(CubeObservation(59, CubeColor.YELLOW, 0.52, lane_y + 0.01, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_reid = fsm.step(model, CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False))

    assert out_push.state == PlannerState.PUSH
    assert out_reid.state == PlannerState.PUSH
    assert fsm.target_cube_id == 59


def test_should_deliver_when_cube_is_occluded_or_behind_scoop_and_robot_reaches_push_end() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    slot_xy = (1.205, 0.355)
    lane_y = DEFAULT_PRE_ZONE_LOWER_Y_M

    # 1) Ferb pushes yellow cube 361 to pre-zone and enters DELIVER in STRAIGHT_PUSH
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.36, lane_y, 0.0),
        cubes=(CubeObservation(361, CubeColor.YELLOW, 0.50, lane_y, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(0.73, 0.34, 0.0),
        cubes=(CubeObservation(361, CubeColor.YELLOW, 0.85, 0.34, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))
    fsm.step(
        model,
        CycleInputs(
            now_s=2.1,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    # 2) Cube freezes behind scoop at (0.85, 0.34) while robot pushes to x=0.95 -> keeps pushing
    _update_scene(
        model,
        now_s=3.0,
        robot_pose=Pose2D(0.95, 0.34, 0.0),
        cubes=(CubeObservation(361, CubeColor.YELLOW, 0.85, 0.34, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_frozen = fsm.step(
        model,
        CycleInputs(
            now_s=3.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    # 3) Cube disappears completely while robot pushes to x=1.02 -> still pushes, no RECOVER
    _update_scene(
        model,
        now_s=3.5,
        robot_pose=Pose2D(1.02, 0.35, 0.0),
        cubes=(),
        robot_name=RobotName.FERB.value,
    )
    out_missing = fsm.step(
        model,
        CycleInputs(
            now_s=3.5,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    # 4) Robot reaches push_end_x (> 1.160 m) -> LEAVE with delivered_ok=True
    _update_scene(
        model,
        now_s=4.0,
        robot_pose=Pose2D(1.162, 0.35, 0.0),
        cubes=(),
        robot_name=RobotName.FERB.value,
    )
    out_leave = fsm.step(
        model,
        CycleInputs(
            now_s=4.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    # 5) Robot clears zone -> release_zone=True and delivered_color=YELLOW
    _update_scene(
        model,
        now_s=5.0,
        robot_pose=Pose2D(0.78, 0.35, 0.0),
        cubes=(),
        events=(VirtualSensorEvent.LEFT_ZONE.value,),
        robot_name=RobotName.FERB.value,
    )
    out_done = fsm.step(
        model,
        CycleInputs(
            now_s=5.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    assert out_frozen.state == PlannerState.DELIVER
    assert out_frozen.cmd.vx_mps > 0.0
    assert out_missing.state == PlannerState.DELIVER
    assert out_missing.cmd.vx_mps > 0.0
    assert out_leave.state == PlannerState.LEAVE
    assert out_leave.cmd.vx_mps < 0.0
    assert out_done.state == PlannerState.IDLE
    assert out_done.release_zone is True
    assert out_done.delivered_color == CubeColor.YELLOW


def test_should_not_enter_push_when_cube_has_large_lateral_error_at_approach() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    lane_y = DEFAULT_PRE_ZONE_UPPER_Y_M

    # Select cube at (0.50, lane_y) -> approach is (0.36, lane_y, 0.0)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.20, lane_y, 0.0),
        cubes=(CubeObservation(40, CubeColor.BLUE, 0.50, lane_y, 0.95),),
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # Robot reaches old approach (0.36, lane_y, 0.0) but cube shifted 18 cm laterally
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(0.36, lane_y, 0.0),
        cubes=(CubeObservation(40, CubeColor.BLUE, 0.50, 0.22, 0.95),),
    )
    out = fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))

    assert out.state == PlannerState.GO_TO_APPROACH
    assert out.plan.target_pose.y_m < 0.30


def test_should_apply_obstacle_slow_and_stop_only_toward_hazards() -> None:
    forward_cmd = VelocityCmd(vx_mps=0.14, vy_mps=0.0, wz_radps=0.2)
    reverse_cmd = VelocityCmd(vx_mps=-0.12, vy_mps=0.0, wz_radps=0.0)
    stop_red_ahead = RobotObstacles(
        name=RobotName.FERB.value,
        sectors_m=(0.12, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5),
        level=ObstacleLevel.STOP,
        time_to_collision_s=0.4,
        nearest_kind=ObstacleKind.RED_CUBE.value,
        nearest_dist_m=0.12,
        nearest_bearing_rad=0.0,
    )
    slow_robot_ahead = RobotObstacles(
        name=RobotName.FERB.value,
        sectors_m=(0.24, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5),
        level=ObstacleLevel.SLOW,
        time_to_collision_s=1.0,
        nearest_kind=ObstacleKind.ROBOT.value,
        nearest_dist_m=0.24,
        nearest_bearing_rad=0.1,
    )
    stop_cube_ahead = RobotObstacles(
        name=RobotName.FERB.value,
        sectors_m=(0.05, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5),
        level=ObstacleLevel.STOP,
        time_to_collision_s=0.2,
        nearest_kind=ObstacleKind.CUBE.value,
        nearest_dist_m=0.05,
        nearest_bearing_rad=0.0,
    )

    stopped = apply_obstacle_guard(forward_cmd, stop_red_ahead)
    backing_away = apply_obstacle_guard(reverse_cmd, stop_red_ahead)
    slowed = apply_obstacle_guard(forward_cmd, slow_robot_ahead, slow_scale=0.5)
    pushing_cube = apply_obstacle_guard(forward_cmd, stop_cube_ahead)

    assert stopped == ZERO_VELOCITY_CMD
    assert backing_away == reverse_cmd
    assert slowed.vx_mps == pytest.approx(0.07)
    assert slowed.wz_radps == pytest.approx(0.2)
    assert pushing_cube == forward_cmd
    assert math.isfinite(slowed.vx_mps)


def test_should_park_when_no_own_cubes_remain_and_pause_on_traffic_wait() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.50, 0.35, 0.0),
        cubes=(CubeObservation(2, CubeColor.YELLOW, 0.60, 0.25, 0.95),),
    )

    out_parked = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    out_wait = fsm.step(
        model,
        CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False, traffic_must_wait=True),
    )
    out_resume = fsm.step(
        model,
        CycleInputs(now_s=1.2, dt_s=0.05, line_detected=False, traffic_must_wait=False),
    )

    assert out_parked.state == PlannerState.PARKED
    assert out_parked.plan.state == PlannerState.PARKED
    assert out_wait.state == PlannerState.WAIT
    assert out_wait.cmd == ZERO_VELOCITY_CMD
    assert out_resume.state == PlannerState.PARKED


def test_should_replan_push_when_cube_cross_track_drift_exceeds_5cm() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    lane_y = DEFAULT_PRE_ZONE_LOWER_Y_M

    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.36, lane_y, 0.0),
        cubes=(CubeObservation(21, CubeColor.YELLOW, 0.50, lane_y, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_push = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # Cube drifts 7 cm sideways off the push line while still inside scoop envelope
    _update_scene(
        model,
        now_s=1.4,
        robot_pose=Pose2D(0.45, lane_y - 0.05, 0.0),
        cubes=(CubeObservation(21, CubeColor.YELLOW, 0.59, lane_y - 0.07, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_replan = fsm.step(model, CycleInputs(now_s=1.4, dt_s=0.05, line_detected=False))

    assert out_push.state == PlannerState.PUSH
    assert out_replan.state == PlannerState.GO_TO_APPROACH


def test_should_keep_15cm_border_margin_in_deliver_realign_and_abort_safely() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    lane_y = DEFAULT_PRE_ZONE_LOWER_Y_M
    slot_xy = (1.205, 0.355)

    # 1) Enter PUSH then REQUEST_ZONE inside safe bounds
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.36, lane_y, 0.0),
        cubes=(CubeObservation(21, CubeColor.YELLOW, 0.50, lane_y, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(0.73, lane_y, 0.0),
        cubes=(CubeObservation(21, CubeColor.YELLOW, 0.85, lane_y, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(
        model,
        CycleInputs(
            now_s=2.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=False,
            delivery_slot_xy=slot_xy,
        ),
    )

    # 2) Cube is near bottom border at (0.85, 0.14) while heading is >20 deg off slot
    # Approach pose (0.71, 0.07) violates 0.15 m margin -> abort safely to LEAVE
    _update_scene(
        model,
        now_s=2.1,
        robot_pose=Pose2D(0.73, 0.30, -0.1),
        cubes=(CubeObservation(21, CubeColor.YELLOW, 0.85, 0.14, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_abort = fsm.step(
        model,
        CycleInputs(
            now_s=2.1,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    assert out_abort.state == PlannerState.IDLE
    assert out_abort.release_zone is True
    assert out_abort.delivered_color is None


def test_should_clear_deliver_scoop_flag_after_visible_sideways_slip() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    lane_y = DEFAULT_PRE_ZONE_LOWER_Y_M
    slot_xy = (1.205, 0.355)

    # 1) Enter DELIVER aligned with cube in scoop
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.36, lane_y, 0.0),
        cubes=(CubeObservation(22, CubeColor.YELLOW, 0.50, lane_y, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(0.74, 0.34, 0.0),
        cubes=(CubeObservation(22, CubeColor.YELLOW, 0.86, 0.34, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))
    fsm.step(
        model,
        CycleInputs(
            now_s=2.1,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    # 2) Cube visibly slips sideways -> clears _deliver_had_cube_in_scoop immediately
    _update_scene(
        model,
        now_s=2.2,
        robot_pose=Pose2D(0.80, 0.34, 0.0),
        cubes=(CubeObservation(22, CubeColor.YELLOW, 0.90, 0.54, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(
        model,
        CycleInputs(
            now_s=2.2,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    # 3) Cube then disappears completely -> must LEAVE with delivered=False, not True
    _update_scene(
        model,
        now_s=2.3,
        robot_pose=Pose2D(1.13, 0.34, 0.0),
        cubes=(),
        robot_name=RobotName.FERB.value,
    )
    out_leave = fsm.step(
        model,
        CycleInputs(
            now_s=2.3,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )
    _update_scene(
        model,
        now_s=2.4,
        robot_pose=Pose2D(0.78, 0.34, 0.0),
        cubes=(),
        events=(VirtualSensorEvent.LEFT_ZONE.value,),
        robot_name=RobotName.FERB.value,
    )
    out_done = fsm.step(
        model,
        CycleInputs(
            now_s=2.4,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    assert out_leave.state == PlannerState.LEAVE
    assert out_done.release_zone is True
    assert out_done.delivered_color is None


def test_should_allow_diagonal_retreat_and_recover_after_obstacle_stop_timeout() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    red_bearing_cmd = VelocityCmd(vx_mps=0.12, vy_mps=0.0, wz_radps=0.0)
    diagonal_away_cmd = VelocityCmd(vx_mps=0.0, vy_mps=0.12, wz_radps=0.0)
    stop_red = RobotObstacles(
        name=RobotName.FERB.value,
        sectors_m=(0.08, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5),
        level=ObstacleLevel.STOP,
        time_to_collision_s=0.3,
        nearest_kind=ObstacleKind.RED_CUBE.value,
        nearest_dist_m=0.08,
        nearest_bearing_rad=0.0,
    )

    # Diagonal command (>= 60 deg from bearing=0) and rotation pass unblocked
    assert apply_obstacle_guard(diagonal_away_cmd, stop_red) == diagonal_away_cmd
    assert apply_obstacle_guard(VelocityCmd(0.0, 0.0, 0.5), stop_red) == VelocityCmd(0.0, 0.0, 0.5)
    assert apply_obstacle_guard(red_bearing_cmd, stop_red) == ZERO_VELOCITY_CMD

    # In FSM, holding STOP for >= 2.0 s triggers slow retreat opposite nearest_bearing
    model.update_world(
        WorldSnapshot(
            received_at_s=1.0,
            cubes=(),
            robots=(RobotObservation(RobotName.FERB.value, 0.72, 0.46, 0.0, 0.95),),
        )
    )
    model.update_sensors(
        VirtualSensorsSnapshot(
            received_at_s=1.0,
            robot_distance_m=-1.0,
            robots_in_zone=(),
            per_robot={},
            per_robot_obstacles={
                RobotName.FERB.value: RobotObstacles(
                    name=RobotName.FERB.value,
                    sectors_m=(0.5, 0.5, 0.5, 0.08, 0.5, 0.5, 0.5, 0.5),
                    level=ObstacleLevel.STOP,
                    time_to_collision_s=0.3,
                    nearest_kind=ObstacleKind.RED_CUBE.value,
                    nearest_dist_m=0.08,
                    nearest_bearing_rad=-2.6,
                ),
            },
        )
    )
    out_t0 = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    guard_event = fsm.last_guard_event

    model.update_world(
        WorldSnapshot(
            received_at_s=3.2,
            cubes=(),
            robots=(RobotObservation(RobotName.FERB.value, 0.72, 0.46, 0.0, 0.95),),
        )
    )
    model.update_sensors(
        VirtualSensorsSnapshot(
            received_at_s=3.2,
            robot_distance_m=-1.0,
            robots_in_zone=(),
            per_robot={},
            per_robot_obstacles={
                RobotName.FERB.value: RobotObstacles(
                    name=RobotName.FERB.value,
                    sectors_m=(0.5, 0.5, 0.5, 0.08, 0.5, 0.5, 0.5, 0.5),
                    level=ObstacleLevel.STOP,
                    time_to_collision_s=0.3,
                    nearest_kind=ObstacleKind.RED_CUBE.value,
                    nearest_dist_m=0.08,
                    nearest_bearing_rad=-2.6,
                ),
            },
        )
    )
    out_timeout = fsm.step(model, CycleInputs(now_s=3.2, dt_s=0.05, line_detected=False))

    assert out_t0.cmd == ZERO_VELOCITY_CMD
    assert guard_event == (ObstacleLevel.STOP.value, ObstacleKind.RED_CUBE.value)
    assert out_timeout.cmd.vx_mps > 0.0 or out_timeout.cmd.vy_mps > 0.0


def test_should_report_pose_lost_after_3s_and_resume_cleanly_when_pose_returns() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    lane_y = DEFAULT_PRE_ZONE_UPPER_Y_M
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.25, lane_y, 0.0),
        cubes=(CubeObservation(5, CubeColor.BLUE, 0.50, lane_y, 0.95),),
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # Pose vanishes from world state at t=2.0 and stays lost at t=5.1 (> 3 s)
    model.update_world(WorldSnapshot(received_at_s=2.0, cubes=(), robots=()))
    out_short = fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))
    short_lost = fsm.is_pose_lost(2.0)

    model.update_world(WorldSnapshot(received_at_s=5.1, cubes=(), robots=()))
    out_long = fsm.step(model, CycleInputs(now_s=5.1, dt_s=0.05, line_detected=False))
    long_lost = fsm.is_pose_lost(5.1)
    lost_dur = fsm.pose_lost_duration_s(5.1)

    # Pose comes back at t=5.2 -> resumes cleanly and clears pose_lost flag
    _update_scene(
        model,
        now_s=5.2,
        robot_pose=Pose2D(0.25, lane_y, 0.0),
        cubes=(CubeObservation(5, CubeColor.BLUE, 0.50, lane_y, 0.95),),
    )
    out_resumed = fsm.step(model, CycleInputs(now_s=5.2, dt_s=0.05, line_detected=False))

    assert out_short.state == PlannerState.GO_TO_APPROACH
    assert out_short.pose_source == PoseSource.PREDICTED
    assert short_lost is False
    assert out_long.state == PlannerState.STOPPED
    assert out_long.cmd == ZERO_VELOCITY_CMD
    assert long_lost is True
    assert lost_dur >= 3.0
    assert out_resumed.state == PlannerState.GO_TO_APPROACH
    assert out_resumed.pose_source == PoseSource.CAMERA
    assert fsm.is_pose_lost(5.2) is False


def test_should_not_abort_or_stop_at_zone_mouth_when_slightly_off_notch_or_guard_stop() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    lane_y = DEFAULT_PRE_ZONE_LOWER_Y_M
    slot_xy = (1.205, 0.355)

    # 1) Reach pre-zone and enter DELIVER
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.36, lane_y, 0.0),
        cubes=(CubeObservation(90, CubeColor.YELLOW, 0.50, lane_y, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(0.75, 0.26, 0.0),
        cubes=(CubeObservation(90, CubeColor.YELLOW, 0.87, 0.26, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(
        model,
        CycleInputs(
            now_s=2.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=False,
            delivery_slot_xy=slot_xy,
        ),
    )

    # 2) Crossing x=1.05 at y=0.26 (< ZONE_MIN_Y_M=0.27) WITH spurious RED_CUBE STOP keeps pushing!
    model.update_world(
        WorldSnapshot(
            received_at_s=3.0,
            cubes=(CubeObservation(90, CubeColor.YELLOW, 1.15, 0.29, 0.95),),
            robots=(RobotObservation(RobotName.FERB.value, 1.05, 0.26, 0.10, 0.95),),
        )
    )
    model.update_sensors(
        VirtualSensorsSnapshot(
            received_at_s=3.0,
            robot_distance_m=-1.0,
            robots_in_zone=(),
            per_robot={},
            per_robot_obstacles={
                RobotName.FERB.value: RobotObstacles(
                    name=RobotName.FERB.value,
                    sectors_m=(0.0, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5),
                    level=ObstacleLevel.STOP,
                    time_to_collision_s=0.0,
                    nearest_kind=ObstacleKind.RED_CUBE.value,
                    nearest_dist_m=0.0,
                    nearest_bearing_rad=0.0,
                ),
            },
        )
    )
    out_pushing = fsm.step(
        model,
        CycleInputs(
            now_s=3.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    assert out_pushing.state == PlannerState.DELIVER
    assert out_pushing.cmd.vx_mps > 0.0
    assert out_pushing.want_zone is True


def test_should_plan_behind_cube_49_and_start_moving_instead_of_stalling() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _update_scene(
        model,
        now_s=19.9,
        robot_pose=Pose2D(0.80, 0.43, -0.26),
        cubes=(CubeObservation(49, CubeColor.YELLOW, 0.83, 0.15, 0.95),),
        robot_name=RobotName.FERB.value,
    )

    out = fsm.step(model, CycleInputs(now_s=19.9, dt_s=0.05, line_detected=False))

    assert out.state == PlannerState.GO_TO_APPROACH
    assert out.plan.target_pose is not None
    assert out.plan.target_pose.x_m < 0.83
    assert is_inside_virtual_margin(
        (out.plan.target_pose.x_m, out.plan.target_pose.y_m),
        margin_m=fsm._config.navigation.border_pickup_margin_m,
    )
    assert is_rear_clear_for_camera(out.plan.target_pose) is True
    assert len(out.plan.path) >= 2
    assert out.cmd != ZERO_VELOCITY_CMD
    assert out.stall_reason == StallReason.NONE
    assert fsm.plan_result.status == PlanResultKind.OK


def test_should_replan_and_exclude_cube_when_go_to_approach_stalls_without_path() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    blocking_reds = (
        CubeObservation(101, CubeColor.RED, 0.62, 0.56, 0.95),
        CubeObservation(102, CubeColor.RED, 0.62, 0.38, 0.95),
        CubeObservation(103, CubeColor.RED, 0.76, 0.42, 0.95),
        CubeObservation(104, CubeColor.RED, 0.94, 0.45, 0.95),
    )
    blocked_yellow = CubeObservation(49, CubeColor.YELLOW, 0.88, 0.56, 0.95)
    backup_yellow = CubeObservation(50, CubeColor.YELLOW, 0.35, 0.25, 0.95)

    _update_scene(
        model,
        now_s=10.0,
        robot_pose=Pose2D(0.20, 0.35, 0.0),
        cubes=(blocked_yellow, *blocking_reds),
        robot_name=RobotName.FERB.value,
    )
    out_initial = fsm.step(model, CycleInputs(now_s=10.0, dt_s=0.05, line_detected=False))
    plan_result_initial = fsm.plan_result
    events_initial = fsm.drain_events()
    # Add an accessible cube later once stall has started; verify exclusion recovers.
    _update_scene(
        model,
        now_s=12.1,
        robot_pose=Pose2D(0.20, 0.35, 0.0),
        cubes=(blocked_yellow, backup_yellow, *blocking_reds),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=12.1, dt_s=0.05, line_detected=False))
    events_replan = fsm.drain_events()
    _update_scene(
        model,
        now_s=14.2,
        robot_pose=Pose2D(0.20, 0.35, 0.0),
        cubes=(blocked_yellow, backup_yellow, *blocking_reds),
        robot_name=RobotName.FERB.value,
    )
    out_excluded = fsm.step(model, CycleInputs(now_s=14.2, dt_s=0.05, line_detected=False))
    events_exclude = fsm.drain_events()
    out_next = fsm.step(model, CycleInputs(now_s=14.25, dt_s=0.05, line_detected=False))

    assert out_initial.state == PlannerState.GO_TO_APPROACH
    assert out_initial.plan.target_pose is not None
    assert out_initial.plan.target_pose.x_m > 0.50
    assert out_initial.stall_reason == StallReason.NO_PATH
    assert plan_result_initial.status == PlanResultKind.NO_PATH
    assert any(ev.kind == PlannerLogEventKind.STALL for ev in events_initial)
    assert any("replan_stall" in ev.detail for ev in events_replan)
    assert out_excluded.state == PlannerState.IDLE
    assert out_excluded.plan.target_pose is None
    assert fsm.excluded_reasons == {49: ExclusionReason.NO_PATH.value}
    assert any(ev.kind == PlannerLogEventKind.EXCLUDE for ev in events_exclude)
    assert out_next.state == PlannerState.GO_TO_APPROACH
    assert out_next.plan.target_cube_id == 50
    assert fsm.plan_result.status == PlanResultKind.OK


def test_should_report_null_target_pose_when_camera_lost() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))

    out = fsm.step(model, CycleInputs(now_s=5.0, dt_s=0.05, line_detected=False))

    assert out.state == PlannerState.STOPPED
    assert out.plan.target_pose is None
    assert out.stall_reason == StallReason.POSE_LOST


def test_should_expose_cmd_raw_and_obstacle_stop_stall_reason_when_guard_blocks() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    model.update_world(
        WorldSnapshot(
            received_at_s=1.0,
            cubes=(CubeObservation(10, CubeColor.YELLOW, 0.70, 0.31, 0.95),),
            robots=(RobotObservation(RobotName.FERB.value, 0.25, 0.31, 0.0, 0.95),),
        )
    )
    model.update_sensors(
        VirtualSensorsSnapshot(
            received_at_s=1.0,
            robot_distance_m=-1.0,
            robots_in_zone=(),
            per_robot={},
            per_robot_obstacles={
                RobotName.FERB.value: RobotObstacles(
                    name=RobotName.FERB.value,
                    sectors_m=(0.08, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5),
                    level=ObstacleLevel.STOP,
                    time_to_collision_s=0.3,
                    nearest_kind=ObstacleKind.RED_CUBE.value,
                    nearest_dist_m=0.08,
                    nearest_bearing_rad=0.0,
                ),
            },
        )
    )

    out = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    assert out.cmd == ZERO_VELOCITY_CMD
    assert out.cmd_raw != ZERO_VELOCITY_CMD
    assert out.stall_reason == StallReason.OBSTACLE_STOP


def test_should_navigate_outer_border_with_mental_model_and_return_to_fov() -> None:
    base = default_state_machine_config(RobotName.FERB.value)
    nav_cfg = NavigationConfig(outer_excursion_m=DEFAULT_ENABLED_OUTER_EXCURSION_M)
    mission_cfg = replace(base.mission, navigation=nav_cfg)
    cfg = StateMachineConfig(
        mission=mission_cfg,
        navigation=nav_cfg,
        allow_border_crossing=True,
    )
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(cfg)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.55, 0.04, -0.3),
        cubes=(CubeObservation(77, CubeColor.YELLOW, 0.60, 0.04, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_camera = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=True))

    # Robot crosses outside FOV at y < 0; MentalModel keeps guiding it across the tape
    model.update_world(WorldSnapshot(received_at_s=2.0, cubes=(), robots=()))
    out_blind = fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=True))

    # Once blind_s >= max_blind_nav_s (2.0 s), RETURN_TO_FOV steers toward arena center
    model.update_world(WorldSnapshot(received_at_s=3.2, cubes=(), robots=()))
    out_return = fsm.step(model, CycleInputs(now_s=3.2, dt_s=0.05, line_detected=True))

    assert out_camera.state == PlannerState.GO_TO_APPROACH
    assert out_camera.allow_border_crossing is True
    assert out_camera.allow_line_escape is False
    assert out_blind.state == PlannerState.GO_TO_APPROACH
    assert out_blind.pose_source == PoseSource.PREDICTED
    assert out_blind.allow_border_crossing is True
    assert out_blind.cmd != ZERO_VELOCITY_CMD
    assert out_return.pose_source == PoseSource.PREDICTED
    assert out_return.allow_border_crossing is True
    assert out_return.plan.target_pose is not None
    assert out_return.plan.target_pose.x_m == pytest.approx(1.165 / 2.0)
    assert out_return.plan.target_pose.y_m == pytest.approx(0.70 / 2.0)


def test_should_block_border_crossing_on_right_side_even_when_enabled() -> None:
    base = default_state_machine_config(RobotName.FERB.value)
    nav_cfg = NavigationConfig(outer_excursion_m=DEFAULT_ENABLED_OUTER_EXCURSION_M)
    cfg = StateMachineConfig(
        mission=replace(base.mission, navigation=nav_cfg),
        navigation=nav_cfg,
        allow_border_crossing=True,
    )
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(cfg)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(1.02, 0.35, 0.0),
        cubes=(CubeObservation(78, CubeColor.YELLOW, 1.05, 0.35, 0.95),),
        robot_name=RobotName.FERB.value,
    )

    out_right = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=True))

    assert out_right.allow_border_crossing is False
    assert out_right.allow_line_escape is True
    assert out_right.cmd.vx_mps <= 0.0


def test_should_escape_line_without_camera_by_undoing_reverse_and_excluding_cube() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    # Robot faces -90 deg (into arena center) and reverses toward top cube (0.75, 0.54)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.75, 0.35, -math.pi / 2.0),
        cubes=(CubeObservation(116, CubeColor.YELLOW, 0.75, 0.54, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_drive = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # Camera drops completely (> 3 s -> pose stale/None) and robot hits black line
    model.update_world(WorldSnapshot(received_at_s=5.0, cubes=(), robots=()))
    out_escape = fsm.step(model, CycleInputs(now_s=5.0, dt_s=0.05, line_detected=True))
    # Line clears at 5.1 s: escape must continue for 0.5 s margin, then finish and exclude cube
    model.update_world(WorldSnapshot(received_at_s=5.1, cubes=(), robots=()))
    out_margin = fsm.step(model, CycleInputs(now_s=5.1, dt_s=0.05, line_detected=False))
    _update_scene(
        model,
        now_s=5.7,
        robot_pose=Pose2D(0.75, 0.35, -math.pi / 2.0),
        cubes=(
            CubeObservation(116, CubeColor.YELLOW, 0.75, 0.54, 0.95),
            CubeObservation(117, CubeColor.YELLOW, 0.40, 0.31, 0.95),
        ),
        robot_name=RobotName.FERB.value,
    )
    out_after = fsm.step(model, CycleInputs(now_s=5.7, dt_s=0.05, line_detected=False))

    assert out_drive.state == PlannerState.GO_TO_APPROACH
    assert out_drive.cmd.vx_mps < 0.0
    assert out_escape.allow_line_escape is True
    assert out_escape.cmd.vx_mps > 0.0
    assert out_margin.allow_line_escape is True
    assert out_margin.cmd.vx_mps > 0.0
    assert fsm.excluded_reasons == {116: ExclusionReason.LINE_ESCAPE.value}
    assert out_after.state == PlannerState.GO_TO_APPROACH
    assert out_after.plan.target_cube_id == 117


def test_should_cycle_line_escape_strategies_after_timeout_before_exhaustion() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.75, 0.35, -math.pi / 2.0),
        cubes=(CubeObservation(116, CubeColor.YELLOW, 0.75, 0.54, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_drive = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # Enter line escape without camera at t=5.0
    model.update_world(WorldSnapshot(received_at_s=5.0, cubes=(), robots=()))
    out_attempt0 = fsm.step(model, CycleInputs(now_s=5.0, dt_s=0.05, line_detected=True))
    # Still on black after 1.5 s -> switch to attempt 1 (slow forward + positive turn)
    model.update_world(WorldSnapshot(received_at_s=6.6, cubes=(), robots=()))
    out_attempt1 = fsm.step(model, CycleInputs(now_s=6.6, dt_s=0.05, line_detected=True))
    # Still on black after another 1.5 s -> switch to attempt 2 (opposite turn)
    model.update_world(WorldSnapshot(received_at_s=8.2, cubes=(), robots=()))
    out_attempt2 = fsm.step(model, CycleInputs(now_s=8.2, dt_s=0.05, line_detected=True))
    # All retries exhausted -> stop with distinct stall reason
    model.update_world(WorldSnapshot(received_at_s=9.8, cubes=(), robots=()))
    out_exhausted = fsm.step(model, CycleInputs(now_s=9.8, dt_s=0.05, line_detected=True))

    assert out_drive.cmd.vx_mps < 0.0
    assert out_attempt0.allow_line_escape is True
    assert out_attempt0.cmd.vx_mps > 0.0
    assert out_attempt1.allow_line_escape is True
    assert out_attempt1.cmd != out_attempt0.cmd
    assert out_attempt1.cmd.vx_mps >= 0.0
    assert out_attempt1.cmd.wz_radps > 0.0
    assert out_attempt2.allow_line_escape is True
    assert out_attempt2.cmd.vx_mps >= 0.0
    assert out_attempt2.cmd.wz_radps < 0.0
    assert out_exhausted.cmd == ZERO_VELOCITY_CMD
    assert out_exhausted.stall_reason == StallReason.LINE_ESCAPE_EXHAUSTED


def test_should_use_non_forward_line_escape_fallbacks_when_arriving_forward() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.50, 0.35, 0.0),
        cubes=(CubeObservation(116, CubeColor.YELLOW, 0.75, 0.35, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_drive = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    model.update_world(WorldSnapshot(received_at_s=5.0, cubes=(), robots=()))
    out_attempt0 = fsm.step(model, CycleInputs(now_s=5.0, dt_s=0.05, line_detected=True))
    model.update_world(WorldSnapshot(received_at_s=6.6, cubes=(), robots=()))
    out_attempt1 = fsm.step(model, CycleInputs(now_s=6.6, dt_s=0.05, line_detected=True))
    model.update_world(WorldSnapshot(received_at_s=8.2, cubes=(), robots=()))
    out_attempt2 = fsm.step(model, CycleInputs(now_s=8.2, dt_s=0.05, line_detected=True))

    assert out_drive.cmd.vx_mps > 0.0
    assert out_attempt0.cmd.vx_mps < 0.0
    assert out_attempt1.cmd.vx_mps <= 0.0
    assert out_attempt1.cmd.wz_radps > 0.0
    assert out_attempt2.cmd.vx_mps <= 0.0
    assert out_attempt2.cmd.wz_radps < 0.0


def test_should_execute_lateral_strafe_scoop_extract_and_transition() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    cfg = default_state_machine_config(RobotName.FERB.value)
    fsm = CollectorStateMachine(cfg)
    cubes = (
        CubeObservation(50, CubeColor.YELLOW, 0.60, 0.58, 0.95),
        CubeObservation(51, CubeColor.RED, 0.46, 0.58, 0.95),
        CubeObservation(52, CubeColor.RED, 0.60, 0.69, 0.95),
    )
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.60, 0.45, math.pi / 2.0),
        cubes=cubes,
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    # Force lateral strafe plan so sideways vy_mps behavior is directly exercised
    assert fsm._push_plan is not None
    engage_pose = Pose2D(0.49, 0.56, 0.0)
    end_pose = Pose2D(0.49, 0.40, 0.0)

    fsm._push_plan = PushPlan(
        mode=PushMode.SCOOP_EXTRACT,
        approach_pose=engage_pose,
        waypoints=((0.60, 0.40), (0.85, 0.31)),
        extract_motion=ExtractMotion.LATERAL_STRAFE,
        extract_end_pose=end_pose,
    )

    _update_scene(
        model,
        now_s=1.1,
        robot_pose=engage_pose,
        cubes=cubes,
        robot_name=RobotName.FERB.value,
    )
    out_strafe = fsm.step(model, CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False))

    _update_scene(
        model,
        now_s=2.0,
        robot_pose=end_pose,
        cubes=(
            CubeObservation(50, CubeColor.YELLOW, 0.60, 0.40, 0.95),
            *cubes[1:],
        ),
        robot_name=RobotName.FERB.value,
    )
    out_done = fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))

    assert out_strafe.state == PlannerState.PUSH
    assert out_strafe.cmd.vy_mps < 0.0
    assert abs(out_strafe.cmd.vy_mps) <= cfg.extract_strafe_speed_mps + 1e-6
    assert out_done.state == PlannerState.GO_TO_APPROACH
    assert out_done.stall_reason == StallReason.STAGE_TRANSITION


def test_should_execute_pivot_rotate_scoop_extract_and_transition() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    cfg = default_state_machine_config(RobotName.FERB.value)
    fsm = CollectorStateMachine(cfg)
    cube = CubeObservation(60, CubeColor.YELLOW, 0.60, 0.05, 0.95)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.60, 0.25, -math.pi / 2.0),
        cubes=(cube,),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    assert fsm._push_plan is not None
    engage_pose = fsm._push_plan.approach_pose
    end_pose = fsm._push_plan.extract_end_pose
    assert engage_pose is not None
    assert end_pose is not None

    _update_scene(
        model,
        now_s=1.2,
        robot_pose=engage_pose,
        cubes=(cube,),
        robot_name=RobotName.FERB.value,
    )
    out_extract = fsm.step(model, CycleInputs(now_s=1.2, dt_s=0.05, line_detected=False))

    _update_scene(
        model,
        now_s=2.0,
        robot_pose=end_pose,
        cubes=(
            CubeObservation(
                60,
                CubeColor.YELLOW,
                end_pose.x_m + 0.11 * math.cos(end_pose.theta_rad),
                end_pose.y_m + 0.11 * math.sin(end_pose.theta_rad),
                0.95,
            ),
        ),
        robot_name=RobotName.FERB.value,
    )
    out_done = fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))

    assert out_extract.state == PlannerState.PUSH
    assert abs(out_extract.cmd.wz_radps) <= cfg.extract_pivot_radps + 1e-6
    assert out_done.state == PlannerState.PUSH
    assert out_done.cmd.vx_mps > 0.0


def test_should_exclude_cube_when_scoop_extract_times_out() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    cfg = default_state_machine_config(RobotName.FERB.value)
    fsm = CollectorStateMachine(cfg)
    cube = CubeObservation(61, CubeColor.YELLOW, 0.60, 0.05, 0.95)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.60, 0.25, -math.pi / 2.0),
        cubes=(cube,),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    assert fsm._push_plan is not None
    engage_pose = fsm._push_plan.approach_pose
    assert engage_pose is not None

    _update_scene(
        model,
        now_s=1.2,
        robot_pose=engage_pose,
        cubes=(cube,),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.2, dt_s=0.05, line_detected=False))

    _update_scene(
        model,
        now_s=1.2 + cfg.extract_timeout_s + 0.1,
        robot_pose=engage_pose,
        cubes=(cube,),
        robot_name=RobotName.FERB.value,
    )
    out_timeout = fsm.step(
        model,
        CycleInputs(now_s=1.2 + cfg.extract_timeout_s + 0.1, dt_s=0.05, line_detected=False),
    )

    assert out_timeout.state == PlannerState.IDLE
    assert fsm.excluded_reasons[61] == ExclusionReason.EXTRACT_TIMEOUT.value


def test_should_replan_go_to_approach_when_target_cube_moves() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.20, 0.45, 0.0),
        cubes=(CubeObservation(70, CubeColor.YELLOW, 0.50, 0.45, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_initial = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    _update_scene(
        model,
        now_s=1.2,
        robot_pose=Pose2D(0.22, 0.45, 0.0),
        cubes=(CubeObservation(70, CubeColor.YELLOW, 0.62, 0.25, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_moved = fsm.step(model, CycleInputs(now_s=1.2, dt_s=0.05, line_detected=False))

    assert out_initial.plan.target_pose is not None
    assert out_moved.plan.target_pose is not None
    assert out_moved.plan.target_pose != out_initial.plan.target_pose
    events = [ev.detail for ev in fsm.drain_events()]
    assert any(detail.startswith("replan_moved cube=70") for detail in events)


def test_should_exclude_cube_after_go_to_approach_max_timeout() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    cfg = default_state_machine_config(RobotName.FERB.value)
    fsm = CollectorStateMachine(cfg)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.20, 0.45, 0.0),
        cubes=(CubeObservation(71, CubeColor.YELLOW, 0.60, 0.45, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    _update_scene(
        model,
        now_s=1.0 + cfg.approach_max_s + 0.1,
        robot_pose=Pose2D(0.25, 0.45, 0.0),
        cubes=(CubeObservation(71, CubeColor.YELLOW, 0.60, 0.45, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_expired = fsm.step(
        model,
        CycleInputs(now_s=1.0 + cfg.approach_max_s + 0.1, dt_s=0.05, line_detected=False),
    )

    assert out_expired.state == PlannerState.IDLE
    assert fsm.excluded_reasons[71] == ExclusionReason.APPROACH_STALL.value


def test_should_break_traffic_wait_and_replan_after_timeout() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    cfg = default_state_machine_config(RobotName.FERB.value)
    fsm = CollectorStateMachine(cfg)
    cube = CubeObservation(72, CubeColor.YELLOW, 0.65, 0.35, 0.95)
    model.update_world(
        WorldSnapshot(
            received_at_s=1.0,
            cubes=(cube,),
            robots=(
                RobotObservation(RobotName.FERB.value, 0.15, 0.35, 0.0, 0.95),
                RobotObservation(RobotName.PHINEAS.value, 0.32, 0.35, math.pi, 0.95),
            ),
        )
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    out_wait = fsm.step(
        model,
        CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False, traffic_must_wait=True),
    )

    t_cap = 1.1 + cfg.traffic_wait_max_s + 0.1
    model.update_world(
        WorldSnapshot(
            received_at_s=t_cap,
            cubes=(cube,),
            robots=(
                RobotObservation(RobotName.FERB.value, 0.15, 0.35, 0.0, 0.95),
                RobotObservation(RobotName.PHINEAS.value, 0.32, 0.33, math.pi, 0.95),
            ),
        )
    )
    out_break = fsm.step(
        model,
        CycleInputs(
            now_s=t_cap,
            dt_s=0.05,
            line_detected=False,
            traffic_must_wait=True,
        ),
    )
    model.update_world(
        WorldSnapshot(
            received_at_s=t_cap + 0.5,
            cubes=(cube,),
            robots=(
                RobotObservation(RobotName.FERB.value, 0.17, 0.36, 0.0, 0.95),
                RobotObservation(RobotName.PHINEAS.value, 0.32, 0.31, math.pi, 0.95),
            ),
        )
    )
    out_cooldown = fsm.step(
        model,
        CycleInputs(
            now_s=t_cap + 0.5,
            dt_s=0.05,
            line_detected=False,
            traffic_must_wait=True,
        ),
    )

    assert out_wait.state == PlannerState.WAIT
    assert out_break.state == PlannerState.GO_TO_APPROACH
    assert out_cooldown.state == PlannerState.GO_TO_APPROACH
    assert out_cooldown.cmd != ZERO_VELOCITY_CMD


def test_should_pause_approach_timeout_timer_while_in_traffic_wait() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    cfg = default_state_machine_config(RobotName.FERB.value)
    fsm = CollectorStateMachine(cfg)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.20, 0.45, 0.0),
        cubes=(CubeObservation(76, CubeColor.YELLOW, 0.60, 0.45, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # Spend 3.0 s paused in WAIT; active approach clock must remain near 0 s.
    for step_idx in range(1, 31):
        t_s = 1.0 + step_idx * 0.1
        _update_scene(
            model,
            now_s=t_s,
            robot_pose=Pose2D(0.20, 0.45, 0.0),
            cubes=(CubeObservation(76, CubeColor.YELLOW, 0.60, 0.45, 0.95),),
            robot_name=RobotName.FERB.value,
        )
        fsm.step(
            model,
            CycleInputs(now_s=t_s, dt_s=0.1, line_detected=False, traffic_must_wait=True),
        )

    # Resume moving; at wall t = 14.0 s (> 12 s total, ~10 s active) cube is still active.
    _update_scene(
        model,
        now_s=14.0,
        robot_pose=Pose2D(0.25, 0.45, 0.0),
        cubes=(CubeObservation(76, CubeColor.YELLOW, 0.60, 0.45, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_still_active = fsm.step(model, CycleInputs(now_s=14.0, dt_s=0.05, line_detected=False))
    excluded_at_14 = dict(fsm.excluded_reasons)

    _update_scene(
        model,
        now_s=16.5,
        robot_pose=Pose2D(0.26, 0.45, 0.0),
        cubes=(CubeObservation(76, CubeColor.YELLOW, 0.60, 0.45, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_expired = fsm.step(model, CycleInputs(now_s=16.5, dt_s=0.05, line_detected=False))

    assert out_still_active.state == PlannerState.GO_TO_APPROACH
    assert 76 not in excluded_at_14
    assert out_expired.state == PlannerState.IDLE
    assert fsm.excluded_reasons[76] == ExclusionReason.APPROACH_STALL.value


def test_should_stop_recover_reverse_before_rear_exits_camera_fov() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm._state = PlannerState.RECOVER
    fsm._target_cube_id = 73
    near_top_facing_down = Pose2D(x_m=0.46, y_m=0.55, theta_rad=-1.41)
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=near_top_facing_down,
        cubes=(CubeObservation(73, CubeColor.YELLOW, 0.46, 0.35, 0.95),),
        robot_name=RobotName.FERB.value,
    )

    out = fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))

    assert out.cmd == ZERO_VELOCITY_CMD
    assert out.state == PlannerState.GO_TO_APPROACH


def test_should_exclude_cube_after_two_unreachable_evaluations() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    ring_cubes = (
        CubeObservation(74, CubeColor.YELLOW, 0.60, 0.35, 0.95),
        CubeObservation(80, CubeColor.RED, 0.45, 0.35, 0.95),
        CubeObservation(81, CubeColor.RED, 0.75, 0.35, 0.95),
        CubeObservation(82, CubeColor.RED, 0.60, 0.20, 0.95),
        CubeObservation(83, CubeColor.RED, 0.60, 0.50, 0.95),
        CubeObservation(84, CubeColor.RED, 0.50, 0.25, 0.95),
        CubeObservation(85, CubeColor.RED, 0.70, 0.25, 0.95),
        CubeObservation(86, CubeColor.RED, 0.50, 0.45, 0.95),
        CubeObservation(87, CubeColor.RED, 0.70, 0.45, 0.95),
    )
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.30, 0.35, 0.0),
        cubes=ring_cubes,
        robot_name=RobotName.FERB.value,
    )

    fsm._active_stage_goal(ring_cubes[0], model, 1.0)
    assert 74 not in fsm.excluded_reasons
    fsm._push_plan = None
    fsm._active_stage_goal(ring_cubes[0], model, 1.1)
    assert fsm.excluded_reasons[74] == ExclusionReason.APPROACH_UNREACHABLE.value


def test_should_not_deliver_backwards_or_sideways_into_zone() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm._state = PlannerState.REQUEST_ZONE
    fsm._target_cube_id = 75
    backwards_pose = Pose2D(x_m=0.95, y_m=0.35, theta_rad=math.pi)
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=backwards_pose,
        cubes=(CubeObservation(75, CubeColor.YELLOW, 0.85, 0.35, 0.95),),
        robot_name=RobotName.FERB.value,
    )

    out = fsm.step(
        model,
        CycleInputs(
            now_s=2.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=(1.205, 0.355),
        ),
    )

    assert out.state != PlannerState.DELIVER
    assert out.delivered_color is None


def test_should_advance_two_stage_push_without_replan_moved_when_stage_moves_cube() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    stage1_approach = Pose2D(x_m=0.50, y_m=0.49, theta_rad=-math.pi / 2.0)
    stage2_approach = Pose2D(x_m=0.36, y_m=0.20, theta_rad=0.0)
    cube_id = 90
    cube_start = CubeObservation(cube_id, CubeColor.YELLOW, 0.50, 0.35, 0.95)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=stage1_approach,
        cubes=(cube_start,),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    fsm._push_plan = PushPlan(
        mode=PushMode.TWO_STAGE,
        approach_pose=stage1_approach,
        waypoints=((0.50, 0.20), (0.85, 0.20)),
    )
    fsm._runtime.plan_cube_xy = (cube_start.x_m, cube_start.y_m)
    fsm._stage_idx = 0
    fsm._clear_pivot_state()
    fsm._runtime.pivot_done = True

    _update_scene(
        model,
        now_s=1.1,
        robot_pose=stage1_approach,
        cubes=(cube_start,),
        robot_name=RobotName.FERB.value,
    )
    out_push = fsm.step(model, CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False))

    cube_shifted = CubeObservation(cube_id, CubeColor.YELLOW, 0.50, 0.20, 0.95)
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(x_m=0.50, y_m=0.34, theta_rad=-math.pi / 2.0),
        cubes=(cube_shifted,),
        robot_name=RobotName.FERB.value,
    )
    out_stage_done = fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))

    _update_scene(
        model,
        now_s=2.1,
        robot_pose=stage2_approach,
        cubes=(cube_shifted,),
        robot_name=RobotName.FERB.value,
    )
    out_stage2 = fsm.step(model, CycleInputs(now_s=2.1, dt_s=0.05, line_detected=False))
    replan_moved_logs = [
        e for e in fsm.drain_events() if "replan_moved" in e.detail
    ]

    assert out_push.state == PlannerState.PUSH
    assert out_stage_done.state == PlannerState.PUSH
    assert fsm._stage_idx == 1
    assert out_stage2.state == PlannerState.PUSH
    assert replan_moved_logs == []


def test_should_reach_approach_near_zone_without_no_path_or_duplicate_log() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube_near_zone = CubeObservation(91, CubeColor.YELLOW, 1.12, 0.30, 0.95)
    start_pose = Pose2D(x_m=1.04, y_m=0.22, theta_rad=0.45)
    goal_pose = Pose2D(x_m=1.004, y_m=0.236, theta_rad=0.45)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=start_pose,
        cubes=(cube_near_zone,),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    cmd_direct = fsm._drive_transit(
        start_pose,
        goal_pose,
        world_model=model,
        inputs=CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False),
        extra_obstacles=fsm._target_cube_obstacles(
            cube_near_zone,
            goal_pose,
        ),
    )
    plan_status_after_direct = fsm._last_plan_result.status

    fsm.drain_events()
    fsm._set_plan_result(PlanResultKind.NO_PATH, now_s=2.0)
    fsm._set_plan_result(PlanResultKind.NO_PATH, now_s=2.2)
    no_path_logs = [
        e for e in fsm.drain_events() if PlanResultKind.NO_PATH.value in e.detail
    ]

    assert plan_status_after_direct == PlanResultKind.OK
    assert math.hypot(cmd_direct.vx_mps, cmd_direct.vy_mps) > 0.0
    assert len(no_path_logs) == 1


def test_should_retreat_instead_of_bulldozing_when_premature_scoop_contact_occurs() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(92, CubeColor.YELLOW, 0.42, 0.35, 0.95)
    unaligned_pose = Pose2D(x_m=0.35, y_m=0.35, theta_rad=0.0)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=unaligned_pose,
        cubes=(cube,),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    # Force an approach pose on the opposite side so heading/position are unaligned while
    # the cube already touches inside the scoop front corridor.
    fsm._push_plan = PushPlan(
        mode=PushMode.DIRECT,
        approach_pose=Pose2D(x_m=0.56, y_m=0.35, theta_rad=math.pi),
        waypoints=((0.30, 0.35),),
    )
    fsm._runtime.plan_cube_xy = (cube.x_m, cube.y_m)

    out = fsm.step(model, CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False))

    assert out.state == PlannerState.GO_TO_APPROACH
    assert out.cmd.vx_mps < 0.0


def test_should_stop_reverse_or_strafe_toward_red_and_abort_drag_into_red() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    pose = Pose2D(x_m=0.50, y_m=0.35, theta_rad=0.0)
    red_behind = CubeObservation(93, CubeColor.RED, 0.40, 0.35, 0.95)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=pose,
        cubes=(red_behind,),
        robot_name=RobotName.FERB.value,
    )
    dummy_out = fsm.step(
        model,
        CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False),
    )

    stopped_reverse = fsm._guard_motion_against_red_cubes(
        dummy_out,
        cmd=VelocityCmd(vx_mps=-0.10, vy_mps=0.0, wz_radps=0.0),
        world_model=model,
        now_s=1.0,
    )

    yellow_cube = CubeObservation(94, CubeColor.YELLOW, 0.60, 0.35, 0.95)
    red_ahead = CubeObservation(95, CubeColor.RED, 0.72, 0.35, 0.95)
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(x_m=0.47, y_m=0.35, theta_rad=0.0),
        cubes=(yellow_cube, red_ahead),
        robot_name=RobotName.FERB.value,
    )
    fsm._state = PlannerState.PUSH
    fsm._target_cube_id = 94
    fsm._push_plan = PushPlan(
        mode=PushMode.DIRECT,
        approach_pose=Pose2D(x_m=0.46, y_m=0.35, theta_rad=0.0),
        waypoints=((0.85, 0.35),),
    )
    out_push_drag = fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))

    assert stopped_reverse is not None
    assert stopped_reverse.cmd == ZERO_VELOCITY_CMD
    assert stopped_reverse.stall_reason == StallReason.OBSTACLE_STOP
    assert out_push_drag.state == PlannerState.GO_TO_APPROACH
    assert out_push_drag.cmd == ZERO_VELOCITY_CMD


def test_should_pick_camera_safe_transit_heading_near_top_border() -> None:
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    near_top = Pose2D(x_m=0.55, y_m=0.55, theta_rad=-math.pi / 2.0)

    safe_theta = fsm._safe_transit_theta(
        near_top,
        (0.80, 0.55),
        desired_theta=-math.pi / 2.0,
    )

    assert not is_rear_clear_for_camera(Pose2D(0.55, 0.55, -math.pi / 2.0))
    assert is_rear_clear_for_camera(Pose2D(0.55, 0.55, safe_theta))
    assert is_rear_clear_for_camera(Pose2D(0.80, 0.55, safe_theta))


def test_should_keep_pushing_until_cube_clears_zone_line_and_verify_delivery() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm._state = PlannerState.DELIVER
    fsm._target_cube_id = 96
    fsm._deliver_phase = DeliverPhase.STRAIGHT_PUSH
    fsm._deliver_had_cube_in_scoop = True
    slot_xy = (1.18, 0.35)

    # Robot already passed nominal push_end_x (1.15), yet visible cube still sits outside green
    # zone line -> must keep pushing deeper instead of declaring delivery early.
    pose_at_nominal_end = Pose2D(x_m=1.155, y_m=0.35, theta_rad=0.0)
    cube_still_outside = CubeObservation(
        96,
        CubeColor.YELLOW,
        ZONE_GREEN_LINE_X_M - 0.01,
        0.35,
        0.95,
    )
    _update_scene(
        model,
        now_s=3.0,
        robot_pose=pose_at_nominal_end,
        cubes=(cube_still_outside,),
        in_zone=True,
        robot_name=RobotName.FERB.value,
    )
    out_keep_pushing = fsm.step(
        model,
        CycleInputs(
            now_s=3.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    # Once cube physically clears into the zone and robot hits deeper limit -> verify OK.
    pose_deeper = Pose2D(x_m=1.225, y_m=0.35, theta_rad=0.0)
    cube_inside_zone = CubeObservation(
        96,
        CubeColor.YELLOW,
        ZONE_GREEN_LINE_X_M + 0.04,
        0.35,
        0.95,
    )
    _update_scene(
        model,
        now_s=3.5,
        robot_pose=pose_deeper,
        cubes=(cube_inside_zone,),
        in_zone=True,
        robot_name=RobotName.FERB.value,
    )
    out_delivered = fsm.step(
        model,
        CycleInputs(
            now_s=3.5,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            delivery_slot_xy=slot_xy,
        ),
    )

    assert out_keep_pushing.state == PlannerState.DELIVER
    assert out_keep_pushing.cmd.vx_mps > 0.0
    assert out_delivered.state == PlannerState.LEAVE
    assert fsm._delivered_ok is True


def test_should_expire_exclusion_after_ttl_and_recheck_while_parked() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    cfg = replace(
        default_state_machine_config(RobotName.FERB.value),
        exclusion_ttl_s=15.0,
        parked_recheck_s=5.0,
    )
    fsm = CollectorStateMachine(cfg)
    cube = CubeObservation(97, CubeColor.YELLOW, 0.60, 0.35, 0.95)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.30, 0.35, 0.0),
        cubes=(cube,),
        robot_name=RobotName.FERB.value,
    )
    fsm._exclude_cube(
        97,
        ExclusionReason.APPROACH_STALL,
        now_s=1.0,
    )
    fsm._state = PlannerState.PARKED
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # Before parked_recheck_s (t=4.0): stays PARKED
    _update_scene(
        model,
        now_s=4.0,
        robot_pose=Pose2D(0.30, 0.35, 0.0),
        cubes=(cube,),
        robot_name=RobotName.FERB.value,
    )
    out_before_recheck = fsm.step(model, CycleInputs(now_s=4.0, dt_s=0.05, line_detected=False))

    # At t=6.5 (> 1.0 + 5.0 parked_recheck_s): re-validates clear cube and wakes up!
    _update_scene(
        model,
        now_s=6.5,
        robot_pose=Pose2D(0.30, 0.35, 0.0),
        cubes=(cube,),
        robot_name=RobotName.FERB.value,
    )
    out_woken = fsm.step(model, CycleInputs(now_s=6.5, dt_s=0.05, line_detected=False))
    assert 97 not in fsm.excluded_reasons

    # Transient exclusions expire after TTL; permanent recover_limit stays until shift
    fsm._exclude_cube(
        98,
        ExclusionReason.NO_PATH,
        now_s=10.0,
    )
    fsm._exclude_cube(
        99,
        ExclusionReason.RECOVER_LIMIT,
        now_s=10.0,
    )
    fsm._prune_expired_exclusions(model, now_s=25.5)

    assert out_before_recheck.state == PlannerState.PARKED
    assert out_woken.state == PlannerState.GO_TO_APPROACH
    assert 98 not in fsm.excluded_reasons
    assert 99 in fsm.excluded_reasons


def test_should_contact_pivot_in_place_then_push_continuously_without_retreat() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(99, CubeColor.YELLOW, 0.50, 0.35, 0.95)
    # Robot starts directly above cube -> contacts from top (-90 deg) and pivots in place
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.50, 0.53, -math.pi / 2.0),
        cubes=(cube,),
        robot_name=RobotName.FERB.value,
    )
    out_approach = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    assert fsm._push_plan is not None
    engage_pose = fsm._push_plan.approach_pose
    target_theta = fsm._runtime.pivot_target_theta_rad
    assert engage_pose is not None
    assert target_theta is not None

    # Arrive in contact at engage_pose -> immediately pivots in place inside PUSH
    _update_scene(
        model,
        now_s=1.2,
        robot_pose=engage_pose,
        cubes=(cube,),
        robot_name=RobotName.FERB.value,
    )
    out_pivot = fsm.step(model, CycleInputs(now_s=1.2, dt_s=0.05, line_detected=False))

    # Finish rotation -> continues straight into forward PUSH on same tick without GO_TO_APPROACH
    rotated_pose = Pose2D(engage_pose.x_m, engage_pose.y_m, target_theta)
    rotated_cube = CubeObservation(
        99,
        CubeColor.YELLOW,
        engage_pose.x_m + 0.11 * math.cos(target_theta),
        engage_pose.y_m + 0.11 * math.sin(target_theta),
        0.95,
    )
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=rotated_pose,
        cubes=(rotated_cube,),
        robot_name=RobotName.FERB.value,
    )
    out_push = fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))
    replan_events = [e for e in fsm.drain_events() if "replan_moved" in e.detail]

    assert out_approach.state == PlannerState.GO_TO_APPROACH
    assert out_pivot.state == PlannerState.PUSH
    assert abs(out_pivot.cmd.wz_radps) > 0.0
    assert out_push.state == PlannerState.PUSH
    assert out_push.cmd.vx_mps > 0.0
    assert replan_events == []


def test_should_align_before_requesting_zone_and_release_at_once_on_no_path() -> None:
    model = _make_world_model(
        robot_name=RobotName.PHINEAS.value,
        peer_name=RobotName.FERB.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._state = PlannerState.REQUEST_ZONE
    fsm._target_cube_id = 40
    # Robot reaches pre-zone angled 30 deg off slot -> must align with want_zone=False first.
    off_pose = Pose2D(x_m=0.80, y_m=0.355, theta_rad=0.52)
    cube = CubeObservation(
        40,
        CubeColor.BLUE,
        0.80 + 0.11 * math.cos(0.52),
        0.355 + 0.11 * math.sin(0.52),
        0.95,
    )
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=off_pose,
        cubes=(cube,),
        robot_name=RobotName.PHINEAS.value,
    )
    out_align = fsm.step(
        model,
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=False,
            zone_ready=True,
            zone_granted=False,
            delivery_slot_xy=(1.205, 0.355),
        ),
    )

    # Once aligned toward slot -> asserts want_zone=True.
    aligned_pose = Pose2D(x_m=0.80, y_m=0.355, theta_rad=0.0)
    aligned_cube = CubeObservation(40, CubeColor.BLUE, 0.91, 0.355, 0.95)
    _update_scene(
        model,
        now_s=1.5,
        robot_pose=aligned_pose,
        cubes=(aligned_cube,),
        robot_name=RobotName.PHINEAS.value,
    )
    out_ready = fsm.step(
        model,
        CycleInputs(
            now_s=1.5,
            dt_s=0.05,
            line_detected=False,
            zone_ready=True,
            zone_granted=False,
            delivery_slot_xy=(1.205, 0.355),
        ),
    )

    # If DELIVER ALIGN_APPROACH hits NO_PATH, release_zone fires immediately without waiting.
    fsm._state = PlannerState.DELIVER
    fsm._deliver_phase = DeliverPhase.ALIGN_APPROACH
    trapped_reds = (
        CubeObservation(41, CubeColor.RED, 0.65, 0.355, 0.95),
        CubeObservation(42, CubeColor.RED, 0.80, 0.23, 0.95),
        CubeObservation(43, CubeColor.RED, 0.80, 0.48, 0.95),
        CubeObservation(44, CubeColor.RED, 0.96, 0.25, 0.95),
        CubeObservation(45, CubeColor.RED, 0.96, 0.46, 0.95),
    )
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(x_m=0.50, y_m=0.20, theta_rad=0.0),
        cubes=(aligned_cube, *trapped_reds),
        robot_name=RobotName.PHINEAS.value,
    )
    out_abort = fsm.step(
        model,
        CycleInputs(
            now_s=2.0,
            dt_s=0.05,
            line_detected=False,
            zone_ready=True,
            zone_granted=True,
            delivery_slot_xy=(1.205, 0.355),
        ),
    )

    assert out_align.state == PlannerState.REQUEST_ZONE
    assert out_align.want_zone is False
    assert abs(out_align.cmd.wz_radps) > 0.0
    assert out_ready.state == PlannerState.REQUEST_ZONE
    assert out_ready.want_zone is True
    assert out_abort.release_zone is True
    assert out_abort.delivered_color is None


def test_should_keep_leaving_past_left_zone_until_clear_and_sidestep_if_peer_blocks() -> None:
    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm._state = PlannerState.LEAVE
    fsm._delivered_ok = True

    # left:zone emitted at x=0.98 inside funnel -> MUST stay in LEAVE and keep backing out!
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.98, 0.34, 0.0),
        cubes=(),
        events=(VirtualSensorEvent.LEFT_ZONE.value,),
        in_zone=False,
        robot_name=RobotName.FERB.value,
    )
    out_still_leaving = fsm.step(
        model,
        CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False, zone_granted=True),
    )

    # Peer waiting right behind at (0.82, 0.30) -> LEAVE sidesteps out of the funnel!
    model.update_world(
        WorldSnapshot(
            received_at_s=1.2,
            cubes=(),
            robots=(
                RobotObservation(RobotName.FERB.value, 0.98, 0.34, 0.0, 0.95),
                RobotObservation(RobotName.PHINEAS.value, 0.82, 0.30, 0.0, 0.95),
            ),
        )
    )
    out_sidestep = fsm.step(
        model,
        CycleInputs(now_s=1.2, dt_s=0.05, line_detected=False, zone_granted=True),
    )

    assert out_still_leaving.state == PlannerState.LEAVE
    assert out_still_leaving.cmd.vx_mps < 0.0
    assert out_still_leaving.release_zone is False
    assert out_sidestep.state == PlannerState.LEAVE
    assert abs(out_sidestep.cmd.vy_mps) > 0.0


def test_should_park_and_stop_forward_at_165mm_red_cube_clearance() -> None:
    assert is_rear_clear_for_camera(Pose2D(DEFAULT_PARK_UPPER_XY[0], DEFAULT_PARK_UPPER_XY[1], 0.0))
    assert is_rear_clear_for_camera(Pose2D(DEFAULT_PARK_LOWER_XY[0], DEFAULT_PARK_LOWER_XY[1], 0.0))

    model = _make_world_model(
        robot_name=RobotName.FERB.value,
        peer_name=RobotName.PHINEAS.value,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    pose = Pose2D(x_m=0.50, y_m=0.35, theta_rad=0.0)
    red_just_ahead = CubeObservation(120, CubeColor.RED, 0.658, 0.35, 0.95)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=pose,
        cubes=(red_just_ahead,),
        robot_name=RobotName.FERB.value,
    )
    dummy_out = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    stopped_fwd = fsm._guard_motion_against_red_cubes(
        dummy_out,
        cmd=VelocityCmd(vx_mps=0.12, vy_mps=0.0, wz_radps=0.0),
        world_model=model,
        now_s=1.0,
    )

    assert stopped_fwd is not None
    assert stopped_fwd.cmd == ZERO_VELOCITY_CMD
    assert stopped_fwd.stall_reason == StallReason.OBSTACLE_STOP
