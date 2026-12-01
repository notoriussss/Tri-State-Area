"""Unit tests for the unified autonomous CollectorStateMachine."""

import math

import pytest
from fleet_core.constants import (
    CubeColor,
    DeliverPhase,
    ObstacleKind,
    ObstacleLevel,
    PlannerState,
    RobotName,
    VirtualSensorEvent,
)
from fleet_core.navigation import compute_approach_pose
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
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

    # 1) IDLE -> GO_TO_APPROACH
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.20, 0.45, 0.0),
        cubes=(CubeObservation(7, CubeColor.BLUE, 0.50, 0.45, 0.95),),
    )
    out_approach = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # 2) At approach pose A=(0.36, 0.45, 0.0) -> PUSH
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(0.36, 0.45, 0.0),
        cubes=(CubeObservation(7, CubeColor.BLUE, 0.50, 0.45, 0.95),),
    )
    out_push = fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))

    # 3) Cube reaches pre-zone (x >= 0.80) -> REQUEST_ZONE (waiting for Perry)
    _update_scene(
        model,
        now_s=3.0,
        robot_pose=Pose2D(0.73, 0.45, 0.0),
        cubes=(CubeObservation(7, CubeColor.BLUE, 0.85, 0.45, 0.95),),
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

    # 5) Cube crosses green line -> LEAVE (straight reverse, no rotation)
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

    # 6) Overhead emits left:zone -> release_zone=True & back to IDLE
    _update_scene(
        model,
        now_s=5.0,
        robot_pose=Pose2D(0.88, 0.355, 0.0),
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

    # Enter PUSH at approach pose
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.36, 0.45, 0.0),
        cubes=(CubeObservation(3, CubeColor.BLUE, 0.50, 0.45, 0.95),),
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # Cube slips 15 cm sideways out of scoop -> debounced until >= 0.35 s, then RECOVER
    _update_scene(
        model,
        now_s=1.1,
        robot_pose=Pose2D(0.38, 0.45, 0.0),
        cubes=(CubeObservation(3, CubeColor.BLUE, 0.50, 0.60, 0.95),),
    )
    out_debouncing = fsm.step(model, CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False))
    _update_scene(
        model,
        now_s=1.5,
        robot_pose=Pose2D(0.38, 0.45, 0.0),
        cubes=(CubeObservation(3, CubeColor.BLUE, 0.50, 0.60, 0.95),),
    )
    out_slip = fsm.step(model, CycleInputs(now_s=1.5, dt_s=0.05, line_detected=False))
    out_backing = fsm.step(model, CycleInputs(now_s=1.55, dt_s=0.05, line_detected=False))

    # Robot completes 12 cm straight backup -> GO_TO_APPROACH
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(0.25, 0.45, 0.0),
        cubes=(CubeObservation(3, CubeColor.BLUE, 0.50, 0.60, 0.95),),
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

    # 1) Ferb arrives at approach pose and pushes a yellow cube diagonally to pre-zone
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.69, 0.48, -0.95),
        cubes=(CubeObservation(35, CubeColor.YELLOW, 0.77, 0.36, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # 2) Pre-zone reached at heading -0.95 rad (~54 deg off horizontal slot heading)
    cube_at_pre_zone = CubeObservation(35, CubeColor.YELLOW, 0.84, 0.25, 0.95)
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(0.77, 0.35, -0.95),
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

    # 3) Perry grants zone -> DELIVER starts ALIGN_BACKOFF (no RECOVER, keeps zone lease)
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
        robot_pose=Pose2D(0.70, 0.45, -0.95),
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

    # 1) Enter PUSH behind blue cube, then reach pre-zone aligned with slot
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.36, 0.45, 0.0),
        cubes=(CubeObservation(10, CubeColor.BLUE, 0.50, 0.45, 0.95),),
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

    # Enter PUSH -> REQUEST_ZONE -> DELIVER in STRAIGHT_PUSH
    _update_scene(
        model,
        now_s=0.9,
        robot_pose=Pose2D(0.36, 0.45, 0.0),
        cubes=(CubeObservation(11, CubeColor.BLUE, 0.50, 0.45, 0.95),),
    )
    fsm.step(model, CycleInputs(now_s=0.9, dt_s=0.05, line_detected=False))
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.73, 0.36, 0.0),
        cubes=(CubeObservation(11, CubeColor.BLUE, 0.85, 0.36, 0.95),),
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

    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.36, 0.25, 0.0),
        cubes=(CubeObservation(35, CubeColor.YELLOW, 0.50, 0.25, 0.95),),
        robot_name=RobotName.FERB.value,
    )
    out_push = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # Overhead drops ID 35 and assigns ID 59 at nearly the same position
    _update_scene(
        model,
        now_s=1.1,
        robot_pose=Pose2D(0.39, 0.25, 0.0),
        cubes=(CubeObservation(59, CubeColor.YELLOW, 0.52, 0.26, 0.95),),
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

    # 1) Ferb pushes yellow cube 361 to pre-zone and enters DELIVER in STRAIGHT_PUSH
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.36, 0.25, 0.0),
        cubes=(CubeObservation(361, CubeColor.YELLOW, 0.50, 0.25, 0.95),),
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

    # 4) Robot reaches push_end_x (~1.065 m) -> LEAVE with delivered_ok=True
    _update_scene(
        model,
        now_s=4.0,
        robot_pose=Pose2D(1.07, 0.35, 0.0),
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
        robot_pose=Pose2D(0.88, 0.35, 0.0),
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

    # Select cube at (0.50, 0.45) -> approach is (0.36, 0.45, 0.0)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.20, 0.45, 0.0),
        cubes=(CubeObservation(40, CubeColor.BLUE, 0.50, 0.45, 0.95),),
    )
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # Robot reaches old approach (0.36, 0.45, 0.0) but cube shifted 18 cm laterally
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=Pose2D(0.36, 0.45, 0.0),
        cubes=(CubeObservation(40, CubeColor.BLUE, 0.50, 0.27, 0.95),),
    )
    out = fsm.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))

    assert out.state == PlannerState.GO_TO_APPROACH
    assert out.plan.target_pose.y_m < 0.35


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
