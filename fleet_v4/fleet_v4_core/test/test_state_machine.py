"""Unit tests for fleet_v4_core.state_machine (single-robot pick & deliver FSM)."""

import math
from dataclasses import replace

import pytest
from fleet_v4_core.constants import (
    DEFAULT_DELIVER_OCCLUSION_TIMEOUT_S,
    DEFAULT_LEAVE_CLEAR_X_M,
    DEFAULT_LINE_BACKUP_MAX_S,
    DEFAULT_LINE_BACKUP_S,
    DEFAULT_LINE_STOP_S,
    DEFAULT_LINE_TURN_S,
    DEFAULT_RECOVER_BACKUP_M,
    MEASURED_BORDER_STOP_M,
    ZONE_GREEN_LINE_X_M,
    CubeColor,
    PlannerState,
    PushStrategy,
    RobotName,
    VirtualSensorEvent,
)
from fleet_v4_core.front_camera import FrontCubeDetection
from fleet_v4_core.robot_geometry import measured_geometry_for
from fleet_v4_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    ArenaMapConfig,
    CubeObservation,
    Pose2D,
    RobotObservation,
    RobotSensors,
    VelocityCmd,
    VirtualSensorsSnapshot,
    WorldSnapshot,
)
from fleet_v4_core.world_model import WorldModel, WorldModelConfig


def _make_world() -> WorldModel:
    return WorldModel(WorldModelConfig(robot_name="ferb", peer_name="phineas"))


def _set_scene(
    world: WorldModel,
    *,
    now_s: float,
    robot: Pose2D | None,
    cubes: tuple[CubeObservation, ...],
    in_zone: bool = False,
    events: tuple[str, ...] = (),
) -> None:
    robots = (
        (RobotObservation("ferb", robot.x_m, robot.y_m, robot.theta_rad, 0.95),)
        if robot is not None
        else ()
    )
    world.update_world(WorldSnapshot(now_s, cubes, robots))
    world.update_sensors(
        VirtualSensorsSnapshot(
            received_at_s=now_s,
            robot_distance_m=-1.0,
            robots_in_zone=("ferb",) if in_zone else (),
            per_robot={"ferb": RobotSensors("ferb", 0, -1.0, events)},
        )
    )


def test_should_complete_full_pick_push_deliver_leave_cycle_and_release_zone() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))

    # 1) IDLE -> GO_TO_APPROACH for yellow cube #5 at (0.50, 0.31) -> A=(0.36, 0.31)
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.20, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )
    out_approach = fsm.step(world, CycleInputs(1.0, 0.05, False))

    # 2) Arrived at approach pose A -> PUSH
    _set_scene(
        world,
        now_s=2.0,
        robot=Pose2D(0.36, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )
    out_push = fsm.step(world, CycleInputs(2.0, 0.05, False))

    # 3) Cube reaches pre-zone (0.85, 0.31) -> REQUEST_ZONE (waiting on Perry)
    _set_scene(
        world,
        now_s=3.0,
        robot=Pose2D(0.73, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.85, 0.31, 0.95),),
    )
    out_req = fsm.step(world, CycleInputs(3.0, 0.05, False, zone_granted=False))

    # 4) Perry grants zone -> DELIVER
    out_deliver = fsm.step(world, CycleInputs(3.1, 0.05, False, zone_granted=True))

    # 5) Cube reaches commit depth (x >= 1.235) -> LEAVE (brief settle pause, then reverse)
    _set_scene(
        world,
        now_s=4.0,
        robot=Pose2D(1.10, 0.355, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 1.24, 0.355, 0.95),),
        in_zone=True,
    )
    out_settle = fsm.step(world, CycleInputs(4.0, 0.05, False, zone_granted=True))
    out_leave = fsm.step(world, CycleInputs(4.25, 0.05, False, zone_granted=True))

    # 6) Robot backs out past leave_clear_x_m -> release_zone=True & IDLE
    _set_scene(
        world,
        now_s=5.0,
        robot=Pose2D(0.79, 0.355, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 1.24, 0.355, 0.95),),
        in_zone=False,
        events=(VirtualSensorEvent.LEFT_ZONE.value,),
    )
    out_done = fsm.step(world, CycleInputs(5.0, 0.05, False, zone_granted=True))

    assert out_approach.state == PlannerState.GO_TO_APPROACH
    assert out_push.state == PlannerState.PUSH and out_push.cmd.vx_mps > 0.0
    assert out_req.state == PlannerState.REQUEST_ZONE and out_req.want_zone is True
    assert out_deliver.state == PlannerState.DELIVER and out_deliver.want_zone is True
    assert out_settle.state == PlannerState.LEAVE and out_settle.cmd.vx_mps == 0.0
    assert out_leave.state == PlannerState.LEAVE and out_leave.cmd.vx_mps < 0.0
    assert out_done.state == PlannerState.IDLE
    assert out_done.release_zone is True
    assert out_done.delivered_color == CubeColor.YELLOW
    assert fsm.delivered_count == 1


def test_should_clear_scoop_flag_and_recover_when_cube_slips_sideways_in_deliver() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.36, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )
    fsm.step(world, CycleInputs(1.0, 0.05, False))
    _set_scene(
        world,
        now_s=2.0,
        robot=Pose2D(0.73, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.85, 0.31, 0.95),),
    )
    fsm.step(world, CycleInputs(2.0, 0.05, False))
    fsm.step(world, CycleInputs(2.1, 0.05, False, zone_granted=True))
    assert fsm.state == PlannerState.DELIVER

    # Cube slips 14 cm sideways out of the scoop while visible -> immediate RECOVER.
    _set_scene(
        world,
        now_s=2.3,
        robot=Pose2D(0.82, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.90, 0.45, 0.95),),
    )
    out_slip = fsm.step(world, CycleInputs(2.3, 0.05, False, zone_granted=True))

    assert out_slip.state == PlannerState.RECOVER
    assert out_slip.cmd.vx_mps < 0.0


def test_should_abort_push_and_recover_when_cube_drifts_past_5cm_cross_track() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.36, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )
    fsm.step(world, CycleInputs(1.0, 0.05, False))
    assert fsm.state == PlannerState.PUSH

    # Cube stays inside scoop box but drifted +0.065 m off the push lane -> abort & RECOVER.
    _set_scene(
        world,
        now_s=1.5,
        robot=Pose2D(0.45, 0.36, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.58, 0.375, 0.95),),
    )
    out = fsm.step(world, CycleInputs(1.5, 0.05, False))

    assert out.state == PlannerState.RECOVER
    assert out.cmd.vx_mps < 0.0


def test_should_execute_3step_line_escape_when_black_line_is_detected() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cubes = (CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),)
    pose = Pose2D(0.20, 0.31, 0.0)
    _set_scene(world, now_s=1.0, robot=pose, cubes=cubes)
    fsm.step(world, CycleInputs(1.0, 0.05, False))

    _set_scene(world, now_s=1.10, robot=pose, cubes=cubes)
    out_stop = fsm.step(world, CycleInputs(1.10, 0.05, line_detected=True))
    _set_scene(world, now_s=1.35, robot=pose, cubes=cubes)
    out_back = fsm.step(world, CycleInputs(1.35, 0.05, line_detected=False))
    _set_scene(world, now_s=1.85, robot=pose, cubes=cubes)
    out_turn = fsm.step(world, CycleInputs(1.85, 0.05, line_detected=False))
    _set_scene(world, now_s=2.50, robot=pose, cubes=cubes)
    out_done = fsm.step(world, CycleInputs(2.50, 0.05, line_detected=False))

    assert out_stop.cmd == ZERO_VELOCITY_CMD
    assert out_back.allow_line_escape is True and out_back.cmd.vx_mps < 0.0
    assert out_turn.allow_line_escape is False and out_turn.cmd.wz_radps != 0.0
    assert out_done.state == PlannerState.IDLE


def test_should_escape_forward_when_hal_applied_reverse_before_the_line() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cubes = (CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),)
    pose = Pose2D(0.20, 0.31, 0.0)
    guard_retreat = VelocityCmd(-0.09, 0.0, 0.0)
    _set_scene(world, now_s=1.0, robot=pose, cubes=cubes)
    fsm.step(world, CycleInputs(1.0, 0.05, False))

    _set_scene(world, now_s=1.10, robot=pose, cubes=cubes)
    fsm.step(
        world,
        CycleInputs(1.10, 0.05, line_detected=True, last_applied_cmd=guard_retreat),
    )
    _set_scene(world, now_s=1.35, robot=pose, cubes=cubes)
    out_back = fsm.step(world, CycleInputs(1.35, 0.05, line_detected=False))

    assert out_back.allow_line_escape is True
    assert out_back.cmd.vx_mps > 0.0


def test_should_stop_on_pose_loss_and_resume_cleanly_when_camera_returns() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(
        world,
        now_s=1.0,
        robot=None,
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )

    out_lost = fsm.step(world, CycleInputs(1.0, 0.05, False))
    _set_scene(
        world,
        now_s=5.0,
        robot=Pose2D(0.22, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )
    out_resumed = fsm.step(world, CycleInputs(5.0, 0.05, False))

    assert out_lost.state == PlannerState.STOPPED and out_lost.cmd == ZERO_VELOCITY_CMD
    assert out_resumed.state == PlannerState.GO_TO_APPROACH


def test_should_target_delivery_slot_when_cube_is_in_waiting_area() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.40, 0.39, 0.0),
        cubes=(CubeObservation(61, CubeColor.YELLOW, 0.84, 0.39, 0.95),),
    )

    out = fsm.step(world, CycleInputs(1.0, 0.05, False, delivery_slot_xy=(1.205, 0.355)))

    assert out.state == PlannerState.GO_TO_APPROACH
    assert out.plan.target_pose is not None
    assert abs(out.plan.target_pose.theta_rad) < 0.25


def test_should_not_report_delivered_when_cube_was_never_confirmed_in_deliver() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.REQUEST_ZONE
    fsm.target_cube_id = 5
    fsm._last_cube_xy = (0.85, 0.31)
    _set_scene(world, now_s=1.0, robot=Pose2D(0.73, 0.31, 0.0), cubes=())

    fsm.step(world, CycleInputs(1.0, 0.05, False, zone_granted=True, zone_ready=True))
    _set_scene(world, now_s=1.1, robot=Pose2D(1.16, 0.355, 0.0), cubes=())
    fsm.step(world, CycleInputs(1.1, 0.05, False, zone_granted=True, zone_ready=True))
    _set_scene(
        world,
        now_s=1.2,
        robot=Pose2D(0.75, 0.355, 0.0),
        cubes=(),
        events=(VirtualSensorEvent.LEFT_ZONE.value,),
    )
    out_leave = fsm.step(world, CycleInputs(1.2, 0.05, False, zone_granted=True, zone_ready=True))

    assert out_leave.release_zone is True
    assert out_leave.delivered_color is None
    assert fsm.delivered_count == 0


def test_should_apply_front_camera_lateral_correction_during_push() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.PUSH
    fsm.target_cube_id = 12
    fsm._last_cube_xy = (0.54, 0.31)
    fsm._push_line_start = (0.54, 0.31)
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.40, 0.31, 0.0),
        cubes=(CubeObservation(12, CubeColor.YELLOW, 0.54, 0.31, 0.95),),
    )

    out = fsm.step(
        world,
        CycleInputs(
            1.0,
            0.05,
            False,
            front_cube=FrontCubeDetection(is_visible=True, lateral_error_norm=0.5, area_ratio=0.05),
        ),
    )

    assert out.state == PlannerState.PUSH
    assert out.cmd.vx_mps > 0.0
    assert out.cmd.vy_mps < 0.0


def test_should_exclude_cube_when_approach_makes_no_progress_for_stall_timeout() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cubes = (CubeObservation(5, CubeColor.YELLOW, 0.60, 0.31, 0.95),)
    held_pose = Pose2D(0.30, 0.31, 0.0)
    _set_scene(world, now_s=1.0, robot=held_pose, cubes=cubes)
    fsm.step(world, CycleInputs(1.0, 0.05, False))

    _set_scene(world, now_s=4.0, robot=held_pose, cubes=cubes)
    out_mid = fsm.step(world, CycleInputs(4.0, 0.05, False))
    _set_scene(world, now_s=7.2, robot=held_pose, cubes=cubes)
    out_stalled = fsm.step(world, CycleInputs(7.2, 0.05, False))

    assert out_mid.state == PlannerState.GO_TO_APPROACH
    assert out_stalled.state == PlannerState.IDLE
    assert out_stalled.plan.target_cube_id == 0


def test_should_not_stall_approach_while_waiting_in_traffic() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cubes = (CubeObservation(5, CubeColor.YELLOW, 0.60, 0.31, 0.95),)
    pose = Pose2D(0.30, 0.31, 0.0)
    _set_scene(world, now_s=1.0, robot=pose, cubes=cubes)
    fsm.step(world, CycleInputs(1.0, 0.05, False))

    _set_scene(world, now_s=8.5, robot=pose, cubes=cubes)
    out_wait = fsm.step(world, CycleInputs(8.5, 0.05, False, traffic_must_wait=True))
    _set_scene(world, now_s=8.6, robot=pose, cubes=cubes)
    out_resumed = fsm.step(world, CycleInputs(8.6, 0.05, False, traffic_must_wait=False))

    assert out_wait.state == PlannerState.WAIT
    assert out_resumed.state == PlannerState.GO_TO_APPROACH
    assert out_resumed.plan.target_cube_id == 5


def test_should_not_stall_approach_when_robot_is_actively_rotating_toward_target() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    cubes = (CubeObservation(20, CubeColor.BLUE, 0.62, 0.17, 0.95),)
    _set_scene(world, now_s=1.0, robot=Pose2D(0.24, 0.47, -0.13), cubes=cubes)
    fsm.step(world, CycleInputs(1.0, 0.05, False))

    _set_scene(world, now_s=4.0, robot=Pose2D(0.24, 0.47, -0.40), cubes=cubes)
    out_mid = fsm.step(world, CycleInputs(4.0, 0.05, False))
    _set_scene(world, now_s=7.2, robot=Pose2D(0.24, 0.47, -0.68), cubes=cubes)
    out_rotating = fsm.step(world, CycleInputs(7.2, 0.05, False))

    assert out_mid.state == PlannerState.GO_TO_APPROACH
    assert out_rotating.state == PlannerState.GO_TO_APPROACH
    assert out_rotating.plan.target_cube_id == 20


def test_should_stay_in_deliver_until_slot_depth_when_cube_is_on_green_line(
    caplog: pytest.LogCaptureFixture,
) -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.REQUEST_ZONE
    fsm.target_cube_id = 5
    fsm._last_cube_xy = (0.85, 0.31)
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.73, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.85, 0.31, 0.95),),
    )
    fsm.step(
        world,
        CycleInputs(1.0, 0.05, False, zone_granted=True, delivery_slot_xy=(1.245, 0.355)),
    )

    _set_scene(
        world,
        now_s=2.0,
        robot=Pose2D(1.06, 0.355, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 1.18, 0.355, 0.95),),
        in_zone=True,
    )
    out_on_line = fsm.step(world, CycleInputs(2.0, 0.05, False, zone_granted=True))
    _set_scene(
        world,
        now_s=2.5,
        robot=Pose2D(1.09, 0.355, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 1.21, 0.355, 0.95),),
        in_zone=True,
    )
    out_before_slot = fsm.step(world, CycleInputs(2.5, 0.05, False, zone_granted=True))
    _set_scene(
        world,
        now_s=3.0,
        robot=Pose2D(1.12, 0.355, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 1.245, 0.355, 0.95),),
        in_zone=True,
    )
    with caplog.at_level("INFO"):
        out_at_slot = fsm.step(world, CycleInputs(3.0, 0.05, False, zone_granted=True))

    assert out_on_line.state == PlannerState.DELIVER and out_on_line.cmd.vx_mps > 0.0
    assert out_before_slot.state == PlannerState.DELIVER and out_before_slot.cmd.vx_mps > 0.0
    assert out_at_slot.state == PlannerState.LEAVE and out_at_slot.cmd.vx_mps == 0.0
    assert "DELIVER -> LEAVE (cube_committed): own_x=1.120m cube_x=1.245m" in caplog.text


def test_should_pause_before_reversing_when_entering_leave() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.DELIVER
    fsm.target_cube_id = 5
    fsm._delivery_slot = (1.205, 0.355)
    fsm._last_cube_xy = (1.24, 0.355)
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(1.10, 0.355, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 1.24, 0.355, 0.95),),
        in_zone=True,
    )

    out_enter = fsm.step(world, CycleInputs(1.0, 0.05, False, zone_granted=True))
    out_pause = fsm.step(world, CycleInputs(1.15, 0.05, False, zone_granted=True))
    out_reverse = fsm.step(world, CycleInputs(1.21, 0.05, False, zone_granted=True))

    assert out_enter.state == PlannerState.LEAVE and out_enter.cmd.vx_mps == 0.0
    assert out_pause.state == PlannerState.LEAVE and out_pause.cmd.vx_mps == 0.0
    assert out_reverse.state == PlannerState.LEAVE and out_reverse.cmd.vx_mps < 0.0


def test_should_run_line_escape_when_line_detected_and_pose_is_none() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(
        world,
        now_s=1.0,
        robot=None,
        cubes=(),
    )

    out_stop = fsm.step(
        world,
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=True,
            last_applied_cmd=VelocityCmd(0.10, 0.0, 0.0),
        ),
    )
    out_back = fsm.step(
        world,
        CycleInputs(
            now_s=1.0 + DEFAULT_LINE_STOP_S + 0.05,
            dt_s=0.05,
            line_detected=True,
            last_applied_cmd=VelocityCmd(0.10, 0.0, 0.0),
        ),
    )

    assert out_stop.state != PlannerState.STOPPED
    assert out_stop.cmd == ZERO_VELOCITY_CMD
    assert out_back.state != PlannerState.STOPPED
    assert out_back.allow_line_escape is True
    assert out_back.cmd.vx_mps < 0.0


def test_should_continue_line_escape_when_pose_lost_mid_escape() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.58, 0.65, 0.0),
        cubes=(),
    )
    fsm.step(
        world,
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=True,
            last_applied_cmd=VelocityCmd(0.10, 0.0, 0.0),
        ),
    )
    t_back = 1.0 + DEFAULT_LINE_STOP_S + 0.05
    t_turn = t_back + DEFAULT_LINE_BACKUP_S + 0.05
    _set_scene(world, now_s=t_back, robot=None, cubes=())

    out_back = fsm.step(
        world,
        CycleInputs(
            now_s=t_back,
            dt_s=0.05,
            line_detected=False,
        ),
    )
    _set_scene(world, now_s=t_turn, robot=None, cubes=())
    out_turn = fsm.step(
        world,
        CycleInputs(
            now_s=t_turn,
            dt_s=0.05,
            line_detected=False,
        ),
    )

    assert out_back.allow_line_escape is True
    assert out_back.cmd.vx_mps < 0.0
    assert out_turn.allow_line_escape is False
    assert out_turn.cmd.wz_radps < 0.0


def test_should_keep_backing_up_while_black_when_sensor_exceeds_backup_margin() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(world, now_s=1.0, robot=None, cubes=())
    fsm.step(
        world,
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=True,
            last_applied_cmd=VelocityCmd(0.10, 0.0, 0.0),
        ),
    )
    t_backup_start = 1.0 + DEFAULT_LINE_STOP_S + 0.05
    t_past_margin = t_backup_start + DEFAULT_LINE_BACKUP_S + 0.30
    t_cleared = t_past_margin + 0.10

    fsm.step(world, CycleInputs(now_s=t_backup_start, dt_s=0.05, line_detected=True))
    out_still_black = fsm.step(
        world,
        CycleInputs(now_s=t_past_margin, dt_s=0.05, line_detected=True),
    )
    out_white_margin = fsm.step(
        world,
        CycleInputs(now_s=t_cleared, dt_s=0.05, line_detected=False),
    )
    out_turn = fsm.step(
        world,
        CycleInputs(
            now_s=t_cleared + DEFAULT_LINE_BACKUP_S + 0.05,
            dt_s=0.05,
            line_detected=False,
        ),
    )

    assert out_still_black.allow_line_escape is True
    assert out_still_black.cmd.vx_mps < 0.0
    assert out_white_margin.allow_line_escape is True
    assert out_white_margin.cmd.vx_mps < 0.0
    assert out_turn.allow_line_escape is False
    assert out_turn.cmd.wz_radps != 0.0


def test_should_stop_safely_when_black_sensor_exceeds_max_backup() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(world, now_s=1.0, robot=None, cubes=())
    fsm.step(
        world,
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=True,
            last_applied_cmd=VelocityCmd(0.10, 0.0, 0.0),
        ),
    )
    t_backup_start = 1.0 + DEFAULT_LINE_STOP_S + 0.05
    t_over_max = t_backup_start + DEFAULT_LINE_BACKUP_MAX_S + 0.05

    fsm.step(world, CycleInputs(now_s=t_backup_start, dt_s=0.05, line_detected=True))
    out_fault = fsm.step(
        world,
        CycleInputs(now_s=t_over_max, dt_s=0.05, line_detected=True),
    )

    assert out_fault.state == PlannerState.STOPPED
    assert out_fault.cmd == ZERO_VELOCITY_CMD
    assert out_fault.allow_line_escape is False


def test_should_restart_line_escape_when_line_retriggered_during_recovery_turn() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    pose = Pose2D(0.58, 0.65, 0.0)
    _set_scene(world, now_s=1.0, robot=pose, cubes=())
    fsm.step(
        world,
        CycleInputs(1.0, 0.05, line_detected=True, last_applied_cmd=VelocityCmd(0.10, 0.0, 0.0)),
    )
    t_back = 1.0 + DEFAULT_LINE_STOP_S + 0.05
    t_turn = t_back + DEFAULT_LINE_BACKUP_S + 0.05
    fsm.step(world, CycleInputs(t_back, 0.05, line_detected=False))
    out_turn = fsm.step(world, CycleInputs(t_turn, 0.05, line_detected=False))
    out_rehit = fsm.step(
        world,
        CycleInputs(
            t_turn + 0.1, 0.05, line_detected=True, last_applied_cmd=VelocityCmd(0.0, 0.0, -0.8)
        ),
    )

    assert out_turn.cmd.wz_radps != 0.0
    assert out_rehit.cmd == ZERO_VELOCITY_CMD
    assert out_rehit.allow_line_escape is False


def test_should_escape_inward_when_pose_known_and_last_linear_unknown() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(world, now_s=1.0, robot=Pose2D(0.12, 0.35, 0.0), cubes=())
    fsm.step(
        world,
        CycleInputs(1.0, 0.05, line_detected=True, last_applied_cmd=ZERO_VELOCITY_CMD),
    )

    out_back = fsm.step(
        world,
        CycleInputs(1.0 + DEFAULT_LINE_STOP_S + 0.05, 0.05, line_detected=False),
    )

    assert out_back.allow_line_escape is True
    assert out_back.cmd.vx_mps > 0.0


def test_should_emit_zero_and_stop_when_line_escape_finishes_with_pose_none() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(world, now_s=1.0, robot=None, cubes=())
    fsm.step(
        world,
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=True,
            last_applied_cmd=VelocityCmd(0.10, 0.0, 0.0),
        ),
    )
    t_back = 1.0 + DEFAULT_LINE_STOP_S + 0.05
    t_turn = t_back + DEFAULT_LINE_BACKUP_S + 0.05
    t_done = t_turn + DEFAULT_LINE_TURN_S + 0.05
    fsm.step(world, CycleInputs(now_s=t_back, dt_s=0.05, line_detected=False))
    fsm.step(world, CycleInputs(now_s=t_turn, dt_s=0.05, line_detected=False))

    out_done = fsm.step(world, CycleInputs(now_s=t_done, dt_s=0.05, line_detected=False))

    assert out_done.state == PlannerState.STOPPED
    assert out_done.cmd == ZERO_VELOCITY_CMD
    assert out_done.allow_line_escape is False


def test_should_confirm_delivery_in_deliver_when_cube_reid_inside_zone() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm.state = PlannerState.DELIVER
    fsm.target_cube_id = 12
    fsm._delivery_slot = (1.205, 0.355)
    fsm._last_cube_xy = (1.16, 0.355)
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(1.10, 0.355, 0.0),
        cubes=(CubeObservation(99, CubeColor.BLUE, 1.24, 0.355, 0.95),),
        in_zone=True,
    )

    out_leave = fsm.step(
        world,
        CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False, zone_granted=True),
    )

    assert out_leave.state == PlannerState.LEAVE
    assert fsm.target_cube_id == 99


def test_should_keep_pushing_in_deliver_when_overhead_occluded_and_front_camera_sees_cube() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm.state = PlannerState.DELIVER
    fsm.target_cube_id = 12
    fsm._delivery_slot = (1.205, 0.355)
    fsm._last_cube_xy = (0.98, 0.355)
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.92, 0.355, 0.0),
        cubes=(),
        in_zone=False,
    )
    front_det = FrontCubeDetection(is_visible=True, lateral_error_norm=0.0, area_ratio=0.08)

    fsm.step(
        world,
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            front_cube=front_det,
        ),
    )
    _set_scene(
        world,
        now_s=1.0 + DEFAULT_DELIVER_OCCLUSION_TIMEOUT_S + 0.5,
        robot=Pose2D(1.05, 0.355, 0.0),
        cubes=(),
        in_zone=True,
    )
    out_push = fsm.step(
        world,
        CycleInputs(
            now_s=1.0 + DEFAULT_DELIVER_OCCLUSION_TIMEOUT_S + 0.5,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            front_cube=front_det,
        ),
    )

    assert out_push.state == PlannerState.DELIVER
    assert out_push.cmd.vx_mps > 0.0


def test_should_retry_same_cube_after_recover_despite_flicker_and_reid() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm.state = PlannerState.RECOVER
    fsm.target_cube_id = 12
    fsm._last_cube_xy = (0.60, 0.40)
    fsm._recover_start_xy = (0.50, 0.40)
    fsm._recover_started_s = 1.0
    other_cube = CubeObservation(50, CubeColor.BLUE, 0.30, 0.50, 0.95)
    _set_scene(
        world,
        now_s=1.5,
        robot=Pose2D(0.50 - DEFAULT_RECOVER_BACKUP_M, 0.40, 0.0),
        cubes=(other_cube,),
    )

    out_recover_done = fsm.step(world, CycleInputs(now_s=1.5, dt_s=0.05, line_detected=False))
    _set_scene(
        world,
        now_s=1.55,
        robot=Pose2D(0.50 - DEFAULT_RECOVER_BACKUP_M, 0.40, 0.0),
        cubes=(other_cube,),
    )
    out_flicker = fsm.step(world, CycleInputs(now_s=1.55, dt_s=0.05, line_detected=False))
    reid_same_cube = CubeObservation(99, CubeColor.BLUE, 0.76, 0.40, 0.95)
    _set_scene(
        world,
        now_s=1.60,
        robot=Pose2D(0.50 - DEFAULT_RECOVER_BACKUP_M, 0.40, 0.0),
        cubes=(other_cube, reid_same_cube),
    )
    out_reacquired = fsm.step(world, CycleInputs(now_s=1.60, dt_s=0.05, line_detected=False))

    assert out_recover_done.state == PlannerState.GO_TO_APPROACH
    assert out_flicker.state == PlannerState.GO_TO_APPROACH
    assert out_flicker.plan.target_cube_id == 12
    assert out_reacquired.state == PlannerState.GO_TO_APPROACH
    assert out_reacquired.plan.target_cube_id == 99


def test_should_keep_committed_approach_plan_when_cube_jitters_within_tolerance() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.20, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.60, 0.31, 0.95),),
    )
    out_first = fsm.step(world, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    # 1.5 cm cube jitter within PLAN_REPLAN_CUBE_SHIFT_M before refresh period keeps exact plan.
    _set_scene(
        world,
        now_s=1.1,
        robot=Pose2D(0.21, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.615, 0.32, 0.95),),
    )
    out_second = fsm.step(world, CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False))

    assert out_second.plan.target_pose == out_first.plan.target_pose
    assert out_second.plan.path == out_first.plan.path


def test_should_use_front_camera_only_during_initial_engage_not_mid_push() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.PUSH
    fsm.target_cube_id = 12
    fsm._last_cube_xy = (0.54, 0.31)
    fsm._push_line_start = (0.54, 0.31)
    front_det = FrontCubeDetection(is_visible=True, lateral_error_norm=0.5, area_ratio=0.05)
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.40, 0.31, 0.0),
        cubes=(CubeObservation(12, CubeColor.YELLOW, 0.54, 0.31, 0.95),),
    )

    out_engage = fsm.step(
        world,
        CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False, front_cube=front_det),
    )
    _set_scene(
        world,
        now_s=2.0,
        robot=Pose2D(0.48, 0.31, 0.0),
        cubes=(CubeObservation(12, CubeColor.YELLOW, 0.62, 0.31, 0.95),),
    )
    out_mid_push = fsm.step(
        world,
        CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False, front_cube=front_det),
    )

    assert out_engage.cmd.vy_mps < 0.0
    assert out_mid_push.cmd.vy_mps == 0.0


def test_should_enter_strafe_align_and_transition_to_push_when_cube_reaches_lane() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.625, 0.54, 0.0),
        cubes=(CubeObservation(21, CubeColor.YELLOW, 0.72, 0.54, 0.95),),
    )

    out_strafe = fsm.step(world, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    _set_scene(
        world,
        now_s=1.5,
        robot=Pose2D(0.62, 0.31, 0.0),
        cubes=(CubeObservation(21, CubeColor.YELLOW, 0.72, 0.31, 0.95),),
    )
    out_push = fsm.step(world, CycleInputs(now_s=1.5, dt_s=0.05, line_detected=False))

    assert out_strafe.state == PlannerState.STRAFE_ALIGN
    assert out_strafe.cmd.vy_mps < 0.0
    assert out_strafe.cmd.vx_mps > 0.0
    assert out_strafe.cmd.wz_radps == 0.0
    assert out_push.state == PlannerState.PUSH
    assert out_push.cmd.vx_mps > 0.0


def test_should_keep_straight_push_for_aligned_cube_without_strafe_align() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.38, 0.31, 0.0),
        cubes=(CubeObservation(22, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )

    out = fsm.step(world, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    assert out.state == PlannerState.PUSH
    assert out.cmd.vx_mps > 0.0


def test_should_settle_near_park_pose_facing_right_without_oscillating() -> None:
    world = _make_world()
    cfg = default_state_machine_config(RobotName.FERB.value)
    fsm = CollectorStateMachine(cfg)
    park = cfg.mission.park_pose
    _set_scene(world, now_s=1.0, robot=Pose2D(park.x_m, park.y_m, 1.2), cubes=())

    out_turn = fsm.step(world, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    _set_scene(
        world,
        now_s=1.5,
        robot=Pose2D(park.x_m + 0.04, park.y_m - 0.03, 0.25),
        cubes=(),
    )
    out_settled = fsm.step(world, CycleInputs(now_s=1.5, dt_s=0.05, line_detected=False))
    _set_scene(
        world,
        now_s=2.0,
        robot=Pose2D(park.x_m + 0.06, park.y_m - 0.04, -0.30),
        cubes=(),
    )
    out_jitter = fsm.step(world, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))

    assert out_turn.state == PlannerState.IDLE
    assert out_turn.cmd.vx_mps == 0.0
    assert out_turn.cmd.wz_radps < 0.0
    assert out_settled.cmd == ZERO_VELOCITY_CMD
    assert out_jitter.cmd == ZERO_VELOCITY_CMD


def test_should_stop_without_blind_motion_when_world_topic_is_stale() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.24, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )
    fsm.step(world, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    out_stale = fsm.step(world, CycleInputs(now_s=2.5, dt_s=0.05, line_detected=False))

    assert out_stale.state == PlannerState.STOPPED
    assert out_stale.cmd == ZERO_VELOCITY_CMD


def test_should_ignore_brief_pose_flicker_within_grace_period() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.24, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )
    fsm.step(world, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    _set_scene(
        world,
        now_s=1.1,
        robot=None,
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )

    out_flicker = fsm.step(world, CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False))

    assert out_flicker.state == PlannerState.GO_TO_APPROACH
    assert out_flicker.cmd == ZERO_VELOCITY_CMD
    assert fsm.target_cube_id == 5


def test_should_require_stable_reacquire_debounce_before_resuming() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.24, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )
    fsm.step(world, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    _set_scene(
        world,
        now_s=1.1,
        robot=None,
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )
    fsm.step(world, CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False))
    _set_scene(
        world,
        now_s=1.5,
        robot=None,
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )
    out_lost = fsm.step(world, CycleInputs(now_s=1.5, dt_s=0.05, line_detected=False))
    _set_scene(
        world,
        now_s=1.6,
        robot=Pose2D(0.24, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )
    out_first_seen = fsm.step(world, CycleInputs(now_s=1.6, dt_s=0.05, line_detected=False))
    _set_scene(
        world,
        now_s=1.9,
        robot=Pose2D(0.24, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )
    out_confirmed = fsm.step(world, CycleInputs(now_s=1.9, dt_s=0.05, line_detected=False))

    assert out_lost.state == PlannerState.RECOVER
    assert out_first_seen.state == PlannerState.RECOVER
    assert out_first_seen.cmd == ZERO_VELOCITY_CMD
    assert out_confirmed.state == PlannerState.GO_TO_APPROACH


def test_should_enter_stopped_fallback_when_blind_return_times_out() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.24, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95),),
    )
    fsm.step(world, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    _set_scene(world, now_s=1.1, robot=None, cubes=())
    fsm.step(world, CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False))
    _set_scene(world, now_s=1.5, robot=None, cubes=())
    out_blind = fsm.step(world, CycleInputs(now_s=1.5, dt_s=0.05, line_detected=False))
    _set_scene(world, now_s=3.6, robot=None, cubes=())
    out_timeout = fsm.step(world, CycleInputs(now_s=3.6, dt_s=0.05, line_detected=False))
    _set_scene(world, now_s=3.8, robot=None, cubes=())
    out_still_stopped = fsm.step(world, CycleInputs(now_s=3.8, dt_s=0.05, line_detected=False))

    assert out_blind.state == PlannerState.RECOVER
    assert out_blind.cmd != ZERO_VELOCITY_CMD
    assert out_timeout.state == PlannerState.STOPPED
    assert out_timeout.cmd == ZERO_VELOCITY_CMD
    assert out_still_stopped.state == PlannerState.STOPPED
    assert out_still_stopped.cmd == ZERO_VELOCITY_CMD


def test_should_release_zone_if_pose_lost_permanently_during_deliver() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.DELIVER
    fsm.target_cube_id = 5
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.95, 0.31, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 1.09, 0.31, 0.95),),
    )
    fsm.step(world, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False, zone_granted=True))
    _set_scene(world, now_s=1.1, robot=None, cubes=())
    fsm.step(world, CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False, zone_granted=True))
    _set_scene(world, now_s=1.5, robot=None, cubes=())
    fsm.step(world, CycleInputs(now_s=1.5, dt_s=0.05, line_detected=False, zone_granted=True))
    _set_scene(world, now_s=3.6, robot=None, cubes=())

    out_timeout = fsm.step(
        world,
        CycleInputs(now_s=3.6, dt_s=0.05, line_detected=False, zone_granted=True),
    )

    assert out_timeout.state == PlannerState.STOPPED
    assert out_timeout.release_zone is True
    assert out_timeout.delivered_color is None


def test_should_park_safely_when_pose_recovery_budget_is_exhausted() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95)
    _set_scene(world, now_s=1.0, robot=Pose2D(0.24, 0.31, 0.0), cubes=(cube,))
    fsm.step(world, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    # First pose loss + recovery
    _set_scene(world, now_s=1.1, robot=None, cubes=(cube,))
    fsm.step(world, CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False))
    _set_scene(world, now_s=1.5, robot=None, cubes=(cube,))
    fsm.step(world, CycleInputs(now_s=1.5, dt_s=0.05, line_detected=False))
    _set_scene(world, now_s=1.6, robot=Pose2D(0.24, 0.31, 0.0), cubes=(cube,))
    fsm.step(world, CycleInputs(now_s=1.6, dt_s=0.05, line_detected=False))
    _set_scene(world, now_s=1.9, robot=Pose2D(0.24, 0.31, 0.0), cubes=(cube,))
    fsm.step(world, CycleInputs(now_s=1.9, dt_s=0.05, line_detected=False))
    # Second pose loss within window -> reacquire exhausts budget -> exclude cube and IDLE
    _set_scene(world, now_s=2.0, robot=None, cubes=(cube,))
    fsm.step(world, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))
    _set_scene(world, now_s=2.4, robot=None, cubes=(cube,))
    fsm.step(world, CycleInputs(now_s=2.4, dt_s=0.05, line_detected=False))
    _set_scene(world, now_s=2.5, robot=Pose2D(0.24, 0.31, 0.0), cubes=(cube,))
    fsm.step(world, CycleInputs(now_s=2.5, dt_s=0.05, line_detected=False))
    _set_scene(world, now_s=2.8, robot=Pose2D(0.24, 0.31, 0.0), cubes=(cube,))

    out_exhausted = fsm.step(world, CycleInputs(now_s=2.8, dt_s=0.05, line_detected=False))

    assert out_exhausted.state == PlannerState.IDLE
    assert fsm.target_cube_id == 0


def test_should_keep_pose_history_across_reset_and_run_blind_return() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.record_pose(Pose2D(0.30, 0.31, 0.0), 1.0)
    fsm.record_pose(Pose2D(0.08, 0.31, 0.0), 1.1)
    fsm.reset()
    _set_scene(world, now_s=1.2, robot=None, cubes=())
    fsm.step(world, CycleInputs(now_s=1.2, dt_s=0.05, line_detected=False))
    _set_scene(world, now_s=1.6, robot=None, cubes=())

    out_blind = fsm.step(world, CycleInputs(now_s=1.6, dt_s=0.05, line_detected=False))

    assert out_blind.state == PlannerState.RECOVER
    assert out_blind.cmd.vx_mps > 0.0
    assert out_blind.cmd.wz_radps == 0.0


def test_should_never_rotate_in_deliver_once_robot_enters_manipulator_corridor() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.DELIVER
    fsm.target_cube_id = 5
    fsm._delivery_slot = (1.205, 0.395)
    fsm._last_cube_xy = (1.17, 0.355)
    fsm._push_line_start = (0.85, 0.355)
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(1.05, 0.355, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 1.17, 0.355, 0.95),),
        in_zone=True,
    )

    out = fsm.step(world, CycleInputs(1.0, 0.05, False, zone_granted=True))

    assert out.state == PlannerState.DELIVER
    assert out.cmd.vx_mps > 0.0
    assert out.cmd.wz_radps == 0.0


def test_should_reverse_instead_of_turning_when_severely_misaligned_inside_deliver() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.DELIVER
    fsm.target_cube_id = 5
    fsm._delivery_slot = (1.205, 0.355)
    fsm._last_cube_xy = (1.15, 0.42)
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(1.05, 0.355, math.radians(35.0)),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 1.15, 0.42, 0.95),),
        in_zone=True,
    )

    out_enter = fsm.step(world, CycleInputs(1.0, 0.05, False, zone_granted=True))
    out_reverse = fsm.step(world, CycleInputs(1.25, 0.05, False, zone_granted=True))

    assert out_enter.state == PlannerState.LEAVE
    assert out_enter.cmd.vx_mps <= 0.0
    assert out_enter.cmd.wz_radps == 0.0
    assert out_reverse.state == PlannerState.LEAVE
    assert out_reverse.cmd.vx_mps < 0.0
    assert out_reverse.cmd.wz_radps == 0.0


def test_should_keep_reversing_in_leave_even_when_left_zone_event_fires_early() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.LEAVE
    fsm.target_cube_id = 5
    fsm._leave_started_s = 1.0
    fsm._deliver_cube_confirmed = True
    _set_scene(
        world,
        now_s=1.30,
        robot=Pose2D(1.02, 0.355, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 1.24, 0.355, 0.95),),
        in_zone=False,
        events=(VirtualSensorEvent.LEFT_ZONE.value,),
    )

    out = fsm.step(world, CycleInputs(1.30, 0.05, False, zone_granted=True))

    assert out.state == PlannerState.LEAVE
    assert out.cmd.vx_mps < 0.0
    assert out.cmd.wz_radps == 0.0
    assert out.release_zone is False


def test_should_finish_leave_and_release_zone_only_after_scoop_clears_zone() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.LEAVE
    fsm.target_cube_id = 5
    fsm._leave_started_s = 1.0
    fsm._deliver_cube_confirmed = True
    _set_scene(
        world,
        now_s=2.0,
        robot=Pose2D(DEFAULT_LEAVE_CLEAR_X_M, 0.355, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 1.24, 0.355, 0.95),),
        in_zone=False,
    )

    out = fsm.step(world, CycleInputs(2.0, 0.05, False, zone_granted=True))

    assert out.state == PlannerState.IDLE
    assert out.release_zone is True
    assert out.delivered_color == CubeColor.YELLOW
    assert out.cmd == ZERO_VELOCITY_CMD


def test_should_seat_and_pivot_cube_from_side_approach_into_push() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(5, CubeColor.YELLOW, 0.24, 0.32, 0.95)
    _set_scene(world, now_s=1.0, robot=Pose2D(0.24, 0.22, math.pi / 2.0), cubes=(cube,))
    # Latches CAPTURE_AND_PIVOT and enters PIVOT_ALIGN after reaching the side approach.
    fsm.target_cube_id = 5
    fsm._push_strategy = PushStrategy.CAPTURE_AND_PIVOT
    fsm._strafe_lane_y_m = 0.31
    fsm.state = PlannerState.PIVOT_ALIGN
    fsm._pivot_started_s = 1.0

    out_pivot = fsm.step(world, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))
    cube_pivoted = CubeObservation(5, CubeColor.YELLOW, 0.34, 0.315, 0.95)
    _set_scene(world, now_s=2.0, robot=Pose2D(0.24, 0.31, 0.05), cubes=(cube_pivoted,))
    out_push = fsm.step(world, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))

    assert out_pivot.state == PlannerState.PIVOT_ALIGN
    assert out_pivot.cmd.vx_mps > 0.0
    assert out_pivot.cmd.wz_radps < 0.0
    assert out_push.state == PlannerState.PUSH


def test_should_recover_if_cube_escapes_during_pivot_align() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.PIVOT_ALIGN
    fsm.target_cube_id = 5
    fsm._pivot_started_s = 1.0
    _set_scene(
        world,
        now_s=1.2,
        robot=Pose2D(0.24, 0.22, math.pi / 2.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.50, 0.55, 0.95),),
    )

    out = fsm.step(world, CycleInputs(now_s=1.2, dt_s=0.05, line_detected=False))

    assert out.state == PlannerState.RECOVER
    assert out.cmd.vx_mps < 0.0


def test_should_clear_strafe_timer_across_pivot_and_unstick_transitions() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(5, CubeColor.YELLOW, 0.37, 0.35, 0.95)
    fsm.state = PlannerState.STRAFE_ALIGN
    fsm.target_cube_id = 5
    fsm._push_strategy = PushStrategy.CAPTURE_AND_PIVOT
    fsm._strafe_lane_y_m = 0.31
    fsm._strafe_started_s = 1.0
    _set_scene(
        world,
        now_s=5.0,
        robot=Pose2D(0.25, 0.35, math.pi / 2.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.25, 0.45, 0.95),),
    )

    out_pivot = fsm.step(world, CycleInputs(now_s=5.0, dt_s=0.05, line_detected=False))
    _set_scene(
        world,
        now_s=5.1,
        robot=Pose2D(0.14, 0.31, math.pi),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.04, 0.31, 0.95),),
    )
    out_unstick = fsm.step(world, CycleInputs(now_s=5.1, dt_s=0.05, line_detected=False))

    assert cube.cube_id == 5
    assert out_pivot.state == PlannerState.PIVOT_ALIGN
    assert fsm._strafe_started_s is None or fsm._strafe_started_s == 5.1
    assert out_unstick.state == PlannerState.STRAFE_ALIGN


def test_should_fallback_to_turn_in_approach_when_linear_strafe_clips_border() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.24, 0.175, -0.35),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 0.09, 0.24, 0.95),),
    )
    fsm.state = PlannerState.GO_TO_APPROACH
    fsm.target_cube_id = 5
    fsm._approach_pose = Pose2D(0.225, 0.24, math.pi)
    fsm._path = ((0.24, 0.175), (0.225, 0.24))

    cmd = fsm._resolve_approach_cmd(
        Pose2D(0.24, 0.175, -0.35),
        final_heading=math.pi,
    )

    assert cmd != ZERO_VELOCITY_CMD
    assert abs(cmd.wz_radps) > 0.0


def test_should_recenter_into_entry_y_band_when_deliver_drifts_below_notch() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.DELIVER
    fsm.target_cube_id = 5
    fsm._delivery_slot = (1.205, 0.355)
    fsm._last_cube_xy = (1.07, 0.28)
    _set_scene(
        world,
        now_s=2.0,
        robot=Pose2D(0.95, 0.265, 0.29),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 1.07, 0.28, 0.95),),
        in_zone=False,
    )

    out = fsm.step(world, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False, zone_granted=True))

    assert out.state == PlannerState.DELIVER
    assert out.cmd.wz_radps < 0.0 or out.cmd.vy_mps > 0.0


def test_should_center_y_in_request_zone_before_entering_deliver() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm.state = PlannerState.REQUEST_ZONE
    fsm.target_cube_id = 7
    fsm._last_cube_xy = (0.97, 0.418)
    _set_scene(
        world,
        now_s=2.0,
        robot=Pose2D(0.85, 0.418, -0.10),
        cubes=(CubeObservation(7, CubeColor.BLUE, 0.97, 0.418, 0.95),),
    )

    out = fsm.step(
        world,
        CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False, delivery_slot_xy=(1.205, 0.355)),
    )

    assert out.state == PlannerState.REQUEST_ZONE
    assert out.want_zone is False
    assert out.cmd.vy_mps < 0.0


def test_should_realign_instead_of_heading_abort_at_0964m_outside_protected_zone() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm.state = PlannerState.DELIVER
    fsm.target_cube_id = 7
    fsm._delivery_slot = (1.205, 0.355)
    fsm._last_cube_xy = (1.07, 0.41)
    _set_scene(
        world,
        now_s=2.0,
        robot=Pose2D(0.964, 0.355, 0.55),
        cubes=(CubeObservation(7, CubeColor.BLUE, 1.07, 0.41, 0.95),),
        in_zone=False,
    )

    out = fsm.step(world, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False, zone_granted=True))

    assert out.state == PlannerState.DELIVER
    assert out.cmd.wz_radps < 0.0


def test_should_enter_seat_and_push_without_recover_at_max_approach_tolerance() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95)
    _set_scene(world, now_s=1.0, robot=Pose2D(0.20, 0.31, 0.0), cubes=(cube,))
    fsm.step(world, CycleInputs(1.0, 0.05, False))
    assert fsm._approach_pose is not None
    # Arrive within pos_tolerance_m (0.032 m) and align_tolerance_rad (-0.21 rad):
    # rotated scoop sees lateral_m > SCOOP_CONTACT_MAX_LATERAL_M (0.045 m).
    arrived_pose = Pose2D(
        fsm._approach_pose.x_m - 0.020,
        fsm._approach_pose.y_m - 0.025,
        fsm._approach_pose.theta_rad - 0.21,
    )
    _set_scene(world, now_s=2.0, robot=arrived_pose, cubes=(cube,))

    out_seat = fsm.step(world, CycleInputs(2.0, 0.05, False))

    assert out_seat.state == PlannerState.PUSH
    assert out_seat.plan.target_cube_id == 5
    assert out_seat.cmd.vy_mps > 0.0


def test_should_abort_seat_when_seat_duration_exceeds_timeout() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(5, CubeColor.YELLOW, 0.50, 0.55, 0.95)
    _set_scene(world, now_s=1.0, robot=Pose2D(0.20, 0.31, 0.0), cubes=(cube,))
    fsm.step(world, CycleInputs(1.0, 0.05, False))
    assert fsm._approach_pose is not None
    cos_t = math.cos(fsm._approach_pose.theta_rad)
    sin_t = math.sin(fsm._approach_pose.theta_rad)
    arrived_pose = Pose2D(
        fsm._approach_pose.x_m - 0.025 * cos_t,
        fsm._approach_pose.y_m - 0.025 * sin_t,
        fsm._approach_pose.theta_rad,
    )
    _set_scene(world, now_s=2.0, robot=arrived_pose, cubes=(cube,))
    out_seat = fsm.step(world, CycleInputs(2.0, 0.05, False))
    _set_scene(world, now_s=4.6, robot=arrived_pose, cubes=(cube,))
    out_timeout = fsm.step(world, CycleInputs(4.6, 0.05, False))

    assert out_seat.state == PlannerState.PUSH
    assert out_timeout.state == PlannerState.RECOVER
    assert out_timeout.cmd.vx_mps < 0.0


def test_should_keep_target_and_engage_when_overhead_occludes_cube_but_front_camera_sees_it() -> (
    None
):
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95)
    _set_scene(world, now_s=1.0, robot=Pose2D(0.20, 0.31, 0.0), cubes=(cube,))
    fsm.step(world, CycleInputs(1.0, 0.05, False))
    _set_scene(world, now_s=2.0, robot=Pose2D(0.35, 0.31, 0.0), cubes=())
    front_det = FrontCubeDetection(is_visible=True, lateral_error_norm=-0.5, area_ratio=0.06)

    out_engage = fsm.step(world, CycleInputs(2.0, 0.05, False, front_cube=front_det))

    assert out_engage.state == PlannerState.PUSH
    assert out_engage.plan.target_cube_id == 5
    assert out_engage.cmd.vx_mps > 0.0
    assert out_engage.cmd.vy_mps > 0.0


def test_should_continue_occluded_push_with_front_camera_alignment_up_to_limit() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.PUSH
    fsm.target_cube_id = 5
    fsm._last_cube_xy = (0.50, 0.31)
    front_det = FrontCubeDetection(is_visible=True, lateral_error_norm=0.4, area_ratio=0.06)
    _set_scene(world, now_s=1.0, robot=Pose2D(0.38, 0.31, 0.0), cubes=())

    out_push = fsm.step(world, CycleInputs(1.0, 0.05, False, front_cube=front_det))
    _set_scene(world, now_s=2.5, robot=Pose2D(0.50, 0.31, 0.0), cubes=())
    out_still_ok = fsm.step(world, CycleInputs(2.5, 0.05, False, front_cube=front_det))
    _set_scene(world, now_s=3.9, robot=Pose2D(0.60, 0.31, 0.0), cubes=())
    out_timed_out = fsm.step(world, CycleInputs(3.9, 0.05, False, front_cube=front_det))

    assert out_push.state == PlannerState.PUSH
    assert out_push.cmd.vy_mps < 0.0
    assert out_still_ok.state == PlannerState.PUSH
    assert out_timed_out.state == PlannerState.RECOVER


def test_should_recover_before_reset_when_committed_cube_occluded_without_front_camera() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95)
    _set_scene(world, now_s=1.0, robot=Pose2D(0.20, 0.31, 0.0), cubes=(cube,))
    fsm.step(world, CycleInputs(1.0, 0.05, False))
    _set_scene(world, now_s=2.0, robot=Pose2D(0.32, 0.31, 0.0), cubes=())
    fsm.step(world, CycleInputs(2.0, 0.05, False))
    _set_scene(world, now_s=3.3, robot=Pose2D(0.32, 0.31, 0.0), cubes=())

    out_recover = fsm.step(world, CycleInputs(3.3, 0.05, False))

    assert out_recover.state == PlannerState.RECOVER
    assert out_recover.plan.target_cube_id == 5


def test_should_debounce_blocked_approach_before_releasing_target() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95)
    _set_scene(world, now_s=1.0, robot=Pose2D(0.20, 0.31, 0.0), cubes=(cube,))
    fsm.step(world, CycleInputs(1.0, 0.05, False))
    # Peer temporarily sits near cube -> blocks all approach poses -> must hold target (< 0.60 s).
    world.update_world(
        WorldSnapshot(
            2.0,
            (cube,),
            (
                RobotObservation("ferb", 0.22, 0.31, 0.0, 0.95),
                RobotObservation("phineas", 0.50, 0.35, 0.0, 0.95),
            ),
        )
    )
    out_hold = fsm.step(world, CycleInputs(2.0, 0.05, False))
    world.update_world(
        WorldSnapshot(
            2.4,
            (cube,),
            (
                RobotObservation("ferb", 0.22, 0.31, 0.0, 0.95),
                RobotObservation("phineas", 0.50, 0.35, 0.0, 0.95),
            ),
        )
    )
    out_still_hold = fsm.step(world, CycleInputs(2.4, 0.05, False))
    world.update_world(
        WorldSnapshot(
            2.7,
            (cube,),
            (
                RobotObservation("ferb", 0.22, 0.31, 0.0, 0.95),
                RobotObservation("phineas", 0.50, 0.35, 0.0, 0.95),
            ),
        )
    )
    out_released = fsm.step(world, CycleInputs(2.7, 0.05, False))

    assert out_hold.state == PlannerState.GO_TO_APPROACH
    assert out_hold.plan.target_cube_id == 5
    assert out_still_hold.state == PlannerState.GO_TO_APPROACH
    assert out_still_hold.plan.target_cube_id == 5
    assert out_released.state == PlannerState.IDLE
    assert out_released.plan.target_cube_id == 0


def test_should_promote_to_carry_seat_when_close_stalled_facing_cube() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95)
    _set_scene(world, now_s=1.0, robot=Pose2D(0.20, 0.31, 0.0), cubes=(cube,))
    fsm.step(world, CycleInputs(1.0, 0.05, False))
    assert fsm._approach_pose is not None
    # A close approach has no straight-entry shortcut, so only the stall promotes it.
    fsm._is_standoff_approach = False
    # Hold just outside pos_tolerance_m (0.045 m back), still within SEAT_ENTRY_MAX_AHEAD_M.
    held_pose = Pose2D(
        fsm._approach_pose.x_m - 0.045,
        fsm._approach_pose.y_m,
        fsm._approach_pose.theta_rad,
    )
    _set_scene(world, now_s=1.5, robot=held_pose, cubes=(cube,))
    fsm.step(world, CycleInputs(1.5, 0.05, False))
    _set_scene(world, now_s=4.6, robot=held_pose, cubes=(cube,))
    fsm.step(world, CycleInputs(4.6, 0.05, False))
    _set_scene(world, now_s=7.6, robot=held_pose, cubes=(cube,))
    out_captured = fsm.step(world, CycleInputs(7.6, 0.05, False))

    assert out_captured.state == PlannerState.PUSH
    assert out_captured.plan.target_cube_id == 5
    assert out_captured.cmd.vx_mps > 0.0


def test_should_retain_target_cube_after_single_line_escape_when_committed() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(5, CubeColor.YELLOW, 0.50, 0.16, 0.95)
    _set_scene(world, now_s=1.0, robot=Pose2D(0.35, 0.25, 0.0), cubes=(cube,))
    fsm.step(world, CycleInputs(1.0, 0.05, False))
    assert fsm._approach_pose is not None
    committed_pose = Pose2D(fsm._approach_pose.x_m, fsm._approach_pose.y_m, 0.0)
    _set_scene(world, now_s=1.5, robot=committed_pose, cubes=(cube,))
    fsm.step(world, CycleInputs(1.5, 0.05, False))
    # Brief black-line graze while committed/carrying -> escape, then retain cube #5.
    _set_scene(world, now_s=1.6, robot=committed_pose, cubes=(cube,))
    fsm.step(world, CycleInputs(1.6, 0.05, line_detected=True))
    t_back = 1.6 + DEFAULT_LINE_STOP_S + 0.05
    t_turn = t_back + DEFAULT_LINE_BACKUP_S + 0.05
    t_done = t_turn + DEFAULT_LINE_TURN_S + 0.05
    _set_scene(world, now_s=t_back, robot=committed_pose, cubes=(cube,))
    fsm.step(world, CycleInputs(t_back, 0.05, line_detected=False))
    _set_scene(world, now_s=t_turn, robot=committed_pose, cubes=(cube,))
    fsm.step(world, CycleInputs(t_turn, 0.05, line_detected=False))
    _set_scene(world, now_s=t_done, robot=committed_pose, cubes=(cube,))
    out_done = fsm.step(world, CycleInputs(t_done, 0.05, line_detected=False))

    assert out_done.state == PlannerState.GO_TO_APPROACH
    assert out_done.plan.target_cube_id == 5


def test_should_exclude_target_after_repeated_line_escapes_on_same_cube() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(5, CubeColor.YELLOW, 0.50, 0.16, 0.95)
    committed_pose = Pose2D(0.38, 0.16, 0.0)
    fsm.state = PlannerState.PUSH
    fsm.target_cube_id = 5
    fsm._last_cube_xy = (0.50, 0.16)
    t_now = 1.0
    for _ in range(2):
        _set_scene(world, now_s=t_now, robot=committed_pose, cubes=(cube,))
        fsm.step(world, CycleInputs(t_now, 0.05, line_detected=True))
        t_back = t_now + DEFAULT_LINE_STOP_S + 0.05
        t_turn = t_back + DEFAULT_LINE_BACKUP_S + 0.05
        t_done = t_turn + DEFAULT_LINE_TURN_S + 0.05
        _set_scene(world, now_s=t_back, robot=committed_pose, cubes=(cube,))
        fsm.step(world, CycleInputs(t_back, 0.05, line_detected=False))
        _set_scene(world, now_s=t_turn, robot=committed_pose, cubes=(cube,))
        fsm.step(world, CycleInputs(t_turn, 0.05, line_detected=False))
        _set_scene(world, now_s=t_done, robot=committed_pose, cubes=(cube,))
        out_done = fsm.step(world, CycleInputs(t_done, 0.05, line_detected=False))
        fsm.state = PlannerState.PUSH
        t_now = t_done + 0.1

    assert out_done.plan.target_cube_id == 0
    assert fsm.last_target_release_reason == "line_escape_limit"


def test_should_retain_target_after_single_pose_recovery_settle() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(5, CubeColor.YELLOW, 0.50, 0.31, 0.95)
    _set_scene(world, now_s=1.0, robot=Pose2D(0.24, 0.31, 0.0), cubes=(cube,))
    fsm.step(world, CycleInputs(1.0, 0.05, False))
    _set_scene(world, now_s=1.1, robot=Pose2D(0.32, 0.31, 0.0), cubes=(cube,))
    fsm.step(world, CycleInputs(1.1, 0.05, False))
    # Lose pose briefly -> blind return -> reacquire away from anchor -> settle at anchor.
    _set_scene(world, now_s=1.2, robot=None, cubes=(cube,))
    fsm.step(world, CycleInputs(1.2, 0.05, False))
    _set_scene(world, now_s=1.6, robot=None, cubes=(cube,))
    fsm.step(world, CycleInputs(1.6, 0.05, False))
    _set_scene(world, now_s=1.7, robot=Pose2D(0.16, 0.31, 0.0), cubes=(cube,))
    fsm.step(world, CycleInputs(1.7, 0.05, False))
    _set_scene(world, now_s=2.0, robot=Pose2D(0.16, 0.31, 0.0), cubes=(cube,))
    out_settle = fsm.step(world, CycleInputs(2.0, 0.05, False))
    assert fsm.pose_recovery_anchor_xy is not None
    anchor_pose = Pose2D(fsm.pose_recovery_anchor_xy[0], fsm.pose_recovery_anchor_xy[1], 0.0)
    _set_scene(world, now_s=2.4, robot=anchor_pose, cubes=(cube,))
    out_settled = fsm.step(world, CycleInputs(2.4, 0.05, False))

    assert out_settle.state == PlannerState.RECOVER
    assert out_settled.state == PlannerState.GO_TO_APPROACH
    assert out_settled.plan.target_cube_id == 5


def test_should_recenter_laterally_when_in_deliver_past_no_turn_x() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm.state = PlannerState.DELIVER
    fsm.target_cube_id = 7
    fsm._delivery_slot = (1.205, 0.355)
    fsm._last_cube_xy = (1.12, 0.41)
    _set_scene(
        world,
        now_s=2.0,
        robot=Pose2D(1.06, 0.41, 0.0),
        cubes=(CubeObservation(7, CubeColor.BLUE, 1.12, 0.41, 0.95),),
        in_zone=True,
    )

    out = fsm.step(
        world,
        CycleInputs(
            now_s=2.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            zone_ready=True,
            delivery_slot_xy=(1.205, 0.355),
        ),
    )

    assert out.state == PlannerState.DELIVER
    assert out.cmd.vy_mps < 0.0
    assert abs(out.cmd.wz_radps) == 0.0


@pytest.mark.parametrize(
    ("robot_name", "peer_name", "color"),
    [
        (RobotName.FERB.value, RobotName.PHINEAS.value, CubeColor.YELLOW),
        (RobotName.PHINEAS.value, RobotName.FERB.value, CubeColor.BLUE),
    ],
)
def test_should_push_cube_past_commit_x_when_slot_is_deep_for_both_robots(
    robot_name: str,
    peer_name: str,
    color: CubeColor,
) -> None:
    cfg = default_state_machine_config(robot_name)
    arena = ArenaMapConfig(
        border_stop_m=MEASURED_BORDER_STOP_M,
        geometry=measured_geometry_for(robot_name),
    )
    cfg = replace(
        cfg,
        mission=replace(
            cfg.mission,
            planner=replace(cfg.mission.planner, arena=arena),
        ),
        default_delivery_slot=(1.245, 0.355),
    )
    world = WorldModel(WorldModelConfig(robot_name=robot_name, peer_name=peer_name))
    fsm = CollectorStateMachine(cfg)
    fsm.state = PlannerState.DELIVER
    fsm.target_cube_id = 9
    fsm._delivery_slot = (1.245, 0.355)
    fsm._last_cube_xy = (1.21, 0.355)
    x_mid = 1.21 - arena.geometry.contact_x_m
    x_done = 1.25 - arena.geometry.contact_x_m
    world.update_world(
        WorldSnapshot(
            2.0,
            (CubeObservation(9, color, 1.21, 0.355, 0.95),),
            (RobotObservation(robot_name, x_mid, 0.355, 0.0, 0.95),),
        )
    )
    world.update_sensors(
        VirtualSensorsSnapshot(
            received_at_s=2.0,
            robot_distance_m=-1.0,
            robots_in_zone=(robot_name,),
            per_robot={robot_name: RobotSensors(robot_name, 0, -1.0, ())},
        )
    )

    out_mid = fsm.step(
        world,
        CycleInputs(
            now_s=2.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            zone_ready=True,
            delivery_slot_xy=(1.245, 0.355),
        ),
    )
    world.update_world(
        WorldSnapshot(
            2.1,
            (CubeObservation(9, color, ZONE_GREEN_LINE_X_M + 0.06, 0.355, 0.95),),
            (RobotObservation(robot_name, x_done, 0.355, 0.0, 0.95),),
        )
    )
    world.update_sensors(
        VirtualSensorsSnapshot(
            received_at_s=2.1,
            robot_distance_m=-1.0,
            robots_in_zone=(robot_name,),
            per_robot={robot_name: RobotSensors(robot_name, 0, -1.0, ())},
        )
    )
    out_done = fsm.step(
        world,
        CycleInputs(
            now_s=2.1,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            zone_ready=True,
            delivery_slot_xy=(1.245, 0.355),
        ),
    )

    assert out_mid.state == PlannerState.DELIVER
    assert out_mid.cmd.vx_mps > 0.0
    assert out_done.state == PlannerState.LEAVE


def test_should_complete_recover_backup_when_reversing_from_delivery_doorway() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.RECOVER
    fsm.target_cube_id = 4
    fsm._recover_start_xy = (1.13, 0.355)
    fsm._recover_started_s = 1.0
    _set_scene(world, now_s=1.1, robot=Pose2D(1.11, 0.355, 0.0), cubes=())

    out = fsm.step(world, CycleInputs(now_s=1.1, dt_s=0.05, line_detected=False))

    assert out.state == PlannerState.RECOVER
    assert out.cmd.vx_mps < 0.0


def test_should_enter_deliver_cleanly_when_cube_starts_inside_doorway_margin() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.PUSH
    fsm.target_cube_id = 12
    fsm._last_cube_xy = (1.12, 0.355)
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.95, 0.355, 0.0),
        cubes=(CubeObservation(12, CubeColor.YELLOW, 1.12, 0.355, 0.95),),
    )

    out_req = fsm.step(
        world,
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=False,
            zone_ready=False,
            delivery_slot_xy=(1.205, 0.355),
        ),
    )
    _set_scene(
        world,
        now_s=1.05,
        robot=Pose2D(0.95, 0.355, 0.0),
        cubes=(CubeObservation(12, CubeColor.YELLOW, 1.12, 0.355, 0.95),),
    )
    out_deliver = fsm.step(
        world,
        CycleInputs(
            now_s=1.05,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            zone_ready=True,
            delivery_slot_xy=(1.205, 0.355),
        ),
    )

    assert out_req.state == PlannerState.REQUEST_ZONE
    assert out_deliver.state == PlannerState.DELIVER
    assert out_deliver.cmd.vx_mps > 0.0


def test_should_complete_deliver_when_cube_is_occluded_in_committed_push() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.DELIVER
    fsm.target_cube_id = 15
    fsm._deliver_saw_cube_in_scoop = True
    fsm._last_cube_xy = (1.07, 0.355)
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(0.98, 0.355, 0.0),
        cubes=(CubeObservation(15, CubeColor.YELLOW, 1.07, 0.355, 0.95),),
    )

    out_commit = fsm.step(
        world,
        CycleInputs(1.0, 0.05, False, zone_granted=True, zone_ready=True),
    )
    assert fsm.deliver_phase.value == "committed_push"
    assert out_commit.state == PlannerState.DELIVER

    # Occlude cube completely for 3.0 s (> DEFAULT_DELIVER_OCCLUSION_TIMEOUT_S) while advancing.
    _set_scene(world, now_s=2.0, robot=Pose2D(1.06, 0.355, 0.0), cubes=())
    out_mid = fsm.step(world, CycleInputs(2.0, 0.05, False, zone_granted=True, zone_ready=True))
    _set_scene(world, now_s=4.0, robot=Pose2D(1.09, 0.355, 0.0), cubes=())
    out_push = fsm.step(world, CycleInputs(4.0, 0.05, False, zone_granted=True, zone_ready=True))
    _set_scene(world, now_s=4.5, robot=Pose2D(1.13, 0.355, 0.0), cubes=())
    out_leave = fsm.step(world, CycleInputs(4.5, 0.05, False, zone_granted=True, zone_ready=True))

    assert out_mid.state == PlannerState.DELIVER
    assert out_push.state == PlannerState.DELIVER
    assert out_push.cmd.vx_mps > 0.0
    assert out_push.want_zone is True
    assert out_leave.state == PlannerState.LEAVE


def test_should_exit_committed_push_to_leave_when_robot_stalls_during_blind_commit() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.DELIVER
    fsm.target_cube_id = 16
    fsm._deliver_saw_cube_in_scoop = True
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(1.00, 0.355, 0.0),
        cubes=(CubeObservation(16, CubeColor.YELLOW, 1.09, 0.355, 0.95),),
    )
    fsm.step(world, CycleInputs(1.0, 0.05, False, zone_granted=True, zone_ready=True))

    _set_scene(world, now_s=1.5, robot=Pose2D(1.00, 0.355, 0.0), cubes=())
    out_wait = fsm.step(world, CycleInputs(1.5, 0.05, False, zone_granted=True, zone_ready=True))
    _set_scene(world, now_s=6.6, robot=Pose2D(1.00, 0.355, 0.0), cubes=())
    out_stall = fsm.step(world, CycleInputs(6.6, 0.05, False, zone_granted=True, zone_ready=True))

    assert out_wait.state == PlannerState.DELIVER
    assert out_stall.state == PlannerState.LEAVE


def test_should_push_briefly_and_keep_zone_when_own_pose_drops_in_committed_push() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.DELIVER
    fsm.target_cube_id = 17
    fsm._deliver_saw_cube_in_scoop = True
    pose = Pose2D(1.10, 0.355, 0.0)
    _set_scene(
        world,
        now_s=1.0,
        robot=pose,
        cubes=(CubeObservation(17, CubeColor.YELLOW, 1.19, 0.355, 0.95),),
    )
    fsm.record_pose(pose, 1.0)
    fsm.step(world, CycleInputs(1.0, 0.05, False, zone_granted=True, zone_ready=True))

    _set_scene(world, now_s=1.2, robot=None, cubes=())
    out_blind = fsm.step(world, CycleInputs(1.2, 0.05, False, zone_granted=True, zone_ready=True))
    _set_scene(world, now_s=2.5, robot=None, cubes=())
    out_stop = fsm.step(world, CycleInputs(2.5, 0.05, False, zone_granted=True, zone_ready=True))

    assert out_blind.state == PlannerState.DELIVER
    assert out_blind.cmd.vx_mps > 0.0
    assert out_blind.want_zone is True
    assert out_stop.state == PlannerState.STOPPED
    assert out_stop.release_zone is True


def test_should_transition_to_request_zone_when_aligned_and_occluded_near_prezone() -> None:
    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.PUSH
    fsm.target_cube_id = 1070
    pre_x, pre_y = fsm._cfg.mission.pre_zone_xy
    fsm._last_cube_xy = (pre_x - 0.05, pre_y)
    _set_scene(world, now_s=1.0, robot=Pose2D(pre_x - 0.16, pre_y, 0.0), cubes=())

    out = fsm.step(world, CycleInputs(1.0, 0.05, False))

    assert out.state == PlannerState.REQUEST_ZONE
    assert out.want_zone is True


def test_should_not_confirm_delivery_on_robot_max_x_when_cube_visible_short_of_green_line() -> None:
    from fleet_v4_core.constants import DeliverPhase

    world = _make_world()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm.state = PlannerState.DELIVER
    fsm._deliver_phase = DeliverPhase.COMMITTED_PUSH
    fsm.target_cube_id = 1150
    fsm._deliver_saw_cube_in_scoop = True
    fsm._last_cube_xy = (1.037, 0.355)
    _set_scene(
        world,
        now_s=1.0,
        robot=Pose2D(1.15, 0.355, 0.0),
        cubes=(CubeObservation(1150, CubeColor.YELLOW, 1.037, 0.355, 0.95),),
    )

    out = fsm.step(world, CycleInputs(1.0, 0.05, False, zone_granted=True, zone_ready=True))

    assert out.state == PlannerState.LEAVE
    assert fsm._deliver_cube_confirmed is False
