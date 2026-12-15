"""Unit tests for fleet_v4_core.state_machine (single-robot pick & deliver FSM)."""

from fleet_v4_core.constants import (
    CubeColor,
    PlannerState,
    RobotName,
    VirtualSensorEvent,
)
from fleet_v4_core.front_camera import FrontCubeDetection
from fleet_v4_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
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

    # 5) Cube enters delivery notch (x >= 1.165) -> LEAVE (straight reverse)
    _set_scene(
        world,
        now_s=4.0,
        robot=Pose2D(1.06, 0.355, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 1.20, 0.355, 0.95),),
        in_zone=True,
    )
    out_leave = fsm.step(world, CycleInputs(4.0, 0.05, False, zone_granted=True))

    # 6) Robot backs out past leave_clear_x_m -> release_zone=True & IDLE
    _set_scene(
        world,
        now_s=5.0,
        robot=Pose2D(0.88, 0.355, 0.0),
        cubes=(CubeObservation(5, CubeColor.YELLOW, 1.20, 0.355, 0.95),),
        in_zone=False,
        events=(VirtualSensorEvent.LEFT_ZONE.value,),
    )
    out_done = fsm.step(world, CycleInputs(5.0, 0.05, False, zone_granted=True))

    assert out_approach.state == PlannerState.GO_TO_APPROACH
    assert out_push.state == PlannerState.PUSH and out_push.cmd.vx_mps > 0.0
    assert out_req.state == PlannerState.REQUEST_ZONE and out_req.want_zone is True
    assert out_deliver.state == PlannerState.DELIVER and out_deliver.want_zone is True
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
    assert out_turn.allow_line_escape is True and out_turn.cmd.wz_radps != 0.0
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
    _set_scene(world, now_s=1.1, robot=Pose2D(1.13, 0.355, 0.0), cubes=())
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
