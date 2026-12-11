"""Unit tests for the unified autonomous CollectorStateMachine."""

from dataclasses import replace

import pytest
from fleet_core.constants import (
    CubeColor,
    DeliverPhase,
    PlannerState,
    PushMode,
    RobotName,
    VirtualSensorEvent,
)
from fleet_core.navigation import PushPlan, distance_point_to_segment
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    compute_line_escape_cmd,
    default_state_machine_config,
)
from fleet_core.types import (
    ZERO_VELOCITY_CMD,
    CubeObservation,
    PlanSnapshot,
    Pose2D,
    RobotObservation,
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
        cubes=(CubeObservation(7, CubeColor.BLUE, 1.22, 0.355, 0.95),),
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
        cubes=(CubeObservation(7, CubeColor.BLUE, 1.22, 0.355, 0.95),),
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

    # Refresh the observed contact: stale geometry must not authorize motion.
    _update_scene(
        model,
        now_s=2.1,
        robot_pose=Pose2D(0.77, 0.35, -0.95),
        cubes=(cube_at_pre_zone,),
        robot_name=RobotName.FERB.value,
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

    # Centered delivery now performs explicit rotation and staged pushing; do not
    # teleport to the old diagonal slot approach and assume staging is complete.
    assert out_req.state == PlannerState.REQUEST_ZONE
    assert out_backoff.state == PlannerState.DELIVER
    assert phase_backoff == DeliverPhase.ALIGN_BACKOFF
    assert out_backoff.want_zone is True
    assert out_backoff.cmd.vx_mps < 0.0
    assert out_backoff.cmd.wz_radps == pytest.approx(0.0)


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
        robot_pose=Pose2D(0.73, 0.355, 0.0),
        cubes=(CubeObservation(10, CubeColor.BLUE, 0.85, 0.355, 0.95),),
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
    _update_scene(
        model,
        now_s=1.6,
        robot_pose=Pose2D(0.73, 0.355, 0.0),
        cubes=(CubeObservation(10, CubeColor.BLUE, 0.85, 0.355, 0.95),),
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
        cubes=(CubeObservation(10, CubeColor.BLUE, 1.22, 0.355, 0.95),),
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
        robot_pose=Pose2D(0.73, 0.355, 0.0),
        cubes=(CubeObservation(11, CubeColor.BLUE, 0.85, 0.355, 0.95),),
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
        robot_pose=Pose2D(0.80, 0.355, 0.0),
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
        robot_pose=Pose2D(0.80, 0.355, 0.0),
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
        robot_pose=Pose2D(0.80, 0.355, 0.0),
        cubes=(CubeObservation(11, CubeColor.BLUE, 0.92, 0.355, 0.95),),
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
        robot_pose=Pose2D(0.82, 0.355, 0.0),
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
        robot_pose=Pose2D(0.82, 0.355, 0.0),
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


def test_should_reset_only_motion_history_after_stop():
    fsm = CollectorStateMachine(default_state_machine_config("ferb"))
    fsm._state = PlannerState.PUSH
    fsm._target_cube_id = 17
    fsm._last_cmd = VelocityCmd(0.2, 0.0, 0.0)
    fsm._controller._last_cmd = fsm._last_cmd
    fsm.reset_motion()
    assert fsm._last_cmd == ZERO_VELOCITY_CMD
    assert fsm._controller._last_cmd == ZERO_VELOCITY_CMD
    assert fsm.state == PlannerState.PUSH
    assert fsm.target_cube_id == 17


@pytest.mark.parametrize(
    "state", [PlannerState.DELIVER, PlannerState.LEAVE, PlannerState.RECOVER, PlannerState.PUSH]
)
def test_should_honor_traffic_stop_without_losing_critical_mission_phase(state) -> None:
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._state = state
    output = fsm._handle_traffic_interrupt(
        Pose2D(0.8, 0.35, 0.0),
        CycleInputs(1.0, 0.05, False, traffic_must_wait=True),
    )
    assert output is not None
    assert output.cmd == ZERO_VELOCITY_CMD
    assert output.state == state


def test_should_apply_validated_escape_while_retaining_delivery_phase() -> None:
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._state = PlannerState.DELIVER
    cmd = VelocityCmd(0.0, -0.1, 0.0)
    output = fsm._handle_traffic_interrupt(
        Pose2D(0.8, 0.35, 0.0),
        CycleInputs(1.0, 0.05, False, traffic_evasion_cmd=cmd),
    )
    assert output is not None
    assert output.cmd == cmd
    assert output.state == PlannerState.DELIVER


def test_should_reject_traffic_escape_when_chassis_crosses_notch_wall() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(1.0582537, 0.286498, 0.2625),
        cubes=(),
    )
    output = fsm.step(
        model,
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=False,
            traffic_evasion_cmd=VelocityCmd(0.12, 0.0, 0.0),
        ),
    )
    assert output.cmd == ZERO_VELOCITY_CMD


@pytest.mark.parametrize("phase", [PlannerState.DELIVER, PlannerState.LEAVE, PlannerState.RECOVER])
@pytest.mark.parametrize("wait", [True, False])
def test_should_preserve_held_zone_during_collision_interrupt(phase, wait):
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._state = phase
    _update_scene(model, now_s=1.0, robot_pose=Pose2D(0.8, 0.35, 0), cubes=())
    output = fsm.step(
        model,
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            traffic_must_wait=wait,
            traffic_evasion_cmd=None if wait else VelocityCmd(-0.05, 0, 0),
        ),
    )
    assert output.want_zone is True
    assert output.release_zone is False
    assert output.delivered_color is None


def test_should_plan_transit_when_peer_is_physically_clear_at_initial_spacing() -> None:
    model = _make_world_model()
    own = Pose2D(0.22, 0.5, 0.0)
    model.update_world(
        WorldSnapshot(
            1.0,
            (),
            (
                RobotObservation("phineas", 0.22, 0.5, 0.0, 1.0),
                RobotObservation("ferb", 0.22, 0.2, 0.0, 1.0),
            ),
        )
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    cmd = fsm._drive_transit(
        own, Pose2D(0.38, 0.48, 0.0), world_model=model, inputs=CycleInputs(1.0, 0.05, False)
    )
    assert cmd != ZERO_VELOCITY_CMD


def test_should_separate_from_peer_alert_envelope_before_transit() -> None:
    model = _make_world_model()
    own = Pose2D(0.22, 0.5, 0.0)
    model.update_world(
        WorldSnapshot(
            1.0,
            (),
            (
                RobotObservation("phineas", 0.22, 0.5, 0.0, 1.0),
                RobotObservation("ferb", 0.22, 0.2, 0.0, 1.0),
            ),
        )
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    cmd = fsm._drive_transit(
        own, Pose2D(0.38, 0.48, 0.0), world_model=model, inputs=CycleInputs(1.0, 0.05, False)
    )
    assert cmd.vy_mps > 0.0


def test_should_retreat_waiting_collector_when_fresh_peer_is_delivering() -> None:
    model = _make_world_model()
    own = Pose2D(0.7, 0.45, 0.0)
    cube = CubeObservation(1, CubeColor.BLUE, 0.81, 0.45, 1.0)
    _update_scene(model, now_s=1.0, robot_pose=own, cubes=(cube,))
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._target_cube_id = 1
    fsm._state = PlannerState.REQUEST_ZONE
    peer_plan = PlanSnapshot("ferb", PlannerState.DELIVER, 2, Pose2D(1.2, 0.355, 0.0), (), 1.0)
    out = fsm._step_request_zone(own, model, CycleInputs(1.0, 0.05, False, peer_plan=peer_plan))
    assert out.cmd.vx_mps < 0.0
    assert out.want_zone is True
    assert fsm.target_cube_id == 1


def test_should_block_incidental_yellow_contact_in_parking_command() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.5, 0.35, 0.0),
        cubes=(CubeObservation(2, CubeColor.YELLOW, 0.61, 0.35, 1.0),),
    )
    fsm._step_unchecked = lambda world, inputs: fsm._make_output(
        cmd=VelocityCmd(0.16, 0.0, 0.0),
        now_s=inputs.now_s,
    )
    output = fsm.step(model, CycleInputs(1.0, 0.05, False))
    assert output.cmd == ZERO_VELOCITY_CMD


def test_should_block_target_cargo_sweep_into_another_cube() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._target_cube_id = 1
    fsm._state = PlannerState.PUSH
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.5, 0.35, 0.0),
        cubes=(
            CubeObservation(1, CubeColor.BLUE, 0.61, 0.35, 1.0),
            CubeObservation(2, CubeColor.YELLOW, 0.638, 0.35, 1.0),
        ),
    )
    fsm._step_unchecked = lambda world, inputs: fsm._make_output(
        cmd=VelocityCmd(0.16, 0.0, 0.0),
        now_s=inputs.now_s,
    )
    output = fsm.step(model, CycleInputs(1.0, 0.05, False))
    assert output.cmd == ZERO_VELOCITY_CMD


def test_should_reject_current_target_identity_when_observed_color_changes() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._target_cube_id = 1
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.5, 0.35, 0.0),
        cubes=(CubeObservation(1, CubeColor.YELLOW, 0.61, 0.35, 1.0),),
    )
    assert fsm._current_cube(model, 1.0) is None


def test_should_not_rotate_or_translate_sideways_while_pushing_without_retention() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._target_cube_id = 1
    fsm._state = PlannerState.PUSH
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.5, 0.35, 0.0),
        cubes=(CubeObservation(1, CubeColor.BLUE, 0.61, 0.36, 1.0),),
    )
    output = fsm._step_push(Pose2D(0.5, 0.35, 0.0), model, CycleInputs(1.0, 0.05, False))
    assert output.cmd.vy_mps == 0.0
    assert output.cmd.wz_radps == 0.0


def test_should_release_before_turning_between_planned_push_stages() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._state = PlannerState.PUSH
    fsm._target_cube_id = 1
    fsm._push_plan = PushPlan(
        PushMode.BORDER_SWEEP, Pose2D(0.36, 0.35, 0.0), ((0.6, 0.35), (0.85, 0.45))
    )
    # Use a nonpenetrating front contact compatible with the v4 scoop model.
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.489, 0.35, 0.0),
        cubes=(CubeObservation(1, CubeColor.BLUE, 0.6, 0.35, 1.0),),
    )
    output = fsm._step_push(Pose2D(0.489, 0.35, 0.0), model, CycleInputs(1.0, 0.05, False))
    assert output.state == PlannerState.RECOVER
    assert fsm._recover_retries == 0
    assert fsm._stage_idx == 0  # Advancement requires observed final ingress.


def test_should_finish_straight_push_when_remaining_cross_track_error_fits_cube() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._target_cube_id = 1
    fsm._state = PlannerState.PUSH
    fsm._push_plan = PushPlan(PushMode.DIRECT, None, ((0.85, 0.25),))
    pose = Pose2D(0.66, 0.218, 0.22625)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=pose,
        cubes=(CubeObservation(1, CubeColor.BLUE, 0.766753, 0.242847, 1.0),),
    )
    output = fsm._step_push(pose, model, CycleInputs(1.0, 0.05, False))
    assert output.state == PlannerState.PUSH
    assert output.cmd.vx_mps > 0.0
    assert output.cmd.vy_mps == output.cmd.wz_radps == 0.0


def test_should_route_around_target_before_approaching_its_opposite_side() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._state = PlannerState.GO_TO_APPROACH
    fsm._target_cube_id = 1
    cube = CubeObservation(1, CubeColor.BLUE, 0.8226, 0.5436, 1.0)
    pose = Pose2D(0.60, 0.54, -2.916)
    goal = Pose2D(0.9599, 0.5709, -2.945)
    _update_scene(model, now_s=1.0, robot_pose=pose, cubes=(cube,))
    fsm._drive_transit(
        pose,
        goal,
        world_model=model,
        inputs=CycleInputs(1.0, 0.05, False),
        alignment_config=fsm._config.controller,
    )
    assert len(fsm._last_path) >= 2
    for start, end in zip(fsm._last_path, fsm._last_path[1:], strict=False):
        assert (
            distance_point_to_segment((cube.x_m, cube.y_m), start, end)
            >= fsm._config.navigation.red_transit_radius_m
        )


def test_should_use_fixed_yaw_ingress_when_circular_standoff_leaves_floor() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._state = PlannerState.GO_TO_APPROACH
    fsm._target_cube_id = 1
    cube = CubeObservation(1, CubeColor.BLUE, 0.8226, 0.54363, 1.0)
    goal = Pose2D(0.956226, 0.585392, -2.838684)
    pose = Pose2D(0.22, 0.54, goal.theta_rad)
    _update_scene(model, now_s=1.0, robot_pose=pose, cubes=(cube,))
    command = fsm._drive_transit(
        pose,
        goal,
        world_model=model,
        inputs=CycleInputs(1.0, 0.05, False),
        alignment_config=fsm._config.controller,
    )
    assert len(fsm._last_path) > 1
    assert command != ZERO_VELOCITY_CMD
    assert command.wz_radps == 0.0


def test_should_block_first_contact_cargo_sweep_toward_peer() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._target_cube_id = 1
    fsm._state = PlannerState.PUSH
    model.update_world(
        WorldSnapshot(
            1.0,
            (CubeObservation(1, CubeColor.BLUE, 0.613, 0.35, 1.0),),
            (
                RobotObservation(RobotName.PHINEAS.value, 0.5, 0.35, 0.0, 1.0),
                RobotObservation(RobotName.FERB.value, 0.765, 0.35, 0.0, 1.0),
            ),
        )
    )
    fsm._step_unchecked = lambda world, inputs: fsm._make_output(
        cmd=VelocityCmd(0.12, 0.0, 0.0),
        now_s=inputs.now_s,
    )
    output = fsm.step(model, CycleInputs(1.0, 0.05, False))
    assert output.cmd == ZERO_VELOCITY_CMD


def test_should_not_advance_multi_push_waypoint_five_centimeters_early() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._state = PlannerState.PUSH
    fsm._target_cube_id = 1
    fsm._push_plan = PushPlan(
        PushMode.BORDER_SWEEP, Pose2D(0.36, 0.35, 0.0), ((0.6, 0.35), (0.85, 0.45))
    )
    pose = Pose2D(0.45, 0.35, 0.0)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=pose,
        cubes=(CubeObservation(1, CubeColor.BLUE, 0.56, 0.35, 1.0),),
    )
    output = fsm._step_push(pose, model, CycleInputs(1.0, 0.05, False))
    assert output.state == PlannerState.PUSH
    assert fsm._stage_idx == 0


def test_should_keep_clear_separating_goal_instead_of_radial_escape_outside_floor() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    model.update_world(
        WorldSnapshot(
            1.0,
            (),
            (
                RobotObservation(RobotName.PHINEAS.value, 0.8, 0.14, 0.0, 1.0),
                RobotObservation(RobotName.FERB.value, 0.8, 0.4, 0.0, 1.0),
            ),
        )
    )
    goal = Pose2D(0.5, 0.12, 0.0)
    command = fsm._drive_transit(
        Pose2D(0.8, 0.14, 0.0), goal, world_model=model, inputs=CycleInputs(1.0, 0.05, False)
    )
    assert command.vx_mps < 0.0
    assert fsm._last_target_pose == goal


def test_should_use_oriented_ingress_when_peer_blocks_only_the_long_standoff() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._state = PlannerState.GO_TO_APPROACH
    fsm._target_cube_id = 1
    target = CubeObservation(1, CubeColor.BLUE, 0.493393, 0.368511, 1.0)
    goal = Pose2D(0.356909, 0.337313, 0.2247)
    pose = Pose2D(0.684615, 0.506887, goal.theta_rad)
    peer_pose = Pose2D(0.1355, 0.1355, 0.0)
    model.update_world(
        WorldSnapshot(
            1.0,
            (target,),
            (
                RobotObservation(RobotName.PHINEAS.value, pose.x_m, pose.y_m, pose.theta_rad, 1.0),
                RobotObservation(RobotName.FERB.value, peer_pose.x_m, peer_pose.y_m, 0.0, 1.0),
            ),
        )
    )
    peer = PlanSnapshot(
        RobotName.FERB.value,
        PlannerState.WAIT,
        0,
        peer_pose,
        ((peer_pose.x_m, peer_pose.y_m),),
        1.0,
    )
    command = fsm._drive_transit(
        pose,
        goal,
        world_model=model,
        inputs=CycleInputs(1.0, 0.05, False, peer_plan=peer),
        alignment_config=fsm._config.controller,
    )
    assert len(fsm._last_path) > 1
    assert fsm._last_target_pose == goal
    assert command != ZERO_VELOCITY_CMD


def test_should_not_force_target_radial_exit_into_stationary_peer_reservation() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._state = PlannerState.GO_TO_APPROACH
    fsm._target_cube_id = 1
    target = CubeObservation(1, CubeColor.BLUE, 0.493393, 0.368511, 1.0)
    pose = Pose2D(0.425409, 0.212479, 0.201922)
    goal = Pose2D(0.356909, 0.337313, 0.2247)
    peer_pose = Pose2D(0.142732, 0.137608, 0.0)
    model.update_world(
        WorldSnapshot(
            1.0,
            (target,),
            (
                RobotObservation(RobotName.PHINEAS.value, pose.x_m, pose.y_m, pose.theta_rad, 1.0),
                RobotObservation(RobotName.FERB.value, peer_pose.x_m, peer_pose.y_m, 0.0, 1.0),
            ),
        )
    )
    peer = PlanSnapshot(
        RobotName.FERB.value,
        PlannerState.WAIT,
        0,
        peer_pose,
        ((peer_pose.x_m, peer_pose.y_m),),
        1.0,
    )
    command = fsm._drive_transit(
        pose,
        goal,
        world_model=model,
        inputs=CycleInputs(1.0, 0.05, False, peer_plan=peer),
        alignment_config=fsm._config.controller,
    )
    assert command != ZERO_VELOCITY_CMD
    assert fsm._last_target_pose == goal


def test_should_finish_yaw_alignment_when_deadband_pose_cannot_reach_safe_stance() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._state = PlannerState.GO_TO_APPROACH
    fsm._target_cube_id = 1
    cube = CubeObservation(1, CubeColor.BLUE, 0.8172094517, 0.5363033708, 1.0)
    goal = Pose2D(0.9465525863, 0.5898790514, -2.7488935719)
    pose = Pose2D(0.22, 0.54, -2.6825292319)
    _update_scene(model, now_s=1.0, robot_pose=pose, cubes=(cube,))
    command = fsm._drive_transit(
        pose, goal, world_model=model, inputs=CycleInputs(1.0, 0.05, False)
    )
    assert command.wz_radps < 0.0
    assert command.vx_mps == command.vy_mps == 0.0


def test_should_veto_geometric_alignment_when_rotation_sweeps_outside_floor() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    _update_scene(model, now_s=1.0, robot_pose=Pose2D(0.5, 0.618, 0.0), cubes=())
    fsm._step_unchecked = lambda world, inputs: fsm._make_output(
        cmd=VelocityCmd(0.0, 0.0, 0.9), now_s=inputs.now_s
    )
    output = fsm.step(model, CycleInputs(1.0, 0.05, False))
    assert output.cmd == ZERO_VELOCITY_CMD


def test_should_use_oriented_target_geometry_when_circle_blocks_reacquisition() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._state = PlannerState.GO_TO_APPROACH
    fsm._target_cube_id = 2
    target = CubeObservation(2, CubeColor.BLUE, 0.6879210685, 0.4921541364, 1.0)
    pose = Pose2D(0.9109277023, 0.5714851593, -0.254446736)
    goal = Pose2D(0.552424, 0.527395, pose.theta_rad)
    cubes = (
        target,
        CubeObservation(3, CubeColor.YELLOW, 0.4198395777, 0.1612608897, 1.0),
        CubeObservation(4, CubeColor.YELLOW, 0.8212112183, 0.162072776, 1.0),
        CubeObservation(5, CubeColor.RED, 0.06, 0.35, 1.0),
    )
    _update_scene(model, now_s=1.0, robot_pose=pose, cubes=cubes)
    command = fsm._drive_transit(
        pose, goal, world_model=model, inputs=CycleInputs(1.0, 0.05, False)
    )
    assert command != ZERO_VELOCITY_CMD
    assert len(fsm._last_path) > 1
    assert command.wz_radps == 0.0


def test_should_preserve_requested_arrival_reserve_for_observed_stage() -> None:
    model = _make_world_model(robot_name="ferb", peer_name="phineas")
    config = default_state_machine_config("ferb")
    fsm = CollectorStateMachine(
        replace(config, navigation=replace(config.navigation, stage_arrival_reserve_m=0.0125))
    )
    fsm._state = PlannerState.PUSH
    fsm._target_cube_id = 4
    fsm._push_plan = PushPlan(
        PushMode.BORDER_SWEEP, None, ((0.685, 0.21), (0.56, 0.31), (0.85, 0.25))
    )
    fsm._stage_idx = 1
    cube = CubeObservation(4, CubeColor.YELLOW, 0.5661154267, 0.3035519946, 1.0)
    pose = Pose2D(0.66, 0.23, 2.46685)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=pose,
        robot_name="ferb",
        cubes=(
            cube,
            CubeObservation(3, CubeColor.YELLOW, 0.4198395777, 0.1612608897, 1.0),
            CubeObservation(5, CubeColor.RED, 0.06, 0.35, 1.0),
        ),
    )
    output = fsm._step_push(pose, model, CycleInputs(1.0, 0.05, False))
    assert output.cmd == ZERO_VELOCITY_CMD
    assert fsm._stage_idx == 1
    assert fsm.stage_block_reason == "observed_stage_replan_unreachable"
    repeated = fsm._step_push(pose, model, CycleInputs(1.0, 0.05, False))
    assert repeated.cmd == ZERO_VELOCITY_CMD
    assert fsm._stage_replan_attempts == 1


def test_should_replace_invalid_observed_next_stance_with_feasible_remaining_chain() -> None:
    model = _make_world_model()
    fsm = CollectorStateMachine(default_state_machine_config("phineas"))
    fsm._push_plan = PushPlan(PushMode.TWO_STAGE, None, ((0.6, 0.35), (0.85, 0.35)))
    cube = CubeObservation(1, CubeColor.BLUE, 0.6, 0.35, 1.0)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=Pose2D(0.6, 0.22, 1.57),
        cubes=(
            cube,
            CubeObservation(2, CubeColor.RED, 0.4, 0.35, 1.0),
        ),
    )
    assert fsm._advance_observed_stage(cube, model, 1.0)
    assert fsm._stage_idx == 0
    assert fsm._stage_replan_attempts == 1
    assert fsm.stage_block_reason is None
    assert fsm._push_plan.waypoints[0] != (0.85, 0.35)
    assert fsm._push_plan.waypoints[-1] == (0.85, 0.35)


def test_should_leave_wait_when_traffic_wait_exceeds_cap() -> None:
    model = _make_world_model(robot_name=RobotName.FERB.value, peer_name=RobotName.PHINEAS.value)
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(10, CubeColor.YELLOW, 0.70, 0.35, 0.95)
    pose = Pose2D(0.30, 0.35, 0.0)
    fsm._state = PlannerState.GO_TO_APPROACH
    fsm._target_cube_id = cube.cube_id

    _update_scene(model, now_s=1.0, robot_pose=pose, cubes=(cube,), robot_name=RobotName.FERB.value)
    out_wait = fsm.step(
        model,
        CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False, traffic_must_wait=True),
    )

    _update_scene(model, now_s=5.1, robot_pose=pose, cubes=(cube,), robot_name=RobotName.FERB.value)
    out_cap = fsm.step(
        model,
        CycleInputs(now_s=5.1, dt_s=0.05, line_detected=False, traffic_must_wait=True),
    )

    assert out_wait.state == PlannerState.WAIT
    assert out_wait.cmd == ZERO_VELOCITY_CMD
    assert out_cap.state == PlannerState.GO_TO_APPROACH


def test_should_ignore_must_wait_when_in_cooldown() -> None:
    model = _make_world_model(robot_name=RobotName.FERB.value, peer_name=RobotName.PHINEAS.value)
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    cube = CubeObservation(10, CubeColor.YELLOW, 0.70, 0.35, 0.95)
    pose = Pose2D(0.30, 0.35, 0.0)
    fsm._state = PlannerState.GO_TO_APPROACH
    fsm._target_cube_id = cube.cube_id

    _update_scene(model, now_s=1.0, robot_pose=pose, cubes=(cube,), robot_name=RobotName.FERB.value)
    fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False, traffic_must_wait=True))

    _update_scene(model, now_s=5.1, robot_pose=pose, cubes=(cube,), robot_name=RobotName.FERB.value)
    fsm.step(model, CycleInputs(now_s=5.1, dt_s=0.05, line_detected=False, traffic_must_wait=True))

    _update_scene(model, now_s=6.0, robot_pose=pose, cubes=(cube,), robot_name=RobotName.FERB.value)
    out_cooldown = fsm.step(
        model,
        CycleInputs(now_s=6.0, dt_s=0.05, line_detected=False, traffic_must_wait=True),
    )

    assert out_cooldown.state != PlannerState.WAIT


def test_should_align_in_request_zone_before_setting_want_zone() -> None:
    model = _make_world_model(robot_name=RobotName.FERB.value, peer_name=RobotName.PHINEAS.value)
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    slot_xy = (1.205, 0.355)
    cube = CubeObservation(20, CubeColor.YELLOW, 0.85, 0.355, 0.95)
    fsm._state = PlannerState.REQUEST_ZONE
    fsm._target_cube_id = cube.cube_id

    # Heading ~40 deg off horizontal slot heading, cube inside scoop.
    misaligned_pose = Pose2D(0.75, 0.27, 0.70)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=misaligned_pose,
        cubes=(cube,),
        robot_name=RobotName.FERB.value,
    )
    out_misaligned = fsm.step(
        model,
        CycleInputs(
            now_s=1.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=False,
            delivery_slot_xy=slot_xy,
        ),
    )

    # Heading ~5 deg off slot heading: aligned, should request zone.
    aligned_pose = Pose2D(0.73, 0.345, 0.08)
    _update_scene(
        model,
        now_s=1.1,
        robot_pose=aligned_pose,
        cubes=(cube,),
        robot_name=RobotName.FERB.value,
    )
    out_aligned = fsm.step(
        model,
        CycleInputs(
            now_s=1.1,
            dt_s=0.05,
            line_detected=False,
            zone_granted=False,
            delivery_slot_xy=slot_xy,
        ),
    )

    assert out_misaligned.state == PlannerState.REQUEST_ZONE
    assert out_misaligned.want_zone is False
    assert out_misaligned.cmd.vx_mps < 0.0
    assert out_misaligned.cmd.wz_radps == 0.0
    assert out_aligned.state == PlannerState.REQUEST_ZONE
    assert out_aligned.want_zone is True


def test_should_release_zone_when_delivery_aborts() -> None:
    model = _make_world_model(robot_name=RobotName.PHINEAS.value, peer_name=RobotName.FERB.value)
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    cube = CubeObservation(30, CubeColor.BLUE, 1.00, 0.355, 0.95)
    pose = Pose2D(0.88, 0.355, 0.0)
    fsm._state = PlannerState.DELIVER
    fsm._deliver_phase = DeliverPhase.STRAIGHT_PUSH
    fsm._target_cube_id = cube.cube_id
    fsm._zone_ownership_observed = True

    # Cube disappeared out of scoop past scoop_lost_timeout_s -> DELIVER aborts to RECOVER.
    _update_scene(model, now_s=1.0, robot_pose=pose, cubes=(), robot_name=RobotName.PHINEAS.value)
    out_missing = fsm.step(
        model,
        CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False, zone_granted=True),
    )

    assert out_missing.state == PlannerState.IDLE
    assert out_missing.release_zone is True

    # Also test scoop-loss abort inside STRAIGHT_PUSH -> RECOVER releases held zone immediately.
    fsm2 = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm2._state = PlannerState.DELIVER
    fsm2._deliver_phase = DeliverPhase.STRAIGHT_PUSH
    fsm2._target_cube_id = cube.cube_id
    fsm2._zone_ownership_observed = True
    lost_cube = CubeObservation(30, CubeColor.BLUE, 0.50, 0.355, 0.95)

    _update_scene(
        model, now_s=1.0, robot_pose=pose, cubes=(lost_cube,), robot_name=RobotName.PHINEAS.value
    )
    fsm2.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False, zone_granted=True))
    _update_scene(
        model, now_s=1.5, robot_pose=pose, cubes=(lost_cube,), robot_name=RobotName.PHINEAS.value
    )
    out_abort = fsm2.step(
        model,
        CycleInputs(now_s=1.5, dt_s=0.05, line_detected=False, zone_granted=True),
    )

    assert out_abort.state == PlannerState.RECOVER
    assert out_abort.release_zone is True
    assert out_abort.want_zone is False


def test_should_keep_driving_to_park_pose_when_leave_sees_zone_active_peer() -> None:
    model = _make_world_model(robot_name=RobotName.FERB.value, peer_name=RobotName.PHINEAS.value)
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    pose = Pose2D(0.85, 0.355, 0.0)
    peer_pose = Pose2D(1.05, 0.58, 0.0)
    fsm._state = PlannerState.LEAVE
    fsm._delivered_ok = True
    fsm._zone_ownership_observed = True

    model.update_world(
        WorldSnapshot(
            received_at_s=2.0,
            cubes=(),
            robots=(
                RobotObservation(RobotName.FERB.value, pose.x_m, pose.y_m, pose.theta_rad, 0.95),
                RobotObservation(
                    RobotName.PHINEAS.value, peer_pose.x_m, peer_pose.y_m, peer_pose.theta_rad, 0.95
                ),
            ),
        )
    )
    model.update_sensors(
        VirtualSensorsSnapshot(
            received_at_s=2.0,
            robot_distance_m=0.14,
            robots_in_zone=(),
            per_robot={
                RobotName.FERB.value: RobotSensors(RobotName.FERB.value, 0, -1.0, ()),
            },
        )
    )
    peer_plan = PlanSnapshot(
        name=RobotName.PHINEAS.value,
        state=PlannerState.REQUEST_ZONE,
        target_cube_id=5,
        target_pose=peer_pose,
        path=(),
        received_at_s=2.0,
    )
    out = fsm.step(
        model,
        CycleInputs(
            now_s=2.0,
            dt_s=0.05,
            line_detected=False,
            zone_granted=True,
            traffic_must_wait=True,
            peer_plan=peer_plan,
        ),
    )

    assert out.state == PlannerState.LEAVE
    assert out.release_zone is True
    assert out.delivered_color == CubeColor.YELLOW
    assert out.cmd != ZERO_VELOCITY_CMD


def test_should_recheck_excluded_cube_when_cube_shifts_or_robot_parks() -> None:
    model = _make_world_model(robot_name=RobotName.FERB.value, peer_name=RobotName.PHINEAS.value)
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    pose = Pose2D(0.30, 0.35, 0.0)
    fsm._excluded_ids.add(99)
    fsm._excluded_cube_positions[99] = (0.60, 0.35)

    # Shifted by 10 cm (> EXCLUDED_CUBE_SHIFT_RECHECK_M): cube 99 is re-admitted in IDLE.
    shifted_cube = CubeObservation(99, CubeColor.YELLOW, 0.70, 0.35, 0.95)
    _update_scene(
        model,
        now_s=1.0,
        robot_pose=pose,
        cubes=(shifted_cube,),
        robot_name=RobotName.FERB.value,
    )
    out_shifted = fsm.step(model, CycleInputs(now_s=1.0, dt_s=0.05, line_detected=False))

    assert 99 not in fsm._excluded_ids
    assert out_shifted.state == PlannerState.GO_TO_APPROACH
    assert fsm.target_cube_id == 99

    # Also test PARKED clearing excluded cubes when no other cube is reachable.
    fsm2 = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm2._state = PlannerState.PARKED
    fsm2._excluded_ids.add(99)
    fsm2._excluded_cube_positions[99] = (0.70, 0.35)
    _update_scene(
        model,
        now_s=2.0,
        robot_pose=pose,
        cubes=(shifted_cube,),
        robot_name=RobotName.FERB.value,
    )
    out_parked = fsm2.step(model, CycleInputs(now_s=2.0, dt_s=0.05, line_detected=False))

    assert 99 not in fsm2._excluded_ids
    assert out_parked.state == PlannerState.GO_TO_APPROACH
