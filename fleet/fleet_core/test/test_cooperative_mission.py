"""Regressions for deterministic cooperative mission admission."""

import math

from fleet_core.constants import (
    CUBE_SIZE_M,
    DEFAULT_PARK_UPPER_XY,
    DEFAULT_POS_DEADBAND_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    CubeColor,
    PlannerState,
    RobotName,
)
from fleet_core.cooperative_holding import select_cooperative_hold
from fleet_core.footprint import is_swept_footprint_inside
from fleet_core.navigation import NavigationConfig
from fleet_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    default_state_machine_config,
)
from fleet_core.types import (
    CubeObservation,
    PlanSnapshot,
    Pose2D,
    RobotObservation,
    VelocityCmd,
    WorldSnapshot,
)
from fleet_core.world_model import WorldModel, WorldModelConfig


def test_should_hold_ferb_before_acquiring_cube_when_phineas_has_fresh_active_plan() -> None:
    world = WorldModel(
        WorldModelConfig(robot_name=RobotName.FERB.value, peer_name=RobotName.PHINEAS.value)
    )
    world.update_world(
        WorldSnapshot(
            1.0,
            (CubeObservation(1, CubeColor.YELLOW, 0.52, 0.22, 1.0),),
            (
                RobotObservation(RobotName.FERB.value, 0.22, 0.2, 0.0, 1.0),
                RobotObservation(RobotName.PHINEAS.value, 0.4, 0.5, 0.0, 1.0),
            ),
        )
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    peer = PlanSnapshot(
        RobotName.PHINEAS.value, PlannerState.GO_TO_APPROACH, 2, Pose2D(0.6, 0.5, 0.0), (), 1.0
    )
    output = fsm.step(world, CycleInputs(1.0, 0.05, False, peer_plan=peer))
    assert output.state == PlannerState.WAIT
    assert fsm.target_cube_id is None


def test_should_keep_ferb_waiting_until_parked_peer_physically_clears_mission_lane() -> None:
    world = WorldModel(
        WorldModelConfig(robot_name=RobotName.FERB.value, peer_name=RobotName.PHINEAS.value)
    )
    world.update_world(
        WorldSnapshot(
            1.0,
            (CubeObservation(1, CubeColor.YELLOW, 0.52, 0.22, 1.0),),
            (
                RobotObservation(RobotName.FERB.value, 0.22, 0.2, 0.0, 1.0),
                RobotObservation(RobotName.PHINEAS.value, 0.92, 0.36, 0.0, 1.0),
            ),
        )
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    peer = PlanSnapshot(
        RobotName.PHINEAS.value, PlannerState.PARKED, None, Pose2D(0.18, 0.52, 0.0), (), 1.0
    )
    output = fsm.step(world, CycleInputs(1.0, 0.05, False, peer_plan=peer))
    assert output.state == PlannerState.WAIT
    assert fsm.target_cube_id is None


def test_should_hold_lower_priority_robot_clear_of_lane_with_rotation_room() -> None:

    world = WorldModel(
        WorldModelConfig(robot_name=RobotName.FERB.value, peer_name=RobotName.PHINEAS.value)
    )
    world.update_world(
        WorldSnapshot(
            1.0,
            (),
            (
                RobotObservation(RobotName.FERB.value, 0.22, 0.2, 0.0, 1.0),
                RobotObservation(RobotName.PHINEAS.value, 0.4, 0.5, 0.0, 1.0),
            ),
        )
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    peer = PlanSnapshot(
        RobotName.PHINEAS.value, PlannerState.GO_TO_APPROACH, 2, Pose2D(0.6, 0.5, 0.0), (), 1.0
    )
    output = fsm.step(world, CycleInputs(1.0, 0.05, False, peer_plan=peer))
    clearance = math.hypot(ROBOT_CHASSIS_LENGTH_M, ROBOT_CHASSIS_WIDTH_M) / 2 + min(
        DEFAULT_POS_DEADBAND_M, CUBE_SIZE_M / 2.0
    )
    assert output.plan.target_pose == Pose2D(clearance, clearance, 0.0)
    assert is_swept_footprint_inside(output.plan.target_pose, VelocityCmd(0.0, 0.0, 1.0), 1.0)


def test_should_not_revoke_mission_when_cleared_peer_briefly_advertises_wait() -> None:
    world = WorldModel(
        WorldModelConfig(robot_name=RobotName.FERB.value, peer_name=RobotName.PHINEAS.value)
    )
    world.update_world(
        WorldSnapshot(
            1.0,
            (CubeObservation(1, CubeColor.YELLOW, 0.52, 0.22, 1.0),),
            (
                RobotObservation(RobotName.FERB.value, 0.22, 0.2, 0.0, 1.0),
                RobotObservation(RobotName.PHINEAS.value, *DEFAULT_PARK_UPPER_XY, 0.0, 1.0),
            ),
        )
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    peer = PlanSnapshot(
        RobotName.PHINEAS.value,
        PlannerState.WAIT,
        0,
        Pose2D(*DEFAULT_PARK_UPPER_XY, 0.0),
        (DEFAULT_PARK_UPPER_XY,),
        1.0,
    )
    output = fsm.step(world, CycleInputs(1.0, 0.05, False, peer_plan=peer))
    assert output.state == PlannerState.GO_TO_APPROACH


def test_should_publish_empty_cooperative_hold_even_when_traffic_interrupts_admission() -> None:
    world = WorldModel(
        WorldModelConfig(robot_name=RobotName.FERB.value, peer_name=RobotName.PHINEAS.value)
    )
    world.update_world(
        WorldSnapshot(
            1.0,
            (),
            (
                RobotObservation(RobotName.FERB.value, 0.153, 0.14, 0.0, 1.0),
                RobotObservation(RobotName.PHINEAS.value, 0.272, 0.454, -2.8, 1.0),
            ),
        )
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm._state = PlannerState.GO_TO_APPROACH
    fsm._target_cube_id = 3
    peer = PlanSnapshot(
        RobotName.PHINEAS.value, PlannerState.GO_TO_APPROACH, 2, Pose2D(0.9, 0.55, -2.8), (), 1.0
    )
    output = fsm.step(world, CycleInputs(1.0, 0.05, False, peer_plan=peer, traffic_must_wait=True))
    assert output.state == PlannerState.WAIT
    assert output.plan.target_cube_id == 0
    assert output.plan.path == ((0.153, 0.14),)


def test_should_leave_center_ingress_clear_with_precision_hold_reserve() -> None:
    world = WorldModel(
        WorldModelConfig(robot_name=RobotName.FERB.value, peer_name=RobotName.PHINEAS.value)
    )
    world.update_world(
        WorldSnapshot(
            1.0,
            (),
            (
                RobotObservation(RobotName.FERB.value, 0.22, 0.2, 0.0, 1.0),
                RobotObservation(RobotName.PHINEAS.value, 0.4, 0.5, 0.0, 1.0),
            ),
        )
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    peer = PlanSnapshot(
        RobotName.PHINEAS.value, PlannerState.GO_TO_APPROACH, 2, Pose2D(0.9, 0.55, 0.0), (), 1.0
    )
    output = fsm.step(world, CycleInputs(1.0, 0.05, False, peer_plan=peer))
    radius = math.hypot(ROBOT_CHASSIS_LENGTH_M, ROBOT_CHASSIS_WIDTH_M) / 2.0
    assert output.plan.target_pose == Pose2D(
        radius + CUBE_SIZE_M / 2.0, radius + CUBE_SIZE_M / 2.0, 0.0
    )
    worst = Pose2D(
        output.plan.target_pose.x_m - CUBE_SIZE_M / 2.0,
        output.plan.target_pose.y_m - CUBE_SIZE_M / 2.0,
        0.0,
    )
    assert is_swept_footprint_inside(worst, VelocityCmd(0.0, 0.0, 1.0), 1.0)


def test_should_relocate_hold_only_when_it_blocks_peer_reacquisition() -> None:
    peer_pose = Pose2D(0.675832, 0.511277, 0.198571)
    peer_goal = Pose2D(0.352992, 0.334922, 0.227533)
    peer_plan = PlanSnapshot(
        RobotName.PHINEAS.value,
        PlannerState.GO_TO_APPROACH,
        2,
        peer_goal,
        ((peer_pose.x_m, peer_pose.y_m),),
        1.0,
    )
    cubes = (
        CubeObservation(1, CubeColor.BLUE, 0.422967, 0.535586, 1.0),
        CubeObservation(2, CubeColor.BLUE, 0.489384, 0.366502, 1.0),
        CubeObservation(4, CubeColor.YELLOW, 0.822859, 0.159067, 1.0),
        CubeObservation(5, CubeColor.RED, 0.06, 0.35, 1.0),
    )
    old = Pose2D(0.135501, 0.135501, 0.0)
    selected = select_cooperative_hold(
        Pose2D(0.142732, 0.137608, 0.0),
        old,
        peer_pose=peer_pose,
        peer_plan=peer_plan,
        cubes=cubes,
        navigation=NavigationConfig(),
        now_s=1.0,
    )
    assert selected.y_m > 0.5
    assert selected.x_m < 0.2
    world = WorldModel(
        WorldModelConfig(robot_name=RobotName.FERB.value, peer_name=RobotName.PHINEAS.value)
    )
    world.update_world(
        WorldSnapshot(
            1.0,
            cubes,
            (
                RobotObservation(RobotName.FERB.value, 0.142732, 0.137608, 0.0, 1.0),
                RobotObservation(
                    RobotName.PHINEAS.value, peer_pose.x_m, peer_pose.y_m, peer_pose.theta_rad, 1.0
                ),
            ),
        )
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    fsm._holding_pose = old
    output = fsm.step(world, CycleInputs(1.0, 0.05, False, peer_plan=peer_plan))
    assert output.plan.target_pose == selected


def test_should_move_completed_phineas_to_courtesy_hold_for_active_ferb() -> None:
    world = WorldModel(
        WorldModelConfig(robot_name=RobotName.PHINEAS.value, peer_name=RobotName.FERB.value)
    )
    world.update_world(
        WorldSnapshot(
            1.0,
            (
                CubeObservation(3, CubeColor.YELLOW, 0.41984, 0.16126, 1.0),
                CubeObservation(4, CubeColor.YELLOW, 0.82121, 0.16207, 1.0),
                CubeObservation(5, CubeColor.RED, 0.06, 0.35, 1.0),
            ),
            (
                RobotObservation(RobotName.PHINEAS.value, 0.20179, 0.51502, 0.0, 1.0),
                RobotObservation(RobotName.FERB.value, 0.14189, 0.13735, 2.73495, 1.0),
            ),
        )
    )
    peer = PlanSnapshot(
        RobotName.FERB.value,
        PlannerState.GO_TO_APPROACH,
        4,
        Pose2D(0.95327, 0.11560, 2.80326),
        ((0.14189, 0.13735),),
        1.0,
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.PHINEAS.value))
    fsm._state = PlannerState.PARKED
    output = fsm.step(world, CycleInputs(1.0, 0.05, False, peer_plan=peer))
    assert output.plan.target_pose.x_m < 0.15
    assert output.plan.target_pose.y_m > 0.55
    assert output.plan.target_cube_id == 0
    finished = PlanSnapshot(
        RobotName.FERB.value, PlannerState.PARKED, 0, Pose2D(0.18, 0.18, 0.0), ((0.18, 0.18),), 1.0
    )
    assert (
        fsm._courtesy_park_pose(
            Pose2D(0.1355, 0.5645, 0.0), world, CycleInputs(1.0, 0.05, False, peer_plan=finished)
        )
        == fsm._config.mission.park_pose
    )
    assert (
        fsm._courtesy_park_pose(
            Pose2D(0.1355, 0.5645, 0.0), world, CycleInputs(2.0, 0.05, False, peer_plan=peer)
        )
        == fsm._config.mission.park_pose
    )


def test_should_admit_ferb_after_completed_peer_reaches_courtesy_hold() -> None:
    world = WorldModel(
        WorldModelConfig(robot_name=RobotName.FERB.value, peer_name=RobotName.PHINEAS.value)
    )
    hold = Pose2D(0.1355, 0.5645, 0.0)
    world.update_world(
        WorldSnapshot(
            1.0,
            (CubeObservation(1, CubeColor.YELLOW, 0.52, 0.22, 1.0),),
            (
                RobotObservation(RobotName.FERB.value, 0.18, 0.18, 0.0, 1.0),
                RobotObservation(RobotName.PHINEAS.value, hold.x_m, hold.y_m, 0.0, 1.0),
            ),
        )
    )
    peer = PlanSnapshot(
        RobotName.PHINEAS.value, PlannerState.PARKED, 0, hold, ((hold.x_m, hold.y_m),), 1.0
    )
    fsm = CollectorStateMachine(default_state_machine_config(RobotName.FERB.value))
    output = fsm.step(world, CycleInputs(1.0, 0.05, False, peer_plan=peer))
    assert output.state != PlannerState.WAIT
    assert output.plan.target_cube_id == 1


def test_should_not_treat_moving_or_target_bearing_peer_as_completed_hold() -> None:
    for peer_target, peer_path, blue_remaining in (
        (9, ((0.1355, 0.5645),), False),
        (0, ((0.1355, 0.5645), (0.5, 0.5)), False),
        (0, ((0.1355, 0.5645),), True),
    ):
        world = WorldModel(WorldModelConfig(robot_name="ferb", peer_name="phineas"))
        cubes = (CubeObservation(1, CubeColor.YELLOW, 0.52, 0.22, 1.0),)
        if blue_remaining:
            cubes += (CubeObservation(9, CubeColor.BLUE, 0.52, 0.48, 1.0),)
        world.update_world(
            WorldSnapshot(
                1.0,
                cubes,
                (
                    RobotObservation("ferb", 0.18, 0.18, 0.0, 1.0),
                    RobotObservation("phineas", 0.1355, 0.5645, 0.0, 1.0),
                ),
            )
        )
        peer = PlanSnapshot(
            "phineas", PlannerState.PARKED, peer_target, Pose2D(0.1355, 0.5645, 0.0), peer_path, 1.0
        )
        fsm = CollectorStateMachine(default_state_machine_config("ferb"))
        output = fsm.step(world, CycleInputs(1.0, 0.05, False, peer_plan=peer))
        assert output.state == PlannerState.WAIT
        assert output.plan.target_cube_id == 0
