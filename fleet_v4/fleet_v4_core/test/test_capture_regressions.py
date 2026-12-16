"""Regressions for the capture defects C1-C6 of docs/robot-geometry-phase-1.md."""

import math

from fleet_v4_core.arena_map import select_omni_approach_candidates
from fleet_v4_core.carry_controller import compute_carry_cmd
from fleet_v4_core.constants import (
    CarryPhase,
    CubeColor,
    ObstacleKind,
    ObstacleLevel,
    PlannerState,
    RobotName,
)
from fleet_v4_core.obstacle_guard import ObstacleGuard
from fleet_v4_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    CycleOutput,
    default_state_machine_config,
)
from fleet_v4_core.types import (
    CubeObservation,
    Pose2D,
    RobotObservation,
    RobotObstacles,
    VelocityCmd,
    WorldSnapshot,
)
from fleet_v4_core.world_model import WorldModel, WorldModelConfig

START_S = 10.0
TICK_S = 0.05
CONFIDENCE = 0.95
CUBE_ID = 7
# Poses read from the 2026-12-15 web screenshot with the blue cube resting on Phineas's blade.
SEATED_POSE = Pose2D(0.492, 0.356, -0.08)
SEATED_CUBE_XY = (0.582, 0.353)
PRE_ZONE_XY = (0.85, 0.31)
BORDER_CUBE_XY = (0.50, 0.04)
MAX_REFRESH_S = 3.0


def _make_phineas() -> tuple[CollectorStateMachine, WorldModel]:
    name = RobotName.PHINEAS.value
    fsm = CollectorStateMachine(default_state_machine_config(name))
    world = WorldModel(WorldModelConfig(robot_name=name, peer_name=RobotName.FERB.value))
    return fsm, world


def _step(
    fsm: CollectorStateMachine,
    world: WorldModel,
    *,
    now_s: float,
    robot: Pose2D,
    cube_xy: tuple[float, float],
) -> CycleOutput:
    cube = CubeObservation(CUBE_ID, CubeColor.BLUE, cube_xy[0], cube_xy[1], CONFIDENCE)
    observation = RobotObservation(
        RobotName.PHINEAS.value,
        robot.x_m,
        robot.y_m,
        robot.theta_rad,
        CONFIDENCE,
    )
    world.update_world(WorldSnapshot(now_s, (cube,), (observation,)))
    return fsm.step(world, CycleInputs(now_s, TICK_S, False))


def test_should_push_when_cube_is_already_seated_in_scoop() -> None:
    fsm, world = _make_phineas()

    out = _step(fsm, world, now_s=START_S, robot=SEATED_POSE, cube_xy=SEATED_CUBE_XY)

    assert out.state == PlannerState.PUSH


def test_should_keep_advancing_when_red_cube_is_outside_the_driven_corridor() -> None:
    guard = ObstacleGuard()
    bearing_rad = math.radians(50.0)
    red_dist_m = 0.18
    red_xy = (
        0.40 + red_dist_m * math.cos(bearing_rad),
        0.35 + red_dist_m * math.sin(bearing_rad),
    )
    radar = RobotObstacles(
        RobotName.PHINEAS.value,
        (),
        ObstacleLevel.STOP,
        nearest_kind=ObstacleKind.RED_CUBE.value,
        nearest_dist_m=0.129,
        nearest_bearing_rad=bearing_rad,
    )

    decision = guard.filter(
        VelocityCmd(0.09, 0.0, 0.0),
        now_s=START_S,
        own_pose=Pose2D(0.40, 0.35, 0.0),
        radar=radar,
        red_cubes_xy=(red_xy,),
    )

    assert decision.cmd.vx_mps > 0.0


def test_should_only_offer_approaches_that_can_be_seated_when_cube_is_near_border() -> None:
    candidates = select_omni_approach_candidates(BORDER_CUBE_XY, PRE_ZONE_XY)

    aborted = [
        plan.approach_pose
        for plan in candidates
        if compute_carry_cmd(
            plan.approach_pose,
            BORDER_CUBE_XY,
            PRE_ZONE_XY,
            active_phase=CarryPhase.SEAT,
        ).should_abort
    ]

    assert aborted == []


def test_should_not_turn_when_cube_is_inside_wing_tip_sweep() -> None:
    fsm, world = _make_phineas()
    robot = Pose2D(0.485, 0.35, math.radians(60.0))

    out = _step(fsm, world, now_s=START_S, robot=robot, cube_xy=(0.60, 0.35))

    assert out.cmd.wz_radps == 0.0


def test_should_reconsider_excluded_cube_soon_when_it_moved() -> None:
    fsm, world = _make_phineas()
    robot = Pose2D(0.30, 0.35, 0.0)
    _step(fsm, world, now_s=START_S, robot=robot, cube_xy=(0.60, 0.35))
    fsm._exclude_target(START_S, reason="test")

    out = _step(
        fsm,
        world,
        now_s=START_S + MAX_REFRESH_S,
        robot=robot,
        cube_xy=(0.60, 0.50),
    )

    assert out.plan.target_cube_id == CUBE_ID
