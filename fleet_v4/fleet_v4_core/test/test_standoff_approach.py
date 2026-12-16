"""Unit tests for the stand-off approach, straight entry, and exclusion backoff."""

import math

import pytest

from fleet_v4_core.arena_map import (
    is_straight_entry_clear,
    select_omni_approach_candidates,
    turn_clearance_m,
)
from fleet_v4_core.constants import (
    ARENA_HEIGHT_M,
    DEFAULT_EXCLUSION_TTL_S,
    EXCLUSION_BACKOFF_S,
    CarryPhase,
    CubeColor,
    PlannerState,
    RobotName,
)
from fleet_v4_core.state_machine import (
    CollectorStateMachine,
    CycleInputs,
    CycleOutput,
    default_state_machine_config,
)
from fleet_v4_core.types import (
    ArenaMapConfig,
    CubeObservation,
    Point2D,
    Pose2D,
    RobotObservation,
    WorldSnapshot,
)
from fleet_v4_core.world_model import WorldModel, WorldModelConfig

CONFIDENCE = 0.95
CUBE_ID = 5
CUBE_XY = (0.50, 0.35)
PRE_ZONE_XY = (0.85, 0.31)
START_S = 1.0
TICK_S = 0.05


def _make_ferb() -> tuple[CollectorStateMachine, WorldModel]:
    name = RobotName.FERB.value
    fsm = CollectorStateMachine(default_state_machine_config(name))
    return fsm, WorldModel(WorldModelConfig(name, RobotName.PHINEAS.value))


def _step(
    fsm: CollectorStateMachine,
    world: WorldModel,
    *,
    now_s: float,
    robot: Pose2D,
    cube_xy: Point2D = CUBE_XY,
) -> CycleOutput:
    cube = CubeObservation(CUBE_ID, CubeColor.YELLOW, cube_xy[0], cube_xy[1], CONFIDENCE)
    observation = RobotObservation(
        RobotName.FERB.value,
        robot.x_m,
        robot.y_m,
        robot.theta_rad,
        CONFIDENCE,
    )
    world.update_world(WorldSnapshot(now_s, (cube,), (observation,)))
    return fsm.step(world, CycleInputs(now_s, TICK_S, False))


def test_should_leave_room_to_turn_when_arena_is_open() -> None:
    best = select_omni_approach_candidates(CUBE_XY, PRE_ZONE_XY)[0]

    dist_m = math.dist(CUBE_XY, (best.approach_pose.x_m, best.approach_pose.y_m))

    assert best.is_standoff is True
    assert dist_m > turn_clearance_m(ArenaMapConfig())


def test_should_fall_back_to_close_pose_when_border_leaves_no_standoff_room() -> None:
    # The chassis rear fits behind the cube at the close pose, but not 6 cm further back.
    cube_xy = (0.30, ARENA_HEIGHT_M / 2.0)

    plans = select_omni_approach_candidates(cube_xy, PRE_ZONE_XY)
    facing_goal = [plan for plan in plans if abs(plan.approach_pose.theta_rad) < 0.2]

    assert facing_goal
    assert all(plan.is_standoff is False for plan in facing_goal)


@pytest.mark.parametrize(
    ("pose", "expected"),
    [
        (Pose2D(0.32, 0.35, 0.0), True),
        (Pose2D(0.32, 0.30, 0.0), False),
        (Pose2D(0.22, 0.35, 0.0), False),
    ],
)
def test_should_accept_entry_only_when_cube_is_centered_and_in_reach(
    pose: Pose2D,
    expected: bool,
) -> None:
    assert is_straight_entry_clear(pose, CUBE_XY) is expected


def test_should_reject_entry_when_red_cube_sits_at_contact_pose() -> None:
    red_xy = (0.385, 0.39)

    is_clear = is_straight_entry_clear(
        Pose2D(0.32, 0.35, 0.0),
        CUBE_XY,
        red_cubes_xy=(red_xy,),
    )

    assert is_clear is False


def test_should_survive_pose_jitter_when_entry_just_started() -> None:
    fsm, world = _make_ferb()
    _step(fsm, world, now_s=START_S, robot=Pose2D(0.285, 0.35, 0.0))

    out = _step(fsm, world, now_s=START_S + TICK_S, robot=Pose2D(0.265, 0.35, 0.0))

    assert out.state == PlannerState.PUSH


def test_should_detect_contact_when_cube_moves_with_the_robot() -> None:
    fsm, world = _make_ferb()
    _step(fsm, world, now_s=START_S, robot=Pose2D(0.32, 0.35, 0.0))
    fsm._carry_phase = CarryPhase.SEAT

    # 12.5 cm ahead is beyond the nominal contact distance, yet the cube was dragged 4 cm.
    _step(
        fsm,
        world,
        now_s=START_S + 1.0,
        robot=Pose2D(0.415, 0.35, 0.0),
        cube_xy=(0.54, 0.35),
    )

    assert fsm._carry_phase == CarryPhase.PUSH


def test_should_grow_exclusion_wait_when_capture_keeps_failing() -> None:
    fsm, world = _make_ferb()
    robot = Pose2D(0.20, 0.35, 0.0)
    waits_s = []

    now_s = START_S
    for _ in range(len(EXCLUSION_BACKOFF_S) + 1):
        _step(fsm, world, now_s=now_s, robot=robot)
        fsm._exclude_target(now_s, reason="recover_exhausted", is_retryable=True)
        wait_s = fsm.excluded_cubes_s(now_s)[CUBE_ID]
        waits_s.append(wait_s)
        now_s += wait_s

    assert waits_s == pytest.approx([*EXCLUSION_BACKOFF_S, EXCLUSION_BACKOFF_S[-1]])


def test_should_release_exclusion_at_once_only_when_cube_moved() -> None:
    fsm, world = _make_ferb()
    robot = Pose2D(0.20, 0.35, 0.0)
    _step(fsm, world, now_s=START_S, robot=robot)
    fsm._exclude_target(START_S, reason="line_escape_limit")
    initial_wait_s = fsm.excluded_cubes_s(START_S)[CUBE_ID]

    jitter = _step(fsm, world, now_s=START_S + TICK_S, robot=robot, cube_xy=(0.515, 0.35))
    moved = _step(fsm, world, now_s=START_S + 2 * TICK_S, robot=robot, cube_xy=(0.56, 0.35))

    assert initial_wait_s == DEFAULT_EXCLUSION_TTL_S
    assert jitter.plan.target_cube_id == 0
    assert moved.plan.target_cube_id == CUBE_ID
