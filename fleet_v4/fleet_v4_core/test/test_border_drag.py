"""Unit tests for the touch-and-turn maneuver that drags a cube off the border."""

import math

import pytest

from fleet_v4_core.border_drag import (
    compute_border_drag_cmd,
    plan_border_drag,
)
from fleet_v4_core.constants import (
    ARENA_HEIGHT_M,
    CONTROL_RATE_HZ,
    MEASURED_BORDER_STOP_M,
    BorderDragPhase,
    CubeColor,
    RobotName,
)
from fleet_v4_core.footprint_guard import min_border_gap_m
from fleet_v4_core.math_utils import wrap_angle
from fleet_v4_core.robot_geometry import measured_geometry_for
from fleet_v4_core.state_machine import (
    CollectorStateMachine,
    default_state_machine_config,
)
from fleet_v4_core.types import (
    ArenaMapConfig,
    CubeObservation,
    Pose2D,
    WorldSnapshot,
)
from fleet_v4_core.world_model import WorldModel, WorldModelConfig

ROBOTS = (RobotName.FERB.value, RobotName.PHINEAS.value)
MAX_TICKS = 400


def _config(robot_name: str) -> ArenaMapConfig:
    return ArenaMapConfig(
        border_stop_m=MEASURED_BORDER_STOP_M,
        geometry=measured_geometry_for(robot_name),
    )


@pytest.mark.parametrize("robot_name", ROBOTS)
@pytest.mark.parametrize(
    "cube_xy",
    [
        (0.50, 0.035),
        (0.50, ARENA_HEIGHT_M - 0.035),
        (0.035, 0.30),
    ],
)
def test_should_turn_without_leaving_the_arena_when_cube_is_next_to_a_border(
    robot_name: str,
    cube_xy: tuple[float, float],
) -> None:
    config = _config(robot_name)
    plan = plan_border_drag(cube_xy, config=config)
    assert plan is not None
    pose = plan.entry_pose
    phase = BorderDragPhase.ENTER
    gaps_m = []

    for _ in range(MAX_TICKS):
        cmd, phase = compute_border_drag_cmd(pose, plan, phase)
        cos_t = math.cos(pose.theta_rad)
        sin_t = math.sin(pose.theta_rad)
        pose = Pose2D(
            pose.x_m + (cmd.vx_mps * cos_t - cmd.vy_mps * sin_t) / CONTROL_RATE_HZ,
            pose.y_m + (cmd.vx_mps * sin_t + cmd.vy_mps * cos_t) / CONTROL_RATE_HZ,
            wrap_angle(pose.theta_rad + cmd.wz_radps / CONTROL_RATE_HZ),
        )
        gaps_m.append(min_border_gap_m(pose, config=config))

    assert phase == BorderDragPhase.DONE
    assert min(gaps_m) >= MEASURED_BORDER_STOP_M


def test_should_end_facing_the_delivery_side_when_cube_is_at_the_bottom_border() -> None:
    plan = plan_border_drag((0.50, 0.035), config=_config(RobotName.PHINEAS.value))

    assert plan is not None
    assert abs(plan.final_theta_rad) < math.radians(20.0)


@pytest.mark.parametrize("gap_m", [0.015, 0.20])
def test_should_not_plan_when_cube_is_out_of_the_draggable_band(gap_m: float) -> None:
    plan = plan_border_drag((0.50, gap_m), config=_config(RobotName.FERB.value))

    assert plan is None


def test_should_not_plan_when_red_cubes_stand_on_both_sides() -> None:
    plan = plan_border_drag(
        (0.50, 0.035),
        red_cubes_xy=((0.40, 0.14), (0.60, 0.14)),
        config=_config(RobotName.FERB.value),
    )

    assert plan is None


def test_should_allow_a_single_attempt_when_the_cube_stays_in_place() -> None:
    name = RobotName.FERB.value
    world = WorldModel(WorldModelConfig(name, RobotName.PHINEAS.value))
    cube = CubeObservation(7, CubeColor.YELLOW, 0.50, 0.035, 0.95)
    world.update_world(WorldSnapshot(0.0, (cube,), ()))
    fsm = CollectorStateMachine(default_state_machine_config(name))

    first = fsm._start_border_drag(world, 7, now_s=0.0)
    second = fsm._start_border_drag(world, 7, now_s=0.1)

    assert first
    assert not second
