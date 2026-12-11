"""Focused tests for cube-free staging before narrow-notch delivery."""

import math

from fleet_core.centered_delivery import CenteredDelivery, Stage
from fleet_core.constants import (
    ARENA_HEIGHT_M,
    POINT_EPSILON_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    ZONE_GREEN_LINE_X_M,
    CubeColor,
)
from fleet_core.controller import ControllerConfig
from fleet_core.footprint import is_swept_footprint_inside
from fleet_core.types import ZERO_VELOCITY_CMD, CubeObservation, Pose2D, VelocityCmd


def test_should_back_away_before_turning_an_off_center_cube() -> None:
    pose = Pose2D(0.695, 0.25, 0.0)
    cube = CubeObservation(1, CubeColor.YELLOW, 0.805, 0.25, 1.0)
    delivery = CenteredDelivery(pose, cube, now_s=0.0, config=ControllerConfig())
    cmd = delivery.step(pose, cube, now_s=0.05, dt_s=0.05)
    assert cmd.vx_mps < 0.0
    assert cmd.wz_radps == 0.0


def test_should_block_backoff_when_red_cube_occupies_retreat_corridor() -> None:
    pose = Pose2D(0.695, 0.25, 0.0)
    cube = CubeObservation(1, CubeColor.YELLOW, 0.805, 0.25, 1.0)
    delivery = CenteredDelivery(pose, cube, now_s=0.0, config=ControllerConfig())
    cmd = delivery.step(pose, cube, now_s=0.05, dt_s=0.05, red_positions=((0.55, 0.25),))
    assert cmd.vx_mps == 0.0


def test_should_bound_first_backoff_cycle_by_existing_acceleration_limit() -> None:
    pose = Pose2D(0.695, 0.25, 0.0)
    cube = CubeObservation(1, CubeColor.YELLOW, 0.805, 0.25, 1.0)
    config = ControllerConfig()
    delivery = CenteredDelivery(pose, cube, now_s=0.0, config=config)
    cmd = delivery.step(pose, cube, now_s=0.05, dt_s=0.05)
    assert abs(cmd.vx_mps) <= config.max_linear_accel_mps2 * 0.05


def test_should_keep_release_only_reapproach_chassis_inside_main_arena() -> None:

    cube = CubeObservation(1, CubeColor.BLUE, 0.80749263, 0.48, 1.0)
    delivery = CenteredDelivery(Pose2D(0.7, 0.48, 0.0), cube, now_s=0.0, config=ControllerConfig())
    delivery.stage = Stage.ROTATE
    delivery._advance(Pose2D(0.58, 0.48, delivery.heading), cube, 1.0)
    target = delivery.target
    half_height = (
        abs(math.sin(target.theta_rad)) * ROBOT_CHASSIS_LENGTH_M / 2.0
        + abs(math.cos(target.theta_rad)) * ROBOT_CHASSIS_WIDTH_M / 2.0
    )
    assert target.y_m + half_height <= ARENA_HEIGHT_M


def test_should_stage_toward_selected_free_lane_instead_of_fixed_center() -> None:

    cube = CubeObservation(1, CubeColor.YELLOW, 0.805, 0.25, 1.0)
    delivery = CenteredDelivery(
        Pose2D(0.695, 0.25, 0.0),
        cube,
        now_s=0.0,
        config=ControllerConfig(),
        delivery_y_m=0.4,
    )
    assert delivery.final_y_m == 0.4
    assert math.tan(delivery.heading) > 0.0


def test_should_choose_staging_that_fits_high_lane_release_reapproach() -> None:

    cube = CubeObservation(1, CubeColor.BLUE, 0.80, 0.511, 1.0)
    delivery = CenteredDelivery(
        Pose2D(0.69, 0.511, 0.0), cube, now_s=0.0, config=ControllerConfig()
    )
    delivery.stage = Stage.ROTATE
    delivery._advance(Pose2D(0.57, 0.511, delivery.heading), cube, 1.0)
    assert is_swept_footprint_inside(delivery.target, ZERO_VELOCITY_CMD, 0.0)


def test_should_limit_final_push_to_observed_cube_entry_distance() -> None:

    pose = Pose2D(1.0545, 0.31, 0.0)
    cube = CubeObservation(2, CubeColor.YELLOW, 1.1645, 0.31, 1.0)
    delivery = CenteredDelivery(pose, cube, now_s=0.0, config=ControllerConfig(), delivery_y_m=0.31)
    delivery.stage = Stage.FINAL_PUSH
    delivery.previous_cmd = VelocityCmd(0.12, 0.0, 0.0)
    cmd = delivery.step(pose, cube, now_s=0.05, dt_s=0.05)
    assert cmd.vx_mps * 0.05 <= ZONE_GREEN_LINE_X_M - cube.x_m + POINT_EPSILON_M + 1e-12


def test_should_keep_centered_delivery_active_until_requested_slot_depth() -> None:

    cube = CubeObservation(1, CubeColor.BLUE, 1.17, 0.355, 1.0)
    delivery = CenteredDelivery(
        Pose2D(1.06, 0.355, 0.0), cube, now_s=0.0, config=ControllerConfig(), delivery_x_m=1.205
    )
    delivery.stage = Stage.FINAL_PUSH
    assert not delivery.is_complete(cube)
