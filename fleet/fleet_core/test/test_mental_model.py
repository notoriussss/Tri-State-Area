"""Unit tests for the pure MentalModel estimator and short-term cube memory."""

import math

import pytest
from fleet_core.constants import (
    CubeColor,
    PoseSource,
    RobotName,
)
from fleet_core.mental_model import (
    MentalModel,
    MentalModelConfig,
)
from fleet_core.types import (
    CubeObservation,
    Pose2D,
    RobotObservation,
    VelocityCmd,
    WorldSnapshot,
)


def _snapshot(
    now_s: float,
    *,
    robot_pose: Pose2D | None = None,
    cubes: tuple[CubeObservation, ...] = (),
    robot_name: str = RobotName.FERB.value,
) -> WorldSnapshot:
    robots = (
        (
            RobotObservation(
                name=robot_name,
                x_m=robot_pose.x_m,
                y_m=robot_pose.y_m,
                theta_rad=robot_pose.theta_rad,
                confidence=0.95,
            ),
        )
        if robot_pose is not None
        else ()
    )
    return WorldSnapshot(
        received_at_s=now_s,
        cubes=cubes,
        robots=robots,
    )


def test_should_predict_straight_strafe_and_rotation_when_camera_is_absent() -> None:
    cfg = MentalModelConfig(
        robot_name=RobotName.FERB.value,
        odom_scale_vx=1.0,
        odom_scale_vy=0.8,
        odom_scale_wz=1.0,
    )
    model = MentalModel(cfg)
    model.update_from_camera(
        _snapshot(1.0, robot_pose=Pose2D(0.50, 0.30, 0.0)),
        now_s=1.0,
    )

    after_fwd = model.predict(
        VelocityCmd(vx_mps=0.20, vy_mps=0.0, wz_radps=0.0),
        0.5,
        now_s=1.5,
    )
    after_strafe = model.predict(
        VelocityCmd(vx_mps=0.0, vy_mps=0.10, wz_radps=0.0),
        0.5,
        now_s=2.0,
    )
    after_turn = model.predict(
        VelocityCmd(vx_mps=0.0, vy_mps=0.0, wz_radps=math.pi / 2.0),
        0.5,
        now_s=2.5,
    )

    assert after_fwd.source == PoseSource.PREDICTED
    assert after_fwd.pose is not None
    assert after_fwd.pose.x_m == pytest.approx(0.60)
    assert after_fwd.pose.y_m == pytest.approx(0.30)
    assert after_strafe.pose is not None
    assert after_strafe.pose.y_m == pytest.approx(0.34)
    assert after_turn.pose is not None
    assert after_turn.pose.theta_rad == pytest.approx(math.pi / 4.0)
    assert after_turn.blind_s == pytest.approx(1.5)
    assert after_turn.uncertainty_m > 0.0


def test_should_reanchor_or_blend_pose_when_camera_observation_returns() -> None:
    exact_model = MentalModel(MentalModelConfig(robot_name=RobotName.FERB.value))
    exact_model.update_from_camera(
        _snapshot(1.0, robot_pose=Pose2D(0.40, 0.30, 0.0)),
        now_s=1.0,
    )
    exact_model.predict(
        VelocityCmd(vx_mps=0.20, vy_mps=0.0, wz_radps=0.0),
        0.5,
        now_s=1.5,
    )
    reanchored = exact_model.update_from_camera(
        _snapshot(1.6, robot_pose=Pose2D(0.48, 0.31, 0.10)),
        now_s=1.6,
    )

    blend_model = MentalModel(
        MentalModelConfig(
            robot_name=RobotName.FERB.value,
            pose_correction_alpha=0.5,
        )
    )
    blend_model.update_from_camera(
        _snapshot(1.0, robot_pose=Pose2D(0.40, 0.30, 0.0)),
        now_s=1.0,
    )
    blend_model.predict(
        VelocityCmd(vx_mps=0.20, vy_mps=0.0, wz_radps=0.0),
        0.5,
        now_s=1.5,
    )
    blended = blend_model.update_from_camera(
        _snapshot(1.6, robot_pose=Pose2D(0.54, 0.32, 0.20)),
        now_s=1.6,
    )

    assert reanchored.source == PoseSource.CAMERA
    assert reanchored.blind_s == 0.0
    assert reanchored.uncertainty_m == 0.0
    assert reanchored.pose is not None
    assert reanchored.pose.x_m == pytest.approx(0.48)
    assert reanchored.pose.y_m == pytest.approx(0.31)
    assert reanchored.pose.theta_rad == pytest.approx(0.10)
    assert blended.source == PoseSource.CAMERA
    assert blended.pose is not None
    assert blended.pose.x_m == pytest.approx(0.52)
    assert blended.pose.y_m == pytest.approx(0.31)
    assert blended.pose.theta_rad == pytest.approx(0.10)


def test_should_expire_to_stale_when_blind_duration_exceeds_max_blind_nav_s() -> None:
    model = MentalModel(
        MentalModelConfig(
            robot_name=RobotName.PHINEAS.value,
            max_blind_nav_s=2.0,
        )
    )
    uninitialized = model.predict(
        VelocityCmd(vx_mps=0.10, vy_mps=0.0, wz_radps=0.0),
        0.1,
        now_s=1.0,
    )
    model.update_from_camera(
        _snapshot(
            2.0,
            robot_pose=Pose2D(0.30, 0.40, 0.0),
            robot_name=RobotName.PHINEAS.value,
        ),
        now_s=2.0,
    )
    within_budget = model.predict(
        VelocityCmd(vx_mps=0.10, vy_mps=0.0, wz_radps=0.0),
        1.5,
        now_s=3.5,
    )
    expired = model.predict(
        VelocityCmd(vx_mps=0.10, vy_mps=0.0, wz_radps=0.0),
        0.6,
        now_s=4.1,
    )

    assert uninitialized.source == PoseSource.STALE
    assert uninitialized.pose is None
    assert within_budget.source == PoseSource.PREDICTED
    assert within_budget.pose is not None
    assert expired.source == PoseSource.STALE
    assert expired.pose is None
    assert expired.blind_s == pytest.approx(2.1)


def test_should_retain_remembered_cubes_across_brief_gap_and_expire_after_ttl() -> None:
    model = MentalModel(
        MentalModelConfig(
            robot_name=RobotName.FERB.value,
            cube_memory_ttl_s=3.0,
        )
    )
    yellow_cube = CubeObservation(12, CubeColor.YELLOW, 0.60, 0.12, 0.95)
    red_cube = CubeObservation(99, CubeColor.RED, 0.70, 0.35, 0.95)

    model.update_from_camera(
        _snapshot(1.0, robot_pose=Pose2D(0.20, 0.30, 0.0), cubes=(yellow_cube, red_cube)),
        now_s=1.0,
    )
    model.update_from_camera(
        _snapshot(2.0, robot_pose=None, cubes=()),
        now_s=2.0,
    )
    during_gap = model.cubes_by_color(CubeColor.YELLOW, now_s=2.5)
    all_during_gap = model.remembered_cubes(now_s=2.5)
    after_ttl = model.remembered_cubes(now_s=4.5)

    assert during_gap == (yellow_cube,)
    assert all_during_gap == (yellow_cube, red_cube)
    assert after_ttl == ()
