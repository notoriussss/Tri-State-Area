"""Unit tests for fleet_v4_core.pose_history."""

import math

import pytest
from fleet_v4_core.constants import (
    ARENA_CENTER_X_M,
    ARENA_CENTER_Y_M,
    POSE_RECOVERY_BLIND_MAX_S,
    POSE_RECOVERY_SPEED_MPS,
    SAFE_VISIBILITY_MARGIN_M,
)
from fleet_v4_core.pose_history import (
    PoseHistory,
    compute_blind_return_cmd,
)
from fleet_v4_core.types import Pose2D, VelocityCmd


def test_should_pick_inward_safe_anchor_instead_of_border_edge_pose() -> None:
    history = PoseHistory()
    history.record(Pose2D(0.40, 0.35, 0.0), 1.0)
    history.record(Pose2D(0.25, 0.35, 0.0), 1.1)
    history.record(Pose2D(0.08, 0.35, 0.0), 1.2)

    anchor = history.select_safe_return_anchor()

    assert anchor is not None
    assert anchor[0] >= SAFE_VISIBILITY_MARGIN_M
    assert anchor[0] == pytest.approx(0.25)
    assert anchor[1] == pytest.approx(0.35)


def test_should_fallback_to_arena_center_projection_when_history_has_only_border_poses() -> None:
    history = PoseHistory()
    history.record(Pose2D(0.06, 0.05, 0.0), 1.0)
    history.record(Pose2D(0.04, 0.04, 0.0), 1.1)

    anchor = history.select_safe_return_anchor()

    assert anchor is not None
    assert anchor[0] >= SAFE_VISIBILITY_MARGIN_M
    assert anchor[1] >= SAFE_VISIBILITY_MARGIN_M


@pytest.mark.parametrize("theta_rad", [0.0, math.pi / 2.0, math.pi, -math.pi / 2.0])
def test_should_compute_body_frame_return_cmd_pointing_toward_safe_anchor(
    theta_rad: float,
) -> None:
    last_pose = Pose2D(0.06, 0.35, theta_rad)
    anchor_xy = (0.30, 0.35)

    cmd = compute_blind_return_cmd(
        last_pose,
        anchor_xy,
        last_cmd=VelocityCmd(0.0, 0.0, 0.0),
        elapsed_s=0.1,
    )
    cos_t = math.cos(theta_rad)
    sin_t = math.sin(theta_rad)
    vx_world = cmd.vx_mps * cos_t - cmd.vy_mps * sin_t
    vy_world = cmd.vx_mps * sin_t + cmd.vy_mps * cos_t
    to_center_dot = vx_world * (ARENA_CENTER_X_M - last_pose.x_m) + vy_world * (
        ARENA_CENTER_Y_M - last_pose.y_m
    )

    assert cmd.wz_radps == 0.0
    assert math.hypot(cmd.vx_mps, cmd.vy_mps) == pytest.approx(POSE_RECOVERY_SPEED_MPS)
    assert to_center_dot > 0.0


def test_should_cap_blind_return_distance_within_safe_margin() -> None:
    max_blind_distance_m = POSE_RECOVERY_BLIND_MAX_S * POSE_RECOVERY_SPEED_MPS

    assert max_blind_distance_m <= 0.08 + 1e-9
