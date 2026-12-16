"""Unit tests for fleet_v4_core.zone_rotation_guard."""

import math

from fleet_v4_core.border_guard import limit_reverse_near_border
from fleet_v4_core.constants import (
    ARENA_CENTER_X_M,
    ARENA_WIDTH_M,
    DEFAULT_DELIVER_SLOT_Y_M,
    DEFAULT_LEAVE_SPEED_MPS,
    DEFAULT_PUSH_SPEED_MPS,
    DEFAULT_STAR_TURN_RADPS,
    ZONE_GREEN_LINE_X_M,
    ZONE_RETREAT_SPEED_MPS,
)
from fleet_v4_core.types import (
    Pose2D,
    VelocityCmd,
)
from fleet_v4_core.zone_rotation_guard import guard_zone_rotation

IN_ZONE_POSE: Pose2D = Pose2D(1.05, DEFAULT_DELIVER_SLOT_Y_M, 0.0)
CENTER_ARENA_POSE: Pose2D = Pose2D(ARENA_CENTER_X_M, DEFAULT_DELIVER_SLOT_Y_M, 0.0)


def test_should_convert_in_place_turn_to_reverse_when_scoop_is_in_delivery_zone() -> None:
    cmd = VelocityCmd(0.0, 0.0, DEFAULT_STAR_TURN_RADPS)

    filtered = guard_zone_rotation(cmd, IN_ZONE_POSE)

    assert filtered == VelocityCmd(-ZONE_RETREAT_SPEED_MPS, 0.0, 0.0)


def test_should_strip_angular_component_when_pushing_forward_inside_delivery_zone() -> None:
    cmd = VelocityCmd(DEFAULT_PUSH_SPEED_MPS, 0.0, 0.25)

    filtered = guard_zone_rotation(cmd, IN_ZONE_POSE)

    assert filtered == VelocityCmd(DEFAULT_PUSH_SPEED_MPS, 0.0, 0.0)


def test_should_keep_command_unchanged_when_scoop_is_far_from_delivery_zone() -> None:
    cmd = VelocityCmd(0.0, 0.0, DEFAULT_STAR_TURN_RADPS)

    filtered = guard_zone_rotation(cmd, CENTER_ARENA_POSE)

    assert filtered == cmd


def test_should_keep_reverse_command_unchanged_inside_delivery_zone() -> None:
    cmd = VelocityCmd(-DEFAULT_LEAVE_SPEED_MPS, 0.0, 0.0)

    filtered = guard_zone_rotation(cmd, IN_ZONE_POSE)

    assert filtered == cmd


def test_should_convert_in_place_turn_to_reverse_when_center_is_inside_notch_facing_left() -> None:
    notch_pose = Pose2D(ARENA_WIDTH_M - 0.05, DEFAULT_DELIVER_SLOT_Y_M, math.pi)
    cmd = VelocityCmd(0.0, 0.0, -DEFAULT_STAR_TURN_RADPS)

    filtered = guard_zone_rotation(cmd, notch_pose)

    assert filtered == VelocityCmd(-ZONE_RETREAT_SPEED_MPS, 0.0, 0.0)


def test_should_keep_command_unchanged_when_own_pose_is_none() -> None:
    cmd = VelocityCmd(0.0, 0.0, DEFAULT_STAR_TURN_RADPS)

    filtered = guard_zone_rotation(cmd, None)

    assert filtered == cmd


def test_should_preserve_retreat_reverse_through_border_guard_inside_delivery_zone() -> None:
    pose = Pose2D(ZONE_GREEN_LINE_X_M - 0.06, DEFAULT_DELIVER_SLOT_Y_M, 0.0)
    cmd = VelocityCmd(0.0, 0.0, DEFAULT_STAR_TURN_RADPS)

    after_zone_guard = guard_zone_rotation(cmd, pose)
    after_border_guard = limit_reverse_near_border(after_zone_guard, pose)

    assert after_border_guard == VelocityCmd(-ZONE_RETREAT_SPEED_MPS, 0.0, 0.0)
