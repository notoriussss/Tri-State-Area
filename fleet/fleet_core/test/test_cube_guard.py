"""Tests non-target ownership, swept nominal scoop bounds and possible retained cargo."""

import math

from fleet_core.constants import CubeColor
from fleet_core.cube_guard import CubeEnvelopeConfig, is_cube_motion_safe, is_cube_pose_clear
from fleet_core.types import CubeObservation, Pose2D, VelocityCmd

ENVELOPE = CubeEnvelopeConfig(front_extent_m=0.22, half_width_m=0.11)
POSE = Pose2D(0.4, 0.35, 0)
CMD = VelocityCmd(0.1, 0, 0)


def test_should_check_static_occupancy_even_when_zero_motion_is_allowed():
    cube = CubeObservation(1, CubeColor.BLUE, 0.54, 0.35, 1)
    assert not is_cube_pose_clear(POSE, cubes=(cube,), config=ENVELOPE)
    assert is_cube_motion_safe(POSE, VelocityCmd(0, 0, 0), 0.05, cubes=(cube,), config=ENVELOPE)


def test_should_allow_oriented_static_clearance_inside_body_circumcircle():
    config = CubeEnvelopeConfig(0.093, 0.0805)
    cube = CubeObservation(1, CubeColor.BLUE, 0.52, 0.35, 1)
    assert is_cube_pose_clear(POSE, cubes=(cube,), config=config)
    assert not is_cube_pose_clear(
        POSE,
        cubes=(cube,),
        config=CubeEnvelopeConfig(0.093, 0.0805, position_uncertainty_m=0.02),
    )


def test_should_reject_invalid_static_occupancy_geometry():
    assert not is_cube_pose_clear(Pose2D(float("nan"), 0.35, 0), cubes=(), config=ENVELOPE)


def test_should_block_wrong_color_in_front_envelope():
    assert not is_cube_motion_safe(
        POSE,
        CMD,
        0.05,
        cubes=(CubeObservation(2, CubeColor.YELLOW, 0.61, 0.35, 1),),
        config=ENVELOPE,
        target_cube_id=1,
        allow_target_contact=True,
    )


def test_should_block_same_color_non_target():
    assert not is_cube_motion_safe(
        POSE,
        CMD,
        0.05,
        cubes=(CubeObservation(2, CubeColor.BLUE, 0.61, 0.35, 1),),
        config=ENVELOPE,
        target_cube_id=1,
        allow_target_contact=True,
    )


def test_should_allow_only_explicit_target_contact():
    cube = CubeObservation(1, CubeColor.BLUE, 0.54, 0.35, 1)
    assert is_cube_motion_safe(
        POSE, CMD, 0.05, cubes=(cube,), config=ENVELOPE, target_cube_id=1, allow_target_contact=True
    )
    assert not is_cube_motion_safe(
        POSE, CMD, 0.05, cubes=(cube,), config=ENVELOPE, target_cube_id=1
    )


def test_should_never_exempt_red_target():
    assert not is_cube_motion_safe(
        POSE,
        CMD,
        0.05,
        cubes=(CubeObservation(1, CubeColor.RED, 0.54, 0.35, 1),),
        config=ENVELOPE,
        target_cube_id=1,
        allow_target_contact=True,
    )


def test_should_block_between_endpoint_cube_crossing():
    assert not is_cube_motion_safe(
        POSE,
        VelocityCmd(0.8, 0, 0),
        0.5,
        cubes=(CubeObservation(2, CubeColor.YELLOW, 0.7, 0.35, 1),),
        config=ENVELOPE,
    )


def test_should_block_retained_target_crossing_border():
    cube = CubeObservation(1, CubeColor.BLUE, 1.26, 0.35, 1)
    assert not is_cube_motion_safe(
        Pose2D(1.1, 0.35, 0),
        CMD,
        0.5,
        cubes=(cube,),
        config=ENVELOPE,
        target_cube_id=1,
        allow_target_contact=True,
        possible_carried_cube=cube,
    )


def test_should_block_carried_cube_overlap_even_when_chassis_is_clear():

    pose = Pose2D(0.5, 0.35, math.pi / 4)
    cargo = CubeObservation(
        1, CubeColor.BLUE, 0.5 + 0.11 / math.sqrt(2), 0.35 + 0.11 / math.sqrt(2), 1
    )
    red = CubeObservation(2, CubeColor.RED, 0.602, 0.452, 1)
    assert not is_cube_motion_safe(
        pose,
        VelocityCmd(0.01, 0, 0),
        0.05,
        cubes=(cargo, red),
        config=CubeEnvelopeConfig(front_extent_m=0.093, half_width_m=0.0805),
        target_cube_id=1,
        allow_target_contact=True,
        possible_carried_cube=cargo,
    )


def test_should_reject_ambiguous_duplicate_target_ids():
    cubes = (
        CubeObservation(1, CubeColor.BLUE, 0.54, 0.35, 1),
        CubeObservation(1, CubeColor.BLUE, 0.55, 0.35, 1),
    )
    assert not is_cube_motion_safe(
        POSE, CMD, 0.05, cubes=cubes, config=ENVELOPE, target_cube_id=1, allow_target_contact=True
    )


def test_should_fail_closed_for_nonfinite_cube_or_invalid_envelope():
    invalid = CubeObservation(1, CubeColor.BLUE, float("nan"), 0.35, 1)
    assert not is_cube_motion_safe(POSE, CMD, 0.05, cubes=(invalid,), config=ENVELOPE)
    assert not is_cube_motion_safe(
        POSE, CMD, 0.05, cubes=(), config=CubeEnvelopeConfig(front_extent_m=0.01, half_width_m=0.01)
    )


def test_should_not_authorize_target_when_position_error_permits_chassis_penetration():
    cube = CubeObservation(1, CubeColor.BLUE, 0.6106776695306637, 0.35, 1)
    pose, cmd = Pose2D(0.5, 0.35, 0), VelocityCmd(0.01, 0, 0)
    assert not is_cube_motion_safe(
        pose,
        cmd,
        0.05,
        cubes=(cube,),
        config=CubeEnvelopeConfig(0.093, 0.0805, 0.032, 0.18),
        target_cube_id=1,
        allow_target_contact=True,
    )
    assert is_cube_motion_safe(
        pose,
        cmd,
        0.05,
        cubes=(cube,),
        config=CubeEnvelopeConfig(0.093, 0.0805),
        target_cube_id=1,
        allow_target_contact=True,
    )


def test_should_not_authorize_target_when_heading_error_permits_chassis_penetration():
    assert not is_cube_motion_safe(
        Pose2D(0.5, 0.35, 0),
        VelocityCmd(0.01, 0, 0),
        0.05,
        cubes=(CubeObservation(1, CubeColor.BLUE, 0.6106776695306637, 0.35, 1),),
        config=CubeEnvelopeConfig(0.093, 0.0805, heading_uncertainty_rad=0.18),
        target_cube_id=1,
        allow_target_contact=True,
    )


def test_should_allow_explicit_target_contact_reached_during_forward_sweep():
    pose = Pose2D(0.5, 0.35, 0)
    cube = CubeObservation(1, CubeColor.BLUE, 0.613, 0.35, 1)
    config = CubeEnvelopeConfig(0.093, 0.0805)
    cmd = VelocityCmd(0.12, 0, 0)
    assert is_cube_motion_safe(
        pose,
        cmd,
        0.05,
        cubes=(cube,),
        config=config,
        target_cube_id=1,
        allow_target_contact=True,
    )
    assert not is_cube_motion_safe(
        pose,
        cmd,
        0.05,
        cubes=(cube,),
        config=config,
        target_cube_id=1,
    )


def test_should_not_authorize_backoff_when_uncertainty_prevents_proving_initial_clearance():
    assert not is_cube_motion_safe(
        Pose2D(0.5, 0.35, 0),
        VelocityCmd(-0.1, 0, 0),
        0.05,
        cubes=(CubeObservation(1, CubeColor.BLUE, 0.622, 0.35, 1),),
        config=CubeEnvelopeConfig(0.093, 0.0805, position_uncertainty_m=0.016),
        target_cube_id=1,
        allow_target_contact=True,
    )


def test_should_not_exempt_target_during_rotation():
    assert not is_cube_motion_safe(
        Pose2D(0.5, 0.35, 0),
        VelocityCmd(0, 0, 1),
        0.05,
        cubes=(CubeObservation(1, CubeColor.BLUE, 0.61, 0.35, 1),),
        config=CubeEnvelopeConfig(0.093, 0.0805),
        target_cube_id=1,
        allow_target_contact=True,
    )


def test_should_allow_proven_separating_retreat_from_delivered_cube():
    pose = Pose2D(0.5, 0.35, 0)
    cube = CubeObservation(1, CubeColor.BLUE, 0.613, 0.35, 1)
    config = CubeEnvelopeConfig(0.093, 0.0805, heading_uncertainty_rad=0.01)
    assert is_cube_motion_safe(
        pose,
        VelocityCmd(-0.1, 0, 0),
        0.05,
        cubes=(cube,),
        config=config,
    )
    assert not is_cube_motion_safe(
        pose,
        VelocityCmd(0.1, 0, 0),
        0.05,
        cubes=(cube,),
        config=config,
    )


def test_should_not_allow_separating_centers_with_overlapping_body_cube():
    assert not is_cube_motion_safe(
        Pose2D(0.5, 0.35, 0),
        VelocityCmd(-0.1, 0, 0),
        0.05,
        cubes=(CubeObservation(1, CubeColor.BLUE, 0.60, 0.35, 1),),
        config=CubeEnvelopeConfig(0.093, 0.0805),
    )


def test_should_not_exempt_target_when_heading_cannot_confirm_front_contact():
    assert not is_cube_motion_safe(
        Pose2D(0.5, 0.35, 0),
        VelocityCmd(0.1, 0, 0),
        0.05,
        cubes=(CubeObservation(1, CubeColor.BLUE, 0.61, 0.35, 1),),
        config=CubeEnvelopeConfig(0.093, 0.0805, heading_uncertainty_rad=math.pi),
        target_cube_id=1,
        allow_target_contact=True,
    )
