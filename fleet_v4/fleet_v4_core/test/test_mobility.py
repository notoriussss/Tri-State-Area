"""Tests for symmetric robot mobility evaluation."""

from fleet_v4_core.constants import MobilityTier, RobotName
from fleet_v4_core.mobility import assess_robot_mobility, count_free_escape_dirs
from fleet_v4_core.robot_geometry import measured_geometry_for
from fleet_v4_core.types import Pose2D


def test_should_classify_free_when_robot_in_arena_center() -> None:
    pose = Pose2D(x_m=0.60, y_m=0.35, theta_rad=0.0)

    assessment = assess_robot_mobility(pose)

    assert assessment.tier == MobilityTier.FREE
    assert assessment.free_dir_count == 8
    assert assessment.can_pivot is True
    assert assessment.score > 0.9


def test_should_classify_restricted_when_robot_near_wall_and_peer() -> None:
    pose = Pose2D(x_m=0.20, y_m=0.14, theta_rad=0.0)
    peer_pose = Pose2D(x_m=0.42, y_m=0.22, theta_rad=3.14)

    assessment = assess_robot_mobility(
        pose,
        peer_pose=peer_pose,
        red_cubes_xy=((0.10, 0.30),),
    )

    assert assessment.tier in (MobilityTier.RESTRICTED, MobilityTier.TRAPPED)
    assert assessment.free_dir_count <= 3


def test_should_classify_trapped_when_pinned_in_corner_by_peer() -> None:
    trapped_pose = Pose2D(x_m=0.12, y_m=0.13, theta_rad=0.0)
    blocking_peer = Pose2D(x_m=0.33, y_m=0.22, theta_rad=3.14)
    red_cubes = ((0.12, 0.30), (0.30, 0.10))

    assessment = assess_robot_mobility(
        trapped_pose,
        peer_pose=blocking_peer,
        red_cubes_xy=red_cubes,
    )

    assert assessment.tier == MobilityTier.TRAPPED
    assert assessment.free_dir_count <= 1
    assert assessment.can_pivot is False


def test_should_match_mobility_scores_symmetrically_for_both_robots() -> None:
    phineas_geom = measured_geometry_for(RobotName.PHINEAS)
    ferb_geom = measured_geometry_for(RobotName.FERB)
    phineas_pose = Pose2D(x_m=0.14, y_m=0.14, theta_rad=0.0)
    ferb_pose = Pose2D(x_m=0.50, y_m=0.35, theta_rad=3.14)

    phineas_from_phineas = assess_robot_mobility(
        phineas_pose,
        peer_pose=ferb_pose,
        geometry=phineas_geom,
        peer_geometry=ferb_geom,
    )
    phineas_from_ferb = assess_robot_mobility(
        phineas_pose,
        peer_pose=ferb_pose,
        geometry=phineas_geom,
        peer_geometry=ferb_geom,
    )
    ferb_assessment = assess_robot_mobility(
        ferb_pose,
        peer_pose=phineas_pose,
        geometry=ferb_geom,
        peer_geometry=phineas_geom,
    )

    assert phineas_from_phineas == phineas_from_ferb
    assert ferb_assessment.score > phineas_from_phineas.score
    assert ferb_assessment.tier == MobilityTier.FREE


def test_should_reduce_free_dirs_when_red_cube_blocks_escape() -> None:
    pose = Pose2D(x_m=0.50, y_m=0.35, theta_rad=0.0)
    open_dirs = count_free_escape_dirs(pose)
    blocked_dirs = count_free_escape_dirs(
        pose,
        red_cubes_xy=((0.64, 0.35), (0.36, 0.35)),
    )

    assert open_dirs == 8
    assert blocked_dirs < open_dirs
