"""Independent geometry checks for recorded simulation trajectories."""

import pytest
from fleet_core.types import Pose2D
from sim_core.audit_geometry import (
    chassis_corners,
    chassis_overlap,
    chassis_overlaps_cube,
    inside_arena,
    inside_delivery_zone,
    path_error_m,
)


def test_should_reject_outside_notch_when_farther_than_zone_limit() -> None:
    assert inside_arena((1.4, 0.35)) is False


def test_should_accept_point_when_inside_delivery_notch() -> None:
    assert inside_arena((1.2, 0.35)) is True


def test_should_compute_nominal_rectangular_footprint_when_heading_is_zero() -> None:
    corners = chassis_corners(Pose2D(0.5, 0.35, 0.0))

    assert corners[0] == pytest.approx((0.593, 0.4305))


def test_should_measure_perpendicular_deviation_from_plan_segments() -> None:
    assert path_error_m((0.5, 0.4), ((0.2, 0.3), (0.8, 0.3))) == pytest.approx(0.1)


def test_should_report_unavailable_error_when_no_plan_exists() -> None:
    assert path_error_m((0.5, 0.4), ()) is None


def test_should_detect_chassis_overlap_when_nominal_bodies_intersect() -> None:
    assert chassis_overlap(Pose2D(0.4, 0.35, 0.0), Pose2D(0.55, 0.35, 0.0)) is True


def test_should_reject_chassis_overlap_when_bodies_are_separated() -> None:
    assert chassis_overlap(Pose2D(0.4, 0.35, 0.0), Pose2D(0.7, 0.35, 0.0)) is False


def test_should_not_credit_cube_beyond_green_line_when_outside_delivery_opening() -> None:
    assert inside_delivery_zone((1.2, 0.6)) is False


def test_should_credit_cube_when_inside_finite_delivery_region() -> None:
    assert inside_delivery_zone((1.2, 0.35)) is True


def test_should_detect_cube_contact_beyond_simulator_bumper_radius() -> None:
    assert chassis_overlaps_cube(Pose2D(0.5, 0.35, 0.0), (0.6, 0.35)) is True


def test_should_reject_cube_contact_when_nominal_shapes_are_separated() -> None:
    assert chassis_overlaps_cube(Pose2D(0.5, 0.35, 0.0), (0.7, 0.35)) is False
