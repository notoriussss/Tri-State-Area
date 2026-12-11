"""Tests explicit uncalibrated scoop-contact hypotheses without changing the baseline."""

import math
import random

import pytest
from fleet_core.constants import CubeColor, RobotName
from fleet_core.types import Pose2D, VelocityCmd
from sim_core.arena_sim import ArenaSimulator, SimCube
from sim_core.audit_geometry import chassis_overlaps_cube
from sim_core.contact_model import CONSERVATIVE_CONTACT_PLANE_M, ContactModel

ROBOT = RobotName.PHINEAS.value


def _arena(model: ContactModel, *, extra_cube: bool = False) -> ArenaSimulator:
    first_x = 0.60 if model == ContactModel.BASELINE else 0.5 + CONSERVATIVE_CONTACT_PLANE_M
    cubes = [SimCube(1, CubeColor.BLUE, first_x, 0.35)]
    if extra_cube:
        cubes.append(SimCube(2, CubeColor.YELLOW, 0.60, 0.40))
    return ArenaSimulator(
        {ROBOT: Pose2D(0.50, 0.35, 0.0)},
        cubes,
        contact_model=model,
    )


def test_should_keep_cube_stationary_when_release_push_robot_reverses() -> None:
    sim = _arena(ContactModel.RELEASE_PUSH)

    sim.step({ROBOT: VelocityCmd(-0.1, 0.0, 0.0)}, dt_s=0.05)

    assert (sim.cubes[0].x_m, sim.cubes[0].y_m) == (0.5 + CONSERVATIVE_CONTACT_PLANE_M, 0.35)


def test_should_not_capture_cube_when_release_push_robot_only_rotates() -> None:
    sim = _arena(ContactModel.RELEASE_PUSH)

    sim.step({ROBOT: VelocityCmd(0.0, 0.0, math.pi / 2)}, dt_s=1.0)

    assert (sim.cubes[0].x_m, sim.cubes[0].y_m) == (0.5 + CONSERVATIVE_CONTACT_PLANE_M, 0.35)


def test_should_rotate_retained_cube_with_front_when_robot_rotates_without_translation() -> None:
    sim = _arena(ContactModel.RETAINED_FRONT)
    sim.step({ROBOT: VelocityCmd(0.1, 0.0, 0.0)}, dt_s=0.05)

    sim.step({ROBOT: VelocityCmd(0.0, 0.0, math.pi / 2)}, dt_s=1.0)

    assert sim.held_cube_ids == {ROBOT: 1}
    assert (sim.cubes[0].x_m, sim.cubes[0].y_m) == pytest.approx(
        (0.505, 0.35 + CONSERVATIVE_CONTACT_PLANE_M)
    )


def test_should_release_retained_cube_in_world_when_robot_reverses() -> None:
    sim = _arena(ContactModel.RETAINED_FRONT)
    sim.step({ROBOT: VelocityCmd(0.1, 0.0, 0.0)}, dt_s=0.05)
    held_position = (sim.cubes[0].x_m, sim.cubes[0].y_m)

    sim.step({ROBOT: VelocityCmd(-0.1, 0.0, 0.0)}, dt_s=0.05)

    assert sim.held_cube_ids == {}
    assert (sim.cubes[0].x_m, sim.cubes[0].y_m) == held_position


def test_should_capture_only_one_cube_without_collapsing_multiple_front_cubes() -> None:
    sim = _arena(ContactModel.RETAINED_FRONT, extra_cube=True)

    sim.step({ROBOT: VelocityCmd(0.1, 0.0, 0.0)}, dt_s=0.05)

    assert sim.held_cube_ids == {ROBOT: 1}
    assert (sim.cubes[1].x_m, sim.cubes[1].y_m) == (0.60, 0.40)
    assert (
        math.dist(
            (sim.cubes[0].x_m, sim.cubes[0].y_m),
            (sim.cubes[1].x_m, sim.cubes[1].y_m),
        )
        > 0.025
    )


def test_should_release_explicitly_without_recapturing_during_rotation() -> None:
    sim = _arena(ContactModel.RETAINED_FRONT)
    sim.step({ROBOT: VelocityCmd(0.1, 0.0, 0.0)}, dt_s=0.05)
    held_position = (sim.cubes[0].x_m, sim.cubes[0].y_m)

    sim.release_cube(ROBOT)
    sim.step({ROBOT: VelocityCmd(0.0, 0.0, math.pi / 2)}, dt_s=1.0)

    assert sim.held_cube_ids == {}
    assert (sim.cubes[0].x_m, sim.cubes[0].y_m) == held_position


def test_should_preserve_baseline_multicube_snap_for_honest_comparison() -> None:
    sim = _arena(ContactModel.BASELINE, extra_cube=True)

    sim.step({ROBOT: VelocityCmd(0.0, 0.0, 0.0)}, dt_s=0.05)

    assert (sim.cubes[0].x_m, sim.cubes[0].y_m) == (sim.cubes[1].x_m, sim.cubes[1].y_m)
    assert {event.cube_id for event in sim.cube_motion_events} == {1, 2}


def test_should_push_forward_without_permanent_ownership_in_release_push_model() -> None:
    sim = _arena(ContactModel.RELEASE_PUSH)

    sim.step({ROBOT: VelocityCmd(0.1, 0.0, 0.0)}, dt_s=0.05)

    assert sim.cubes[0].x_m > 0.61
    assert sim.held_cube_ids == {}


def test_should_expose_incidental_wrong_color_motion_instead_of_filtering_physics() -> None:
    sim = _arena(ContactModel.RETAINED_FRONT)
    sim.cubes[0].color = CubeColor.YELLOW

    sim.step({ROBOT: VelocityCmd(0.1, 0.0, 0.0)}, dt_s=0.05)

    assert sim.held_cube_ids == {ROBOT: 1}
    assert sim.cube_motion_events[0].robot_name == ROBOT
    assert sim.cube_motion_events[0].cube_id == 1


def test_should_isolate_mutable_cube_state_between_matched_runs() -> None:
    cubes = [SimCube(1, CubeColor.BLUE, 0.5 + CONSERVATIVE_CONTACT_PLANE_M, 0.35)]
    poses = {ROBOT: Pose2D(0.50, 0.35, 0.0)}
    first = ArenaSimulator(poses, cubes, contact_model=ContactModel.RELEASE_PUSH)
    second = ArenaSimulator(poses, cubes, contact_model=ContactModel.RELEASE_PUSH)

    first.step({ROBOT: VelocityCmd(0.1, 0.0, 0.0)}, dt_s=0.05)

    assert cubes[0].x_m == 0.5 + CONSERVATIVE_CONTACT_PLANE_M
    assert second.cubes[0].x_m == 0.5 + CONSERVATIVE_CONTACT_PLANE_M
    assert first.cubes[0].x_m > 0.61


def test_should_continue_acquired_straight_push_without_sawtooth_contact_gap() -> None:
    sim = _arena(ContactModel.RELEASE_PUSH)
    command = VelocityCmd(0.1, 0.0, 0.0)
    sim.step({ROBOT: command}, dt_s=0.05)
    previous_x = sim.cubes[0].x_m

    sim.step({ROBOT: command}, dt_s=0.05)

    assert sim.cubes[0].x_m - previous_x == pytest.approx(0.005)
    assert sim.cubes[0].x_m - sim.robots[ROBOT].x_m == pytest.approx(CONSERVATIVE_CONTACT_PLANE_M)
    assert sim.held_cube_ids == {}


@pytest.mark.parametrize("command", [VelocityCmd(0.1, 0.02, 0), VelocityCmd(0.1, 0, 0.2)])
def test_should_not_drag_cube_laterally_or_rotate_it_with_release_push(
    command: VelocityCmd,
) -> None:
    sim = _arena(ContactModel.RELEASE_PUSH)
    sim.step({ROBOT: VelocityCmd(0.1, 0, 0)}, dt_s=0.05)
    previous = (sim.cubes[0].x_m, sim.cubes[0].y_m)

    sim.step({ROBOT: command}, dt_s=0.05)

    expected_dx = 0.005 if command.wz_radps == 0 else 0.0
    assert sim.cubes[0].x_m == pytest.approx(previous[0] + expected_dx)
    assert sim.cubes[0].y_m == previous[1]


def test_should_not_invent_continuous_contact_before_first_acquisition() -> None:
    sim = _arena(ContactModel.RELEASE_PUSH)
    sim.cubes[0].x_m = 0.612

    sim.step({ROBOT: VelocityCmd(0.01, 0, 0)}, dt_s=0.05)

    assert sim.cubes[0].x_m == 0.612


def test_should_preserve_lateral_offset_during_continuous_straight_push() -> None:
    sim = _arena(ContactModel.RELEASE_PUSH)
    sim.cubes[0].y_m = 0.37
    for _ in range(4):
        sim.step({ROBOT: VelocityCmd(0.1, 0, 0)}, dt_s=0.05)
    assert sim.cubes[0].y_m == pytest.approx(0.37)
    assert sim.cubes[0].x_m == pytest.approx(0.52 + CONSERVATIVE_CONTACT_PLANE_M)


def test_should_not_teleport_initially_penetrating_cube_on_tiny_positive_motion() -> None:
    sim = _arena(ContactModel.RELEASE_PUSH)
    sim.cubes[0].x_m = 0.60
    previous_x = sim.cubes[0].x_m
    command = VelocityCmd(2e-6, 0, 0)
    sim.step({ROBOT: command}, dt_s=0.05)
    assert abs(sim.cubes[0].x_m - previous_x) <= 2e-6 * 0.05 + 1e-12
    assert sim.contact_model_violations


def test_should_move_only_current_step_penetration_at_consistent_contact_plane() -> None:
    sim = _arena(ContactModel.RELEASE_PUSH)
    sim.cubes[0].x_m = 0.611
    sim.step({ROBOT: VelocityCmd(0.1, 0, 0)}, dt_s=0.05)
    assert sim.cubes[0].x_m == pytest.approx(0.505 + CONSERVATIVE_CONTACT_PLANE_M)
    assert not sim.contact_model_violations


def test_should_bound_seeded_first_contact_displacement_by_actual_robot_motion() -> None:
    rng = random.Random(816)
    for _ in range(100):
        heading = rng.uniform(-math.pi, math.pi)
        ahead = CONSERVATIVE_CONTACT_PLANE_M + rng.uniform(0, 0.02)
        lateral = rng.uniform(-0.05, 0.05)
        x_m = 0.5 + ahead * math.cos(heading) - lateral * math.sin(heading)
        y_m = 0.35 + ahead * math.sin(heading) + lateral * math.cos(heading)
        sim = ArenaSimulator(
            {ROBOT: Pose2D(0.5, 0.35, heading)},
            [SimCube(1, CubeColor.BLUE, x_m, y_m)],
            contact_model=ContactModel.RELEASE_PUSH,
        )
        speed = rng.uniform(1e-8, 0.2)
        duration = rng.uniform(0.001, 0.1)
        sim.step({ROBOT: VelocityCmd(speed, 0, 0)}, dt_s=duration)
        moved = math.hypot(sim.cubes[0].x_m - x_m, sim.cubes[0].y_m - y_m)
        assert moved <= speed * duration + 1e-12
        assert not sim.contact_model_violations


@pytest.mark.parametrize("model", [ContactModel.RELEASE_PUSH, ContactModel.RETAINED_FRONT])
def test_should_bound_tiny_first_acquisition_for_each_nonlegacy_model(model: ContactModel) -> None:
    sim = _arena(model)
    sim.cubes[0].x_m = 0.611
    sim.step({ROBOT: VelocityCmd(0.000002, 0, 0)}, dt_s=0.05)
    assert sim.cubes[0].x_m == 0.611
    assert sim.held_cube_ids == {}


def test_should_release_and_report_perturbed_retained_cube_without_zero_command_snap() -> None:
    sim = _arena(ContactModel.RETAINED_FRONT)
    sim.step({ROBOT: VelocityCmd(0.1, 0, 0)}, dt_s=0.05)
    assert sim.held_cube_ids == {ROBOT: 1}
    sim.cubes[0].y_m += 0.02
    perturbed = (sim.cubes[0].x_m, sim.cubes[0].y_m)
    sim.step({ROBOT: VelocityCmd(0, 0, 0)}, dt_s=0.05)
    assert (sim.cubes[0].x_m, sim.cubes[0].y_m) == perturbed
    assert sim.held_cube_ids == {}
    assert sim.contact_model_violations[0].reason == "inconsistent_retained_pose"


@pytest.mark.parametrize("heading", [index * math.pi / 36 for index in range(-36, 37)])
@pytest.mark.parametrize("model", [ContactModel.RELEASE_PUSH, ContactModel.RETAINED_FRONT])
def test_should_keep_valid_front_contact_outside_chassis_at_diagonal_heading(
    model: ContactModel,
    heading: float,
) -> None:
    initial_ahead_m = 0.12
    sim = ArenaSimulator(
        {ROBOT: Pose2D(0.5, 0.35, heading)},
        [
            SimCube(
                1,
                CubeColor.BLUE,
                0.5 + initial_ahead_m * math.cos(heading),
                0.35 + initial_ahead_m * math.sin(heading),
            )
        ],
        contact_model=model,
    )
    sim.step({ROBOT: VelocityCmd(0.2, 0, 0)}, dt_s=0.1)
    assert not chassis_overlaps_cube(sim.robots[ROBOT], (sim.cubes[0].x_m, sim.cubes[0].y_m))
