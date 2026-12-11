"""Independent manipulation/collision checks for multi-cube simulations."""

from fleet_core.constants import CubeColor, RobotName
from fleet_core.types import Pose2D, VelocityCmd
from sim_core.arena_sim import ArenaSimulator, SimCube
from sim_core.audit_incidents import IncidentKind, audit_step
from sim_core.contact_model import ContactModel

ROBOT = RobotName.PHINEAS.value


def test_should_report_wrong_color_motion_and_overlap_in_baseline_multicube_snap() -> None:
    sim = ArenaSimulator(
        {ROBOT: Pose2D(0.5, 0.35, 0.0)},
        [SimCube(1, CubeColor.BLUE, 0.60, 0.35), SimCube(2, CubeColor.YELLOW, 0.60, 0.40)],
    )
    sim.step({ROBOT: VelocityCmd(0.0, 0.0, 0.0)}, dt_s=0.05)

    kinds = {item.kind for item in audit_step(sim, target_ids={ROBOT: 1})}

    assert IncidentKind.WRONG_COLOR_DISPLACEMENT in kinds
    assert IncidentKind.NON_TARGET_DISPLACEMENT in kinds
    assert IncidentKind.CUBE_PAIR_CONTACT in kinds


def test_should_report_red_carried_motion_even_without_chassis_overlap() -> None:
    sim = ArenaSimulator(
        {ROBOT: Pose2D(0.5, 0.35, 0.0)},
        [SimCube(1, CubeColor.RED, 0.612, 0.35)],
        contact_model=ContactModel.RETAINED_FRONT,
    )
    sim.step({ROBOT: VelocityCmd(0.1, 0.0, 0.0)}, dt_s=0.05)

    kinds = {item.kind for item in audit_step(sim, target_ids={ROBOT: 1})}

    assert IncidentKind.RED_DISPLACEMENT in kinds


def test_should_report_carried_cube_border_crossing_when_chassis_stays_inside() -> None:
    sim = ArenaSimulator(
        {ROBOT: Pose2D(1.06, 0.50, 0.0)},
        [SimCube(1, CubeColor.BLUE, 1.17, 0.50)],
    )

    kinds = {item.kind for item in audit_step(sim, target_ids={ROBOT: 1})}

    assert IncidentKind.CUBE_BORDER in kinds
    assert IncidentKind.ROBOT_BORDER not in kinds


def test_should_detect_cube_crossings_between_steps_even_when_endpoints_do_not_overlap() -> None:
    sim = ArenaSimulator(
        {},
        [SimCube(1, CubeColor.BLUE, 0.7, 0.35), SimCube(2, CubeColor.RED, 0.3, 0.35)],
    )

    kinds = {
        item.kind
        for item in audit_step(
            sim,
            target_ids={},
            previous_cube_positions={1: (0.3, 0.35), 2: (0.7, 0.35)},
        )
    }

    assert IncidentKind.CUBE_PAIR_CONTACT in kinds


def test_should_not_treat_expected_own_target_push_as_wrong_color_motion() -> None:
    sim = ArenaSimulator(
        {ROBOT: Pose2D(0.5, 0.35, 0.0)},
        [SimCube(1, CubeColor.BLUE, 0.612, 0.35)],
        contact_model=ContactModel.RELEASE_PUSH,
    )
    sim.step({ROBOT: VelocityCmd(0.1, 0.0, 0.0)}, dt_s=0.05)

    assert audit_step(sim, target_ids={ROBOT: 1}) == ()
