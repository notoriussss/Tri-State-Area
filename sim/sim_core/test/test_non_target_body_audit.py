"""Detects same-color incidental body contact even without simulated cube movement."""

from fleet_core.constants import CubeColor, RobotName
from fleet_core.types import Pose2D
from sim_core.arena_sim import ArenaSimulator, SimCube
from sim_core.audit_incidents import audit_step


def test_should_report_stationary_body_contact_with_non_target_same_color_cube() -> None:
    name = RobotName.PHINEAS.value
    arena = ArenaSimulator(
        robots={name: Pose2D(0.5, 0.35, 0.0)},
        cubes=[
            SimCube(1, CubeColor.BLUE, 0.7, 0.35),
            SimCube(2, CubeColor.BLUE, 0.5, 0.4),
        ],
    )

    incidents = audit_step(arena, target_ids={name: 1})

    assert any(item.robot_name == name and item.cube_id == 2 for item in incidents)


def test_should_report_own_color_body_contact_when_no_target_is_assigned() -> None:
    name = RobotName.PHINEAS.value
    arena = ArenaSimulator(
        robots={name: Pose2D(0.5, 0.35, 0.0)},
        cubes=[SimCube(1, CubeColor.BLUE, 0.5, 0.35)],
    )

    incidents = audit_step(arena, target_ids={})

    assert any(item.robot_name == name and item.cube_id == 1 for item in incidents)


def test_should_not_exempt_target_penetrating_chassis_from_body_audit() -> None:
    name = RobotName.PHINEAS.value
    arena = ArenaSimulator(
        robots={name: Pose2D(0.5, 0.35, 0.0)},
        cubes=[SimCube(1, CubeColor.BLUE, 0.5, 0.35)],
    )

    incidents = audit_step(arena, target_ids={name: 1})

    assert any(item.robot_name == name and item.cube_id == 1 for item in incidents)
