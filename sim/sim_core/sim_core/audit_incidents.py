"""Independent body, cube and manipulation incident checks for simulated steps."""

from dataclasses import dataclass
from enum import StrEnum
from itertools import combinations

from fleet_core.constants import CubeColor, RobotName

from sim_core.arena_sim import ArenaSimulator, SimCube
from sim_core.audit_geometry import (
    CUBE_HALF_SIDE_M,
    Point,
    chassis_corners,
    chassis_overlap,
    chassis_overlaps_cube,
    inside_arena,
)

CUBE_CONTACT_SPAN_M = 2 * CUBE_HALF_SIDE_M


class IncidentKind(StrEnum):
    """Names audit failures without conflating completion and motionless safety."""

    CONTACT_MODEL_VIOLATION = "CONTACT_MODEL_VIOLATION"
    ROBOT_BORDER = "ROBOT_BORDER"
    ROBOT_PAIR_CONTACT = "ROBOT_PAIR_CONTACT"
    RED_BODY_CONTACT = "RED_BODY_CONTACT"
    WRONG_COLOR_BODY_CONTACT = "WRONG_COLOR_BODY_CONTACT"
    NON_TARGET_BODY_CONTACT = "NON_TARGET_BODY_CONTACT"
    TARGET_BODY_PENETRATION = "TARGET_BODY_PENETRATION"
    CUBE_BORDER = "CUBE_BORDER"
    CUBE_PAIR_CONTACT = "CUBE_PAIR_CONTACT"
    RED_DISPLACEMENT = "RED_DISPLACEMENT"
    WRONG_COLOR_DISPLACEMENT = "WRONG_COLOR_DISPLACEMENT"
    NON_TARGET_DISPLACEMENT = "NON_TARGET_DISPLACEMENT"


@dataclass(frozen=True)
class Incident:
    """Identifies one sampled or swept incident without suppressing duplicates by time."""

    kind: IncidentKind
    robot_name: str = ""
    cube_id: int = 0
    other_id: int = 0


def audit_step(
    arena: ArenaSimulator,
    *,
    target_ids: dict[str, int],
    previous_cube_positions: dict[int, Point] | None = None,
) -> tuple[Incident, ...]:
    """Audits nominal bodies and cubes independently of planner feasibility claims."""
    previous = previous_cube_positions or {
        cube.cube_id: (cube.x_m, cube.y_m) for cube in arena.cubes
    }
    incidents = _body_incidents(arena, target_ids=target_ids)
    incidents.extend(_cube_incidents(arena.cubes, previous))
    incidents.extend(_motion_incidents(arena, target_ids))
    incidents.extend(
        Incident(IncidentKind.CONTACT_MODEL_VIOLATION, item.robot_name, item.cube_id)
        for item in arena.contact_model_violations
    )
    return tuple(incidents)


def _own_color(robot_name: str) -> CubeColor | None:
    if robot_name == RobotName.PHINEAS.value:
        return CubeColor.BLUE
    if robot_name == RobotName.FERB.value:
        return CubeColor.YELLOW
    return None


def _body_incidents(arena: ArenaSimulator, *, target_ids: dict[str, int]) -> list[Incident]:
    incidents = []
    for name, pose in arena.robots.items():
        if not all(inside_arena(corner) for corner in chassis_corners(pose)):
            incidents.append(Incident(IncidentKind.ROBOT_BORDER, robot_name=name))
        for cube in arena.cubes:
            if chassis_overlaps_cube(pose, (cube.x_m, cube.y_m)):
                if cube.color == _own_color(name):
                    kind = (
                        IncidentKind.TARGET_BODY_PENETRATION
                        if cube.cube_id == target_ids.get(name)
                        else IncidentKind.NON_TARGET_BODY_CONTACT
                    )
                else:
                    kind = (
                        IncidentKind.RED_BODY_CONTACT
                        if cube.color == CubeColor.RED
                        else IncidentKind.WRONG_COLOR_BODY_CONTACT
                    )
                incidents.append(Incident(kind, robot_name=name, cube_id=cube.cube_id))
    for first, second in combinations(arena.robots, 2):
        if chassis_overlap(arena.robots[first], arena.robots[second]):
            incidents.append(Incident(IncidentKind.ROBOT_PAIR_CONTACT, robot_name=first))
    return incidents


def _cube_incidents(cubes: list[SimCube], previous: dict[int, Point]) -> list[Incident]:
    incidents = []
    for cube in cubes:
        corners = (
            (cube.x_m + dx, cube.y_m + dy)
            for dx, dy in (
                (-CUBE_HALF_SIDE_M, -CUBE_HALF_SIDE_M),
                (-CUBE_HALF_SIDE_M, CUBE_HALF_SIDE_M),
                (CUBE_HALF_SIDE_M, -CUBE_HALF_SIDE_M),
                (CUBE_HALF_SIDE_M, CUBE_HALF_SIDE_M),
            )
        )
        if not all(inside_arena(corner) for corner in corners):
            incidents.append(Incident(IncidentKind.CUBE_BORDER, cube_id=cube.cube_id))
    for first, second in combinations(cubes, 2):
        if _swept_cube_contact(first, second, previous):
            incidents.append(
                Incident(
                    IncidentKind.CUBE_PAIR_CONTACT, cube_id=first.cube_id, other_id=second.cube_id
                )
            )
    return incidents


def _swept_cube_contact(first: SimCube, second: SimCube, previous: dict[int, Point]) -> bool:
    first_old = previous.get(first.cube_id, (first.x_m, first.y_m))
    second_old = previous.get(second.cube_id, (second.x_m, second.y_m))
    start = (first_old[0] - second_old[0], first_old[1] - second_old[1])
    end = (first.x_m - second.x_m, first.y_m - second.y_m)
    earliest, latest = 0.0, 1.0
    for old, new in zip(start, end, strict=True):
        delta = new - old
        if delta == 0:
            if abs(old) >= CUBE_CONTACT_SPAN_M:
                return False
            continue
        enter = (-CUBE_CONTACT_SPAN_M - old) / delta
        leave = (CUBE_CONTACT_SPAN_M - old) / delta
        earliest = max(earliest, min(enter, leave))
        latest = min(latest, max(enter, leave))
        if earliest > latest:
            return False
    return earliest <= latest


def _motion_incidents(arena: ArenaSimulator, target_ids: dict[str, int]) -> list[Incident]:
    incidents = []
    cubes = {cube.cube_id: cube for cube in arena.cubes}
    for motion in arena.cube_motion_events:
        cube = cubes[motion.cube_id]
        kinds = []
        if cube.color == CubeColor.RED:
            kinds.append(IncidentKind.RED_DISPLACEMENT)
        if cube.color != _own_color(motion.robot_name):
            kinds.append(IncidentKind.WRONG_COLOR_DISPLACEMENT)
        if cube.cube_id != target_ids.get(motion.robot_name):
            kinds.append(IncidentKind.NON_TARGET_DISPLACEMENT)
        incidents.extend(
            Incident(kind, robot_name=motion.robot_name, cube_id=cube.cube_id) for kind in kinds
        )
    return incidents
