"""Compare filtered immutable planning inputs without changing raw worker snapshots.

Only CubeObservation.confidence inside explicitly known query/scene fields is ignored.
WorldModel filtering must happen first: removal of an observation remains a change.
Clock normalization, freshness admission and configuration revisions belong to callers.
"""

from dataclasses import replace

from fleet_core.constants import MIN_OBSERVATION_CONFIDENCE
from fleet_core.planner_broker import (
    CooperativeHoldQuery,
    CubeTransitQuery,
    MissionQuery,
    OrientedIngressQuery,
    PlanningScene,
    ReapproachQuery,
)
from fleet_core.types import CubeObservation, RobotObservation

COMPARISON_CONFIDENCE = 1.0


def planning_semantically_equal(left: object, right: object) -> bool:
    """Ignores only known filtered cube confidence; unknown types retain exact equality.

    Original frozen objects are never mutated or returned as normalized worker inputs.
    Receipt times, pose, identity, color, cube order/removal and every other field remain
    significant. In particular, this helper grants no freshness or motion authority.
    """
    if type(left) is not type(right):
        return False
    return _comparison_copy(left) == _comparison_copy(right)


def _cubes(cubes: tuple[CubeObservation, ...]) -> tuple[CubeObservation, ...]:
    """Creates comparison-only copies without normalizing unknown observation subclasses."""
    return tuple(_cube(cube) for cube in cubes)


def _cube(cube: CubeObservation) -> CubeObservation:
    if type(cube) is CubeObservation and 0.0 <= cube.confidence <= 1.0:
        return replace(cube, confidence=COMPARISON_CONFIDENCE)
    return cube


def _comparison_copy(value: object) -> object:
    """Touches only explicitly enumerated cube-bearing fields of exact known types."""
    kind = type(value)
    if kind is PlanningScene:
        return replace(value, cubes=_cubes(value.cubes), query=_comparison_copy(value.query))
    if kind in (MissionQuery, CooperativeHoldQuery, CubeTransitQuery):
        return replace(value, cubes=_cubes(value.cubes))
    if kind is OrientedIngressQuery:
        return replace(value, target=_cube(value.target))
    if kind is ReapproachQuery:
        return replace(value, target=_cube(value.target), other_cubes=_cubes(value.other_cubes))
    return value


def current_observation_semantically_equal(left: PlanningScene, right: PlanningScene) -> bool:
    """Compares accepted robot confidence only on the opted-in current witness path.

    Callers must filter observations before capture. Identity, geometry, ordering,
    removal and invalid confidence remain significant; raw scenes are not changed.
    """

    def comparison(scene: PlanningScene) -> PlanningScene:
        robots = tuple(
            replace(robot, confidence=COMPARISON_CONFIDENCE)
            if type(robot) is RobotObservation
            and MIN_OBSERVATION_CONFIDENCE <= robot.confidence <= 1.0
            else robot
            for robot in scene.robots
        )
        return replace(scene, robots=robots)

    return planning_semantically_equal(comparison(left), comparison(right))
