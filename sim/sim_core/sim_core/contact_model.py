"""Explicit uncalibrated front-contact hypotheses for comparative simulation."""

import math
from dataclasses import dataclass
from enum import StrEnum
from typing import Protocol

from fleet_core.constants import POINT_EPSILON_M
from fleet_core.types import Pose2D, VelocityCmd

DEFAULT_SCOOP_CONTACT_DIST_M = 0.10
DEFAULT_SCOOP_HALF_WIDTH_M = 0.07
DEFAULT_SCOOP_HOLD_AHEAD_M = 0.11
DEFAULT_BUMPER_RADIUS_M = 0.095
# Conservative uncalibrated fixed attachment plane for an axis-aligned square cube.
CONTACT_ROUNDOFF_M = 1e-12
CONTACT_CHASSIS_HALF_LENGTH_M = 0.186 / 2
CONTACT_CUBE_HALF_SIDE_M = 0.025 / 2
CONSERVATIVE_CONTACT_PLANE_M = max(
    DEFAULT_SCOOP_HOLD_AHEAD_M,
    CONTACT_CHASSIS_HALF_LENGTH_M + math.sqrt(2) * CONTACT_CUBE_HALF_SIDE_M + CONTACT_ROUNDOFF_M,
)


class ContactModel(StrEnum):
    """Names alternative contact assumptions, none established as physical truth."""

    BASELINE = "baseline"
    RELEASE_PUSH = "release_push"
    RETAINED_FRONT = "retained_front"


class MutableCube(Protocol):
    """Describes the mutable coordinates needed by contact hypotheses."""

    cube_id: int
    x_m: float
    y_m: float


@dataclass(frozen=True)
class CubeMotion:
    """Records a cube displacement caused by a named robot within one step."""

    robot_name: str
    cube_id: int
    dx_m: float
    dy_m: float


@dataclass(frozen=True)
class ContactModelViolation:
    """Identifies geometry unsupported by the selected contact hypothesis."""

    robot_name: str
    cube_id: int
    reason: str


def _coordinates(pose: Pose2D, cube: MutableCube) -> tuple[float, float]:
    dx_m, dy_m = cube.x_m - pose.x_m, cube.y_m - pose.y_m
    cosine, sine = math.cos(pose.theta_rad), math.sin(pose.theta_rad)
    return cosine * dx_m + sine * dy_m, -sine * dx_m + cosine * dy_m


def _unilateral_push(
    previous: Pose2D,
    current: Pose2D,
    cubes: list[MutableCube],
    *,
    robot_name: str,
) -> list[ContactModelViolation]:
    """Resolves one fixed-heading compressive contact without outward depenetration."""
    heading_delta = current.theta_rad - previous.theta_rad
    if abs(math.atan2(math.sin(heading_delta), math.cos(heading_delta))) > CONTACT_ROUNDOFF_M:
        return []
    advance_m = math.cos(previous.theta_rad) * (current.x_m - previous.x_m) + math.sin(
        previous.theta_rad
    ) * (current.y_m - previous.y_m)
    if advance_m <= 0:
        return []
    candidates = []
    violations = []
    for cube in cubes:
        old_ahead, old_lateral = _coordinates(previous, cube)
        new_ahead, new_lateral = _coordinates(current, cube)
        if abs(new_lateral) > DEFAULT_SCOOP_HALF_WIDTH_M or new_ahead < 0:
            continue
        if 0 <= old_ahead < CONSERVATIVE_CONTACT_PLANE_M - CONTACT_ROUNDOFF_M:
            violations.append(
                ContactModelViolation(robot_name, cube.cube_id, "preexisting_front_penetration")
            )
            continue
        penetration_m = CONSERVATIVE_CONTACT_PLANE_M - new_ahead
        if (
            abs(old_lateral) <= DEFAULT_SCOOP_HALF_WIDTH_M
            and 0 < penetration_m <= advance_m + CONTACT_ROUNDOFF_M
        ):
            candidates.append((abs(new_lateral), cube.cube_id, cube, penetration_m))
    if candidates:
        _, _, cube, penetration_m = min(candidates, key=lambda candidate: candidate[:2])
        cube.x_m += penetration_m * math.cos(current.theta_rad)
        cube.y_m += penetration_m * math.sin(current.theta_rad)
    return violations


class ContactResolver:
    """Applies one-cube front contact without target/color knowledge or force claims."""

    def __init__(self, model: ContactModel) -> None:
        """Initializes an explicitly selected non-baseline hypothesis."""
        self.model = model
        self._held: dict[str, tuple[int, float]] = {}
        self._violations: list[ContactModelViolation] = []

    @property
    def held_cube_ids(self) -> dict[str, int]:
        """Returns a copy of retained-cube ownership for independent auditing."""
        return {robot: item[0] for robot, item in self._held.items()}

    def release(self, robot_name: str) -> None:
        """Releases the retained cube at its current world location."""
        self._held.pop(robot_name, None)

    def resolve(
        self,
        robot_name: str,
        pose: Pose2D,
        command: VelocityCmd,
        *,
        cubes: list[MutableCube],
        previous_pose: Pose2D,
    ) -> None:
        """Moves a contacted cube under the selected hypothesis, in arena meters.

        Reverse always releases. Release-push excludes rotation-only and pulling contacts.
        Retained-front keeps one contacted cube through lateral motion and in-place rotation.
        Neither hypothesis resolves cube-cube forces; such overlap must fail the audit.
        """
        if self.model == ContactModel.RELEASE_PUSH:
            self._violations.extend(
                _unilateral_push(
                    previous_pose,
                    pose,
                    cubes,
                    robot_name=robot_name,
                )
            )
            return
        if command.vx_mps < -POINT_EPSILON_M:
            self.release(robot_name)
            return
        if self._continue_retention(robot_name, pose, previous_pose=previous_pose, cubes=cubes):
            return
        unavailable = set(self.held_cube_ids.values())
        candidates = [cube for cube in cubes if cube.cube_id not in unavailable]
        before = {cube.cube_id: (cube.x_m, cube.y_m) for cube in candidates}
        self._violations.extend(
            _unilateral_push(previous_pose, pose, candidates, robot_name=robot_name)
        )
        for cube in candidates:
            if before[cube.cube_id] != (cube.x_m, cube.y_m):
                _, lateral_m = _coordinates(pose, cube)
                self._held[robot_name] = (cube.cube_id, lateral_m)
                break

    def pop_violations(self) -> tuple[ContactModelViolation, ...]:
        """Returns and clears explicit model-invalid contacts from the latest resolve call."""
        result = tuple(self._violations)
        self._violations.clear()
        return result

    def _continue_retention(
        self,
        robot_name: str,
        pose: Pose2D,
        *,
        previous_pose: Pose2D,
        cubes: list[MutableCube],
    ) -> bool:
        held = self._held.get(robot_name)
        if held is None:
            return False
        cube = next((item for item in cubes if item.cube_id == held[0]), None)
        if cube is not None:
            ahead_m, lateral_m = _coordinates(previous_pose, cube)
            if (
                abs(ahead_m - CONSERVATIVE_CONTACT_PLANE_M) > CONTACT_ROUNDOFF_M
                or abs(lateral_m - held[1]) > CONTACT_ROUNDOFF_M
            ):
                self.release(robot_name)
                self._violations.append(
                    ContactModelViolation(robot_name, cube.cube_id, "inconsistent_retained_pose")
                )
                return True
            self._place(cube, pose, lateral_m=held[1])
            return True
        self.release(robot_name)
        return False

    @staticmethod
    def _place(cube: MutableCube, pose: Pose2D, *, lateral_m: float) -> None:
        cos_theta = math.cos(pose.theta_rad)
        sin_theta = math.sin(pose.theta_rad)
        cube.x_m = pose.x_m + CONSERVATIVE_CONTACT_PLANE_M * cos_theta - lateral_m * sin_theta
        cube.y_m = pose.y_m + CONSERVATIVE_CONTACT_PLANE_M * sin_theta + lateral_m * cos_theta
