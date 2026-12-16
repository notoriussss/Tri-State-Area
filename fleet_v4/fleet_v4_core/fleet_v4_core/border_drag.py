"""Touch-and-turn maneuver that drags a cube off the border with one scoop wing.

A cube too close to the tape cannot be pushed from behind, because the robot does not fit there.
The robot can still face the border, place the cube beside one wing and turn in place: the wing
sweeps the cube inward and leaves it in the scoop, with the robot heading along the border.
"""

import math
from dataclasses import dataclass

from fleet_v4_core.arena_map import turn_clearance_m
from fleet_v4_core.constants import (
    BORDER_DRAG_BLOCKED_TOL_M,
    BORDER_DRAG_CUBE_OFFSET_M,
    BORDER_DRAG_ENTRY_TOL_M,
    BORDER_DRAG_FINAL_TILT_RAD,
    BORDER_DRAG_HEADING_TOL_RAD,
    BORDER_DRAG_LATERAL_TOL_M,
    BORDER_DRAG_MAX_CUBE_GAP_M,
    BORDER_DRAG_MIN_CUBE_GAP_M,
    BORDER_DRAG_MIN_ENTRY_M,
    BORDER_DRAG_PIVOT_SLACK_M,
    BORDER_DRAG_SPEED_MPS,
    BORDER_DRAG_START_TILT_RAD,
    BORDER_DRAG_TURN_RADPS,
    QUARTER_TURN_RAD,
    STANDOFF_TURN_GAP_M,
    BorderDragPhase,
)
from fleet_v4_core.footprint_guard import can_pivot_safely, guard_arena_footprint
from fleet_v4_core.math_utils import wrap_angle
from fleet_v4_core.motion import (
    pure_strafe,
    pure_straight,
    pure_turn,
)
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    ArenaMapConfig,
    Point2D,
    Pose2D,
    VelocityCmd,
)


@dataclass(frozen=True)
class BorderDragPlan:
    """Poses of one touch-and-turn maneuver in the arena frame."""

    entry_pose: Pose2D
    pivot_pose: Pose2D
    final_theta_rad: float

    @property
    def turn_rad(self) -> float:
        """Returns the signed turn made at the pivot pose, in radians."""
        return wrap_angle(self.final_theta_rad - self.pivot_pose.theta_rad)


def cube_border_gap_m(cube_xy: Point2D, config: ArenaMapConfig) -> float:
    """Returns the distance from a cube center to the closest draggable border, in meters.

    The right border is left out because it holds the delivery zone.
    """
    return min(
        cube_xy[0],
        cube_xy[1],
        config.height_m - cube_xy[1],
    )


def plan_border_drag(
    cube_xy: Point2D,
    *,
    red_cubes_xy: tuple[Point2D, ...] = (),
    peer_pose: Pose2D | None = None,
    config: ArenaMapConfig | None = None,
) -> BorderDragPlan | None:
    """Plans a touch-and-turn maneuver for a cube next to the left, top, or bottom border.

    Args:
        cube_xy: Cube center in the arena frame (meters).
        red_cubes_xy: Red cube centers in the arena frame (meters).
        peer_pose: Peer robot pose, or ``None``.
        config: Arena bounds, margins, and robot geometry.

    Returns:
        The first free plan, preferring to end facing the delivery side, or ``None``.
    """
    cfg = config or ArenaMapConfig()
    gap_m = cube_border_gap_m(cube_xy, cfg)
    if not BORDER_DRAG_MIN_CUBE_GAP_M <= gap_m <= BORDER_DRAG_MAX_CUBE_GAP_M:
        return None

    if gap_m == cube_xy[1]:
        outward_rad = -QUARTER_TURN_RAD
        turn_signs = (1.0, -1.0)
    elif gap_m == cube_xy[0]:
        outward_rad = math.pi
        turn_signs = (1.0, -1.0) if cube_xy[1] > cfg.height_m / 2.0 else (-1.0, 1.0)
    else:
        outward_rad = QUARTER_TURN_RAD
        turn_signs = (-1.0, 1.0)

    for turn_sign in turn_signs:
        plan = _build_plan(
            cube_xy,
            outward_rad=outward_rad,
            turn_sign=turn_sign,
            config=cfg,
        )
        is_free = can_pivot_safely(
            plan.pivot_pose,
            red_cubes_xy=red_cubes_xy,
            peer_pose=peer_pose,
            turn_delta_rad=plan.turn_rad,
            config=cfg,
        ) and can_pivot_safely(
            plan.entry_pose,
            red_cubes_xy=red_cubes_xy,
            peer_pose=peer_pose,
            turn_delta_rad=0.0,
            config=cfg,
        )
        if is_free:
            return plan
    return None


def _build_plan(
    cube_xy: Point2D,
    *,
    outward_rad: float,
    turn_sign: float,
    config: ArenaMapConfig,
) -> BorderDragPlan:
    theta_rad = wrap_angle(outward_rad + turn_sign * BORDER_DRAG_START_TILT_RAD)
    cos_t = math.cos(theta_rad)
    sin_t = math.sin(theta_rad)
    # The wing that turns toward the border needs the whole sweep radius in front of it.
    pivot_gap_m = (
        config.geometry.scoop_sweep_radius_m + config.border_stop_m + BORDER_DRAG_PIVOT_SLACK_M
    )
    # The cube rests beside the trailing wing, which is the right one when turning left.
    left_m = -turn_sign * BORDER_DRAG_CUBE_OFFSET_M
    outward_from_left = -left_m * math.sin(theta_rad - outward_rad)
    ahead_m = (
        pivot_gap_m - cube_border_gap_m(cube_xy, config) - outward_from_left
    ) / math.cos(theta_rad - outward_rad)
    pivot = Pose2D(
        cube_xy[0] - ahead_m * cos_t + left_m * sin_t,
        cube_xy[1] - ahead_m * sin_t - left_m * cos_t,
        theta_rad,
    )
    entry_m = max(
        BORDER_DRAG_MIN_ENTRY_M,
        turn_clearance_m(config) + STANDOFF_TURN_GAP_M - ahead_m,
    )
    return BorderDragPlan(
        entry_pose=Pose2D(
            pivot.x_m - entry_m * cos_t,
            pivot.y_m - entry_m * sin_t,
            theta_rad,
        ),
        pivot_pose=pivot,
        final_theta_rad=wrap_angle(
            outward_rad + turn_sign * (QUARTER_TURN_RAD + BORDER_DRAG_FINAL_TILT_RAD)
        ),
    )


def compute_border_drag_cmd(
    own_pose: Pose2D,
    plan: BorderDragPlan,
    phase: BorderDragPhase,
    *,
    config: ArenaMapConfig | None = None,
) -> tuple[VelocityCmd, BorderDragPhase]:
    """Returns the next command and phase once the robot has reached the entry pose.

    Args:
        own_pose: Robot pose in the arena frame (meters, radians).
        plan: Maneuver being executed.
        phase: Current phase; anything but ``ENTER`` means the turn has started.
        config: Arena bounds, margins, and robot geometry.

    Returns:
        Body-frame command and the phase to use on the next tick.
    """
    if phase != BorderDragPhase.ENTER:
        return _turn_step(own_pose, plan)

    pivot = plan.pivot_pose
    heading_err_rad = wrap_angle(pivot.theta_rad - own_pose.theta_rad)
    dx_m = pivot.x_m - own_pose.x_m
    dy_m = pivot.y_m - own_pose.y_m
    ahead_m = math.cos(pivot.theta_rad) * dx_m + math.sin(pivot.theta_rad) * dy_m
    left_m = -math.sin(pivot.theta_rad) * dx_m + math.cos(pivot.theta_rad) * dy_m
    if ahead_m <= BORDER_DRAG_ENTRY_TOL_M:
        return _turn_step(own_pose, plan)
    if abs(heading_err_rad) > BORDER_DRAG_HEADING_TOL_RAD:
        return pure_turn(heading_err_rad, BORDER_DRAG_TURN_RADPS), BorderDragPhase.ENTER
    if abs(left_m) > BORDER_DRAG_LATERAL_TOL_M:
        return pure_strafe(left_m, BORDER_DRAG_SPEED_MPS), BorderDragPhase.ENTER

    entry_cmd = pure_straight(BORDER_DRAG_SPEED_MPS)
    is_border_blocked = (
        guard_arena_footprint(entry_cmd, own_pose, config=config) == ZERO_VELOCITY_CMD
    )
    if is_border_blocked and ahead_m <= BORDER_DRAG_BLOCKED_TOL_M:
        # The border guard looks ahead, so it can stop the robot just short of the pivot pose.
        return _turn_step(own_pose, plan)
    return entry_cmd, BorderDragPhase.ENTER


def _turn_step(
    own_pose: Pose2D,
    plan: BorderDragPlan,
) -> tuple[VelocityCmd, BorderDragPhase]:
    turn_sign = math.copysign(1.0, plan.turn_rad)
    left_to_turn_rad = wrap_angle(plan.final_theta_rad - own_pose.theta_rad) * turn_sign
    if left_to_turn_rad <= BORDER_DRAG_HEADING_TOL_RAD:
        return ZERO_VELOCITY_CMD, BorderDragPhase.DONE
    return pure_turn(turn_sign, BORDER_DRAG_TURN_RADPS), BorderDragPhase.TURN
