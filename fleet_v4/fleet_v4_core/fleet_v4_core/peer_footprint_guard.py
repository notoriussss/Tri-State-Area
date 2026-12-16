"""Keeps both robot outlines, scoops included, from touching each other.

A circle around the pose cannot protect the scoops: the body reaches about as far behind the pose
as the scoop does ahead of it, so a scoop can touch the rear of the peer while the centers still
look far apart. This guard compares the real rectangles of both robots instead, and it runs last,
so evasions, retreats, and leaving the delivery zone are covered as well.
"""

import logging
import math
from dataclasses import dataclass, field

from fleet_v4_core.constants import (
    PEER_FOOTPRINT_LOOKAHEAD_S,
    PEER_FOOTPRINT_SLOW_GAP_M,
    PEER_FOOTPRINT_SLOW_SCALE,
    PEER_FOOTPRINT_STOP_GAP_M,
    PEER_GAP_IMPROVEMENT_M,
    PEER_MIN_USEFUL_SPEED_MPS,
    PEER_STEP_AWAY_CARRYING_DELAY_S,
    PEER_STEP_AWAY_DELAY_S,
    PEER_STEP_AWAY_LOOKAHEAD_S,
    PEER_STEP_AWAY_MIN_GAIN_M,
    PEER_STEP_AWAY_SPEED_MPS,
    ObstacleKind,
    ObstacleLevel,
    PlannerState,
)
from fleet_v4_core.footprint_guard import (
    guard_arena_footprint,
    guard_red_footprint,
    predict_pose_after,
)
from fleet_v4_core.math_utils import wrap_angle
from fleet_v4_core.obstacle_guard import GuardDecision
from fleet_v4_core.robot_geometry import MODEL_GEOMETRY, RobotGeometry
from fleet_v4_core.types import (
    ZERO_VELOCITY_CMD,
    ArenaMapConfig,
    Point2D,
    Pose2D,
    VelocityCmd,
)

LOGGER = logging.getLogger(__name__)

Quad = tuple[Point2D, Point2D, Point2D, Point2D]

CARRYING_STATES: frozenset[PlannerState] = frozenset(
    {
        PlannerState.PUSH,
        PlannerState.STRAFE_ALIGN,
        PlannerState.PIVOT_ALIGN,
        PlannerState.REQUEST_ZONE,
    }
)
# Stepping aside inside the delivery notch would hit the tape or the delivered cubes.
HOLD_ONLY_STATES: frozenset[PlannerState] = frozenset(
    {
        PlannerState.DELIVER,
        PlannerState.LEAVE,
    }
)


@dataclass(frozen=True)
class PeerFootprintGuardConfig:
    """Outlines, gaps, and look-ahead time used to keep the robots apart."""

    peer_geometry: RobotGeometry = MODEL_GEOMETRY
    arena: ArenaMapConfig = field(default_factory=ArenaMapConfig)
    stop_gap_m: float = PEER_FOOTPRINT_STOP_GAP_M
    slow_gap_m: float = PEER_FOOTPRINT_SLOW_GAP_M
    lookahead_s: float = PEER_FOOTPRINT_LOOKAHEAD_S


def peer_footprint_gap_m(
    own_pose: Pose2D,
    peer_pose: Pose2D,
    *,
    own_geometry: RobotGeometry = MODEL_GEOMETRY,
    peer_geometry: RobotGeometry = MODEL_GEOMETRY,
) -> float:
    """Returns the gap between both robot outlines, scoops included.

    Args:
        own_pose: Own pose in the arena frame (meters, radians).
        peer_pose: Peer pose in the arena frame (meters, radians).
        own_geometry: Body and scoop dimensions of this robot.
        peer_geometry: Body and scoop dimensions of the peer.

    Returns:
        Gap in meters. Robots clearly out of reach get a lower bound of it, and overlapping
        outlines get zero or a negative value that grows as the centers separate.
    """
    center_dist_m = math.hypot(
        peer_pose.x_m - own_pose.x_m,
        peer_pose.y_m - own_pose.y_m,
    )
    reach_gap_m = center_dist_m - _reach_m(own_geometry) - _reach_m(peer_geometry)
    if reach_gap_m >= PEER_FOOTPRINT_SLOW_GAP_M:
        return reach_gap_m

    own_quads = _outline_quads(own_pose, own_geometry)
    peer_quads = _outline_quads(peer_pose, peer_geometry)
    gap_m = min(_quad_gap_m(own, peer) for own in own_quads for peer in peer_quads)
    return gap_m if gap_m > 0.0 else min(reach_gap_m, 0.0)


class PeerFootprintGuard:
    """Stops motion that would bring this robot's outline too close to the peer's."""

    def __init__(self, config: PeerFootprintGuardConfig | None = None) -> None:
        """Initializes with no active blocked timer."""
        self._config = config or PeerFootprintGuardConfig()
        self._blocked_since_s: float | None = None

    def reset(self) -> None:
        """Clears the blocked timer."""
        self._blocked_since_s = None

    def filter(
        self,
        cmd: VelocityCmd,
        *,
        now_s: float,
        own_pose: Pose2D | None,
        peer_pose: Pose2D | None,
        own_state: PlannerState,
        red_cubes_xy: tuple[Point2D, ...] = (),
        can_step_away: bool = True,
    ) -> GuardDecision | None:
        """Filters the last command before the motors against the peer outline.

        Args:
            cmd: Body-frame command already accepted by every other guard (m/s, rad/s).
            now_s: Local monotonic time in seconds.
            own_pose: Own pose in the arena frame, or ``None`` if unavailable.
            peer_pose: Peer pose in the arena frame, or ``None`` if unavailable.
            own_state: Current planner state, which decides how long to wait before stepping away.
            red_cubes_xy: Red cube centers in the arena frame (meters).
            can_step_away: Whether a blocked robot may move on its own to make room.

        Returns:
            The safe command with its diagnostics, or ``None`` when ``cmd`` needs no change.
        """
        if own_pose is None or peer_pose is None:
            self.reset()
            return None
        if cmd == ZERO_VELOCITY_CMD:
            return None

        safe_cmd = self._best_allowed_cmd(cmd, own_pose, peer_pose=peer_pose)
        if safe_cmd is not None:
            self.reset()
            if safe_cmd == cmd:
                return None
            return _decision(safe_cmd, own_pose, peer_pose=peer_pose, is_retreating=False)

        is_carrying = own_state in CARRYING_STATES
        step_cmd = ZERO_VELOCITY_CMD
        has_waited = self._has_waited(now_s, is_carrying=is_carrying)
        if can_step_away and has_waited and own_state not in HOLD_ONLY_STATES:
            step_cmd = self._step_away_cmd(
                own_pose,
                peer_pose,
                red_cubes_xy=red_cubes_xy,
                is_carrying=is_carrying,
            )
        return _decision(
            step_cmd,
            own_pose,
            peer_pose=peer_pose,
            is_retreating=step_cmd != ZERO_VELOCITY_CMD,
        )

    def _has_waited(self, now_s: float, *, is_carrying: bool) -> bool:
        """Starts the blocked timer if needed and returns True once the robot may make room."""
        if self._blocked_since_s is None:
            self._blocked_since_s = now_s
            LOGGER.info("Holding to keep the scoops clear of the peer robot.")
        delay_s = PEER_STEP_AWAY_CARRYING_DELAY_S if is_carrying else PEER_STEP_AWAY_DELAY_S
        return now_s - self._blocked_since_s >= delay_s

    def _gap_m(self, own_pose: Pose2D, peer_pose: Pose2D) -> float:
        return peer_footprint_gap_m(
            own_pose,
            peer_pose,
            own_geometry=self._config.arena.geometry,
            peer_geometry=self._config.peer_geometry,
        )

    def _predicted_gap_m(
        self,
        cmd: VelocityCmd,
        own_pose: Pose2D,
        *,
        peer_pose: Pose2D,
    ) -> float:
        # The middle of the step is checked too, because a turning wing can swing past the peer.
        return min(
            self._gap_m(
                predict_pose_after(own_pose, cmd, duration_s),
                peer_pose,
            )
            for duration_s in (self._config.lookahead_s / 2.0, self._config.lookahead_s)
        )

    def _best_allowed_cmd(
        self,
        cmd: VelocityCmd,
        own_pose: Pose2D,
        *,
        peer_pose: Pose2D,
    ) -> VelocityCmd | None:
        """Returns the command, or the straight part of it that keeps the robots apart."""
        gap_m = self._gap_m(own_pose, peer_pose)
        for candidate in (
            cmd,
            VelocityCmd(cmd.vx_mps, 0.0, 0.0),
            VelocityCmd(0.0, cmd.vy_mps, 0.0),
        ):
            speed_mps = math.hypot(candidate.vx_mps, candidate.vy_mps)
            if candidate != cmd and speed_mps < PEER_MIN_USEFUL_SPEED_MPS:
                continue
            next_gap_m = self._predicted_gap_m(candidate, own_pose, peer_pose=peer_pose)
            is_separating = next_gap_m > gap_m + PEER_GAP_IMPROVEMENT_M
            if next_gap_m < self._config.stop_gap_m and not is_separating:
                continue
            if gap_m >= self._config.slow_gap_m or next_gap_m >= gap_m:
                return candidate
            return VelocityCmd(
                candidate.vx_mps * PEER_FOOTPRINT_SLOW_SCALE,
                candidate.vy_mps * PEER_FOOTPRINT_SLOW_SCALE,
                candidate.wz_radps,
            )
        return None

    def _step_away_cmd(
        self,
        own_pose: Pose2D,
        peer_pose: Pose2D,
        *,
        red_cubes_xy: tuple[Point2D, ...],
        is_carrying: bool,
    ) -> VelocityCmd:
        """Returns the single-axis step that best widens the gap without touching anything else."""
        speed_mps = PEER_STEP_AWAY_SPEED_MPS
        steps = [
            VelocityCmd(-speed_mps, 0.0, 0.0),
            VelocityCmd(0.0, speed_mps, 0.0),
            VelocityCmd(0.0, -speed_mps, 0.0),
        ]
        if not is_carrying:
            steps.append(VelocityCmd(speed_mps, 0.0, 0.0))

        arena = self._config.arena
        best_cmd = ZERO_VELOCITY_CMD
        best_gap_m = self._gap_m(own_pose, peer_pose) + PEER_STEP_AWAY_MIN_GAIN_M
        for step in steps:
            red_safe_step = guard_red_footprint(
                step,
                own_pose,
                red_cubes_xy=red_cubes_xy,
                geometry=arena.geometry,
            )
            safe_step = guard_arena_footprint(red_safe_step, own_pose, config=arena)
            if red_safe_step != step or safe_step == ZERO_VELOCITY_CMD:
                continue
            next_pose = predict_pose_after(own_pose, step, PEER_STEP_AWAY_LOOKAHEAD_S)
            next_gap_m = self._gap_m(next_pose, peer_pose)
            if next_gap_m > best_gap_m:
                best_cmd = safe_step
                best_gap_m = next_gap_m
        return best_cmd


def _decision(
    cmd: VelocityCmd,
    own_pose: Pose2D,
    *,
    peer_pose: Pose2D,
    is_retreating: bool,
) -> GuardDecision:
    dx_m = peer_pose.x_m - own_pose.x_m
    dy_m = peer_pose.y_m - own_pose.y_m
    is_moving = cmd != ZERO_VELOCITY_CMD and not is_retreating
    return GuardDecision(
        cmd=cmd,
        level=ObstacleLevel.SLOW if is_moving else ObstacleLevel.STOP,
        nearest_kind=ObstacleKind.ROBOT.value,
        nearest_dist_m=math.hypot(dx_m, dy_m),
        nearest_bearing_rad=wrap_angle(math.atan2(dy_m, dx_m) - own_pose.theta_rad),
        is_retreating=is_retreating,
    )


def _reach_m(geometry: RobotGeometry) -> float:
    """Returns the farthest outline corner from the pose, in meters."""
    half_width_m = geometry.body_width_m / 2.0
    return max(
        math.hypot(geometry.rear_reach_m, half_width_m),
        math.hypot(geometry.body_front_x_m, half_width_m),
        geometry.scoop_sweep_radius_m,
    )


def _outline_quads(pose: Pose2D, geometry: RobotGeometry) -> tuple[Quad, Quad]:
    """Returns the body and scoop rectangles in the arena frame, counterclockwise."""
    return (
        _rectangle(
            pose,
            rear_x_m=-geometry.rear_reach_m,
            front_x_m=geometry.body_front_x_m,
            half_width_m=geometry.body_width_m / 2.0,
        ),
        _rectangle(
            pose,
            rear_x_m=geometry.body_front_x_m,
            front_x_m=geometry.scoop_tip_x_m,
            half_width_m=geometry.scoop_width_m / 2.0,
        ),
    )


def _rectangle(
    pose: Pose2D,
    *,
    rear_x_m: float,
    front_x_m: float,
    half_width_m: float,
) -> Quad:
    cos_t = math.cos(pose.theta_rad)
    sin_t = math.sin(pose.theta_rad)

    def to_arena(ahead_m: float, left_m: float) -> Point2D:
        return (
            pose.x_m + ahead_m * cos_t - left_m * sin_t,
            pose.y_m + ahead_m * sin_t + left_m * cos_t,
        )

    return (
        to_arena(rear_x_m, -half_width_m),
        to_arena(front_x_m, -half_width_m),
        to_arena(front_x_m, half_width_m),
        to_arena(rear_x_m, half_width_m),
    )


def _edges(quad: Quad) -> tuple[tuple[Point2D, Point2D], ...]:
    return tuple(
        zip(
            quad,
            quad[1:] + quad[:1],
            strict=True,
        )
    )


def _quad_gap_m(first: Quad, second: Quad) -> float:
    """Returns the distance between two rectangles, or zero when they overlap."""
    if not _has_separating_edge(first, second) and not _has_separating_edge(second, first):
        return 0.0
    return min(
        _point_segment_distance_m(point, edge)
        for points, other in ((first, second), (second, first))
        for point in points
        for edge in _edges(other)
    )


def _has_separating_edge(quad: Quad, other: Quad) -> bool:
    """Returns True when one edge of ``quad`` leaves all of ``other`` on its outer side."""
    return any(
        all(
            (end[0] - start[0]) * (point[1] - start[1])
            < (end[1] - start[1]) * (point[0] - start[0])
            for point in other
        )
        for start, end in _edges(quad)
    )


def _point_segment_distance_m(point: Point2D, edge: tuple[Point2D, Point2D]) -> float:
    (start_x_m, start_y_m), (end_x_m, end_y_m) = edge
    along_x_m = end_x_m - start_x_m
    along_y_m = end_y_m - start_y_m
    offset_x_m = point[0] - start_x_m
    offset_y_m = point[1] - start_y_m
    projection = offset_x_m * along_x_m + offset_y_m * along_y_m
    ratio = min(1.0, max(0.0, projection / (along_x_m**2 + along_y_m**2)))
    return math.hypot(
        offset_x_m - ratio * along_x_m,
        offset_y_m - ratio * along_y_m,
    )
