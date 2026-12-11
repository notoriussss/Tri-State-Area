"""Control-owned observed cursor for immutable release/reapproach proposals.

This module executes no search and grants no contact or hardware authority.
The caller must apply the universal runtime guards to every returned command.
"""

import math
from dataclasses import dataclass, replace

from fleet_core.constants import DEFAULT_SCOOP_MAX_AHEAD_M
from fleet_core.controller import ControllerConfig, compute_go_to_pose, is_at_pose, ramp_velocity
from fleet_core.math_utils import wrap_angle
from fleet_core.reapproach_transition import (
    ReapproachKind,
    ReapproachPlan,
    is_reapproach_leg_safe,
)
from fleet_core.types import ZERO_VELOCITY_CMD, CubeObservation, Pose2D, VelocityCmd


@dataclass(frozen=True)
class ReapproachStep:
    """Reports current intended leg and observed completion, never motion authorization."""

    cmd: VelocityCmd
    target: Pose2D
    path: tuple[tuple[float, float], ...]
    complete: bool = False
    needs_replan: bool = False


class ReapproachCursor:
    """Retains one accepted phase sequence across actual own-pose changes."""

    def __init__(
        self,
        plan: ReapproachPlan,
        *,
        target: CubeObservation,
        reserve_m: float,
        release_ahead_m: float = DEFAULT_SCOOP_MAX_AHEAD_M,
    ) -> None:
        """Starts at the first phase with no commanded or observed progress."""
        self.plan = plan
        self.target = target
        self.reserve_m = reserve_m
        self.release_ahead_m = release_ahead_m
        self.stage_index = 0
        self.waypoint_index = 0
        self.release_completed = False
        self._last_cmd = ZERO_VELOCITY_CMD

    @property
    def phase(self) -> ReapproachKind:
        """Returns the current explicit maneuver phase."""
        return self.plan.stages[self.stage_index].kind

    def reset_motion(self) -> None:
        """Pauses acceleration history without pretending observed progress."""
        self._last_cmd = ZERO_VELOCITY_CMD

    def step(
        self,
        pose: Pose2D,
        *,
        target: CubeObservation,
        other_cubes: tuple[CubeObservation, ...],
        peer_obstacles: tuple[tuple[float, float, float], ...],
        dt_s: float,
        config: ControllerConfig,
    ) -> ReapproachStep:
        """Revalidates the whole current leg and advances only from observed arrival."""
        stage = self.plan.stages[self.stage_index]
        goal = stage.waypoints[self.waypoint_index]
        if (
            replace(target, confidence=self.target.confidence) != self.target
            or not math.isfinite(dt_s)
            or dt_s <= 0
        ):
            return self._hold(pose, goal, needs_replan=True)
        rotation = self.phase == ReapproachKind.ROTATE
        if not rotation and abs(wrap_angle(goal.theta_rad - pose.theta_rad)) > (
            config.angle_deadband_rad
        ):
            return self._hold(pose, goal, needs_replan=True)
        actual_goal = self._actual_goal(pose, goal)
        if not is_reapproach_leg_safe(
            pose,
            actual_goal,
            kind=self.phase,
            target=target,
            other_cubes=other_cubes,
            peer_obstacles=peer_obstacles,
            reserve_m=self.reserve_m,
        ):
            return self._hold(pose, actual_goal, needs_replan=True)
        precision = (
            replace(config, pos_deadband_m=0.0)
            if (self.phase == ReapproachKind.BACKOFF)
            else config
        )
        if self._arrived(pose, actual_goal, config):
            handoff = self._handoff_config(
                pose,
                actual_goal,
                config=config,
                target=target,
                other_cubes=other_cubes,
                peer_obstacles=peer_obstacles,
            )
            if handoff is None:
                return self._hold(pose, actual_goal, needs_replan=True)
            if handoff == config:
                return self._advance_observed(pose, actual_goal)
            precision = handoff
        cmd = self._command(pose, actual_goal, dt_s=dt_s, config=precision)
        self._last_cmd = cmd
        return ReapproachStep(
            cmd,
            actual_goal,
            ((pose.x_m, pose.y_m), (actual_goal.x_m, actual_goal.y_m)),
        )

    def _backoff_progress(self, pose: Pose2D) -> tuple[float, float]:
        stage = self.plan.stages[0]
        start, end = stage.start, stage.waypoints[-1]
        length = math.hypot(end.x_m - start.x_m, end.y_m - start.y_m)
        projected = -(pose.x_m - start.x_m) * math.cos(start.theta_rad) - (
            pose.y_m - start.y_m
        ) * math.sin(start.theta_rad)
        return length, projected

    def _actual_goal(self, pose: Pose2D, goal: Pose2D) -> Pose2D:
        if self.phase == ReapproachKind.ROTATE:
            return Pose2D(pose.x_m, pose.y_m, goal.theta_rad)
        if self.phase == ReapproachKind.BACKOFF:
            length, projected = self._backoff_progress(pose)
            remaining = max(0.0, length - projected)
            return Pose2D(
                pose.x_m - remaining * math.cos(pose.theta_rad),
                pose.y_m - remaining * math.sin(pose.theta_rad),
                pose.theta_rad,
            )
        return replace(goal, theta_rad=pose.theta_rad)

    def _handoff_config(
        self,
        pose: Pose2D,
        goal: Pose2D,
        *,
        config: ControllerConfig,
        target: CubeObservation,
        other_cubes: tuple[CubeObservation, ...],
        peer_obstacles: tuple[tuple[float, float, float], ...],
    ) -> ControllerConfig | None:
        if not self._validate_observed_release(
            pose, target=target, other_cubes=other_cubes, peer_obstacles=peer_obstacles
        ):
            return None
        rotation = self.phase == ReapproachKind.ROTATE
        safe = self._following_phase_safe if rotation else self._outgoing_connector_safe
        if safe(pose, target=target, other_cubes=other_cubes, peer_obstacles=peer_obstacles):
            return config
        if safe(goal, target=target, other_cubes=other_cubes, peer_obstacles=peer_obstacles):
            return (
                replace(config, angle_deadband_rad=0.0)
                if rotation
                else replace(config, pos_deadband_m=0.0)
            )
        return None

    def _outgoing_connector_safe(
        self,
        pose: Pose2D,
        *,
        target: CubeObservation,
        other_cubes: tuple[CubeObservation, ...],
        peer_obstacles: tuple[tuple[float, float, float], ...],
    ) -> bool:
        stage = self.plan.stages[self.stage_index]
        if self.waypoint_index + 1 < len(stage.waypoints):
            next_goal = stage.waypoints[self.waypoint_index + 1]
            kind = stage.kind
        elif self.stage_index + 1 < len(self.plan.stages):
            following = self.plan.stages[self.stage_index + 1]
            next_goal = following.waypoints[0]
            kind = following.kind
        else:
            return True
        endpoint = (
            replace(next_goal, x_m=pose.x_m, y_m=pose.y_m)
            if kind == ReapproachKind.ROTATE
            else replace(next_goal, theta_rad=pose.theta_rad)
        )
        return is_reapproach_leg_safe(
            pose,
            endpoint,
            kind=kind,
            target=target,
            other_cubes=other_cubes,
            peer_obstacles=peer_obstacles,
            reserve_m=self.reserve_m,
        )

    def _following_phase_safe(
        self,
        pose: Pose2D,
        *,
        target: CubeObservation,
        other_cubes: tuple[CubeObservation, ...],
        peer_obstacles: tuple[tuple[float, float, float], ...],
    ) -> bool:
        following = self.plan.stages[self.stage_index + 1]
        start = pose
        for waypoint in following.waypoints:
            endpoint = replace(waypoint, theta_rad=pose.theta_rad)
            if not is_reapproach_leg_safe(
                start,
                endpoint,
                kind=following.kind,
                target=target,
                other_cubes=other_cubes,
                peer_obstacles=peer_obstacles,
                reserve_m=self.reserve_m,
            ):
                return False
            start = endpoint
        return True

    def _validate_observed_release(
        self,
        pose: Pose2D,
        *,
        target: CubeObservation,
        other_cubes: tuple[CubeObservation, ...],
        peer_obstacles: tuple[tuple[float, float, float], ...],
    ) -> bool:
        if self.phase != ReapproachKind.BACKOFF:
            return True
        self.release_completed = True
        following = self.plan.stages[self.stage_index + 1]
        goal = replace(following.waypoints[0], theta_rad=pose.theta_rad)
        return is_reapproach_leg_safe(
            pose,
            goal,
            kind=following.kind,
            target=target,
            other_cubes=other_cubes,
            peer_obstacles=peer_obstacles,
            reserve_m=self.reserve_m,
        )

    def _arrived(self, pose: Pose2D, goal: Pose2D, config: ControllerConfig) -> bool:
        if not is_at_pose(pose, goal, config):
            return False
        if self.phase != ReapproachKind.BACKOFF:
            return True
        length, projected = self._backoff_progress(pose)
        ahead = (self.target.x_m - pose.x_m) * math.cos(pose.theta_rad) + (
            self.target.y_m - pose.y_m
        ) * math.sin(pose.theta_rad)
        return projected >= max(0.0, length - config.pos_deadband_m) and (
            length == 0.0 or ahead > self.release_ahead_m
        )

    def _advance_observed(self, pose: Pose2D, goal: Pose2D) -> ReapproachStep:
        self.reset_motion()
        stage = self.plan.stages[self.stage_index]
        if self.waypoint_index + 1 < len(stage.waypoints):
            self.waypoint_index += 1
        elif self.stage_index + 1 < len(self.plan.stages):
            self.release_completed |= self.phase == ReapproachKind.BACKOFF
            self.stage_index += 1
            self.waypoint_index = 0
        else:
            return ReapproachStep(ZERO_VELOCITY_CMD, goal, ((pose.x_m, pose.y_m),), complete=True)
        return self._hold(pose, goal)

    def _hold(self, pose: Pose2D, goal: Pose2D, *, needs_replan: bool = False) -> ReapproachStep:
        self.reset_motion()
        return ReapproachStep(
            ZERO_VELOCITY_CMD, goal, ((pose.x_m, pose.y_m),), needs_replan=needs_replan
        )

    def _command(
        self, pose: Pose2D, goal: Pose2D, *, dt_s: float, config: ControllerConfig
    ) -> VelocityCmd:
        desired = compute_go_to_pose(pose, goal, config)
        rotation = self.phase == ReapproachKind.ROTATE
        desired = (
            VelocityCmd(0.0, 0.0, desired.wz_radps)
            if rotation
            else VelocityCmd(desired.vx_mps, desired.vy_mps, 0.0)
        )
        ramped = ramp_velocity(self._last_cmd, desired, dt_s, config=config)
        if rotation:
            angular = min(
                abs(ramped.wz_radps), abs(wrap_angle(goal.theta_rad - pose.theta_rad)) / dt_s
            )
            return VelocityCmd(0.0, 0.0, math.copysign(angular, desired.wz_radps))
        speed = math.hypot(ramped.vx_mps, ramped.vy_mps)
        remaining = math.hypot(goal.x_m - pose.x_m, goal.y_m - pose.y_m)
        scale = min(1.0, remaining / (speed * dt_s)) if speed else 1.0
        return VelocityCmd(ramped.vx_mps * scale, ramped.vy_mps * scale, 0.0)
