"""Cube-free reorientation and centered staging for a narrow delivery notch."""

import math
from dataclasses import replace
from enum import StrEnum

from fleet_core.constants import (
    ARENA_WIDTH_M,
    CUBE_SIZE_M,
    DEFAULT_APPROACH_OFFSET_M,
    DEFAULT_DELIVER_PUSH_SPEED_MPS,
    DEFAULT_RECOVER_BACKUP_M,
    POINT_EPSILON_M,
    PRE_ZONE_X_M,
    RED_STRICT_RADIUS_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    TRAFFIC_PROJECTION_HORIZON_S,
    ZONE_GREEN_LINE_X_M,
    ZONE_LEASE_RENEW_S,
    ZONE_MAX_X_M,
    ZONE_MAX_Y_M,
    ZONE_MIN_Y_M,
)
from fleet_core.controller import ControllerConfig, compute_go_to_pose, ramp_velocity
from fleet_core.footprint import is_swept_footprint_inside
from fleet_core.math_utils import wrap_angle
from fleet_core.navigation import is_corridor_clear
from fleet_core.types import ZERO_VELOCITY_CMD, CubeObservation, Pose2D, VelocityCmd

CENTER_Y_M = (ZONE_MIN_Y_M + ZONE_MAX_Y_M) / 2.0
ALIGN_TOL_M = (ZONE_MAX_Y_M - ZONE_MIN_Y_M - ROBOT_CHASSIS_WIDTH_M) / 8.0
ALIGN_TOL_RAD = ALIGN_TOL_M / ROBOT_CHASSIS_LENGTH_M
# Stage midway between the pre-zone line and the furthest main-arena chassis center.
# This leaves room to reapproach off-center cubes without crossing the lateral walls.
STAGING_X_M = (PRE_ZONE_X_M + ARENA_WIDTH_M - ROBOT_CHASSIS_LENGTH_M / 2.0) / 2.0
# Bound an individual maneuver by the existing local lease-renew interval;
# this is a motion timeout, never an authorization to keep or renew a lease.
PHASE_TIMEOUT_S = ZONE_LEASE_RENEW_S


class Stage(StrEnum):
    """Identifies contact-free alignment and push phases."""

    BACKOFF = "backoff"
    ROTATE = "rotate"
    APPROACH = "approach"
    PUSH = "push"
    FINAL_BACKOFF = "final_backoff"
    FINAL_ROTATE = "final_rotate"
    FINAL_APPROACH = "final_approach"
    FINAL_PUSH = "final_push"
    BLOCKED = "blocked"


class CenteredDelivery:
    """Sequences staged pushing without rotating sharply while contacting the cube."""

    def __init__(
        self,
        pose: Pose2D,
        cube: CubeObservation,
        *,
        now_s: float,
        config: ControllerConfig,
        delivery_y_m: float = CENTER_Y_M,
        delivery_x_m: float = ZONE_GREEN_LINE_X_M,
    ) -> None:
        """Starts a contact-free staging sequence using existing speed and acceleration limits."""
        self.config = replace(
            config,
            pos_deadband_m=ALIGN_TOL_M,
            angle_deadband_rad=ALIGN_TOL_RAD,
            max_linear_mps=min(config.max_linear_mps, DEFAULT_DELIVER_PUSH_SPEED_MPS),
        )
        self.previous_cmd = ZERO_VELOCITY_CMD
        self.stage = Stage.BACKOFF
        self.started_s = now_s
        self.paused_s = 0.0
        self.delivery_y_m = delivery_y_m
        # Only the centered chassis lane can enter the notch. Side slots are
        # served from the main arena, and must stop at the entry instead.
        self.delivery_x_m = (
            min(delivery_x_m, ZONE_MAX_X_M - CUBE_SIZE_M / 2.0)
            if abs(delivery_y_m - CENTER_Y_M) <= ALIGN_TOL_M
            else ZONE_GREEN_LINE_X_M
        )
        self.staging_x_m = STAGING_X_M
        self.heading = math.atan2(delivery_y_m - cube.y_m, self.staging_x_m - cube.x_m)
        # The early staging point is preferred, but high/low cubes need a shallower
        # approach. Check the complete chassis at the candidate stance, not its center.
        for staging_x in (STAGING_X_M, ARENA_WIDTH_M - ROBOT_CHASSIS_LENGTH_M / 2.0):
            heading = math.atan2(delivery_y_m - cube.y_m, staging_x - cube.x_m)
            stance = Pose2D(
                cube.x_m - DEFAULT_APPROACH_OFFSET_M * math.cos(heading),
                cube.y_m - DEFAULT_APPROACH_OFFSET_M * math.sin(heading),
                heading,
            )
            if is_swept_footprint_inside(stance, ZERO_VELOCITY_CMD, 0.0):
                self.staging_x_m = staging_x
                self.heading = heading
                break
        else:
            self.stage = Stage.BLOCKED
        self.target = self._backoff(pose)
        self.final_y_m = delivery_y_m
        if (
            abs(wrap_angle(pose.theta_rad)) <= ALIGN_TOL_RAD
            and abs(cube.y_m - delivery_y_m) <= ALIGN_TOL_M
        ):
            self.stage = Stage.FINAL_PUSH
            self.final_y_m = cube.y_m
            self.target = Pose2D(self.delivery_x_m, cube.y_m, pose.theta_rad)

    def _backoff(self, pose: Pose2D) -> Pose2D:
        return Pose2D(
            pose.x_m - DEFAULT_RECOVER_BACKUP_M * math.cos(pose.theta_rad),
            pose.y_m - DEFAULT_RECOVER_BACKUP_M * math.sin(pose.theta_rad),
            pose.theta_rad,
        )

    def _advance(self, pose: Pose2D, cube: CubeObservation, now_s: float) -> None:
        self.started_s = now_s
        if self.stage == Stage.BACKOFF:
            self.stage = Stage.ROTATE
            self.target = Pose2D(pose.x_m, pose.y_m, self.heading)
        elif self.stage == Stage.ROTATE:
            self.stage = Stage.APPROACH
            self.target = Pose2D(
                cube.x_m - DEFAULT_APPROACH_OFFSET_M * math.cos(self.heading),
                cube.y_m - DEFAULT_APPROACH_OFFSET_M * math.sin(self.heading),
                pose.theta_rad,
            )
        elif self.stage == Stage.APPROACH:
            self.stage = Stage.PUSH
            self.target = Pose2D(self.staging_x_m, self.delivery_y_m, pose.theta_rad)
        elif self.stage == Stage.PUSH:
            self.stage = Stage.FINAL_BACKOFF
            self.target = self._backoff(pose)
        elif self.stage == Stage.FINAL_BACKOFF:
            self.stage = Stage.FINAL_ROTATE
            self.target = Pose2D(pose.x_m, pose.y_m, 0.0)
        elif self.stage == Stage.FINAL_ROTATE:
            self.stage = Stage.FINAL_APPROACH
            self.final_y_m = cube.y_m
            self.target = Pose2D(cube.x_m - DEFAULT_APPROACH_OFFSET_M, cube.y_m, pose.theta_rad)
        elif self.stage == Stage.FINAL_APPROACH:
            self.stage = Stage.FINAL_PUSH
            self.target = Pose2D(self.delivery_x_m, self.final_y_m, pose.theta_rad)

    def is_complete(self, cube: CubeObservation) -> bool:
        """Requires observed cube depth, not only crossing the green line."""
        return cube.x_m >= self.delivery_x_m and ZONE_MIN_Y_M <= cube.y_m <= ZONE_MAX_Y_M

    def pause(self, dt_s: float) -> None:
        """Discounts bounded external traffic waits, without granting an unlimited timeout."""
        if math.isfinite(dt_s) and dt_s > 0.0:
            discount = min(dt_s, max(0.0, PHASE_TIMEOUT_S - self.paused_s))
            self.started_s += discount
            self.paused_s += discount
        self.reset_motion()

    def reset_motion(self) -> None:
        """Clears acceleration history when motion is inhibited externally."""
        self.previous_cmd = ZERO_VELOCITY_CMD

    def step(
        self,
        pose: Pose2D,
        cube: CubeObservation,
        *,
        now_s: float,
        dt_s: float,
        red_positions: tuple[tuple[float, float], ...] = (),
    ) -> VelocityCmd:
        """Validates the proposed command against the full red-obstacle corridor."""
        desired = self._step(pose, cube, now_s=now_s, dt_s=dt_s)
        if desired == ZERO_VELOCITY_CMD:
            self.reset_motion()
            return ZERO_VELOCITY_CMD
        cmd = ramp_velocity(self.previous_cmd, desired, dt_s=dt_s, config=self.config)
        if self.stage == Stage.FINAL_PUSH:
            # A safety distance cap may decelerate faster than the nominal ramp,
            # like an external stop; never overshoot the observed entry target.
            entry_distance = max(0.0, self.delivery_x_m - cube.x_m) + POINT_EPSILON_M
            cmd = VelocityCmd(min(cmd.vx_mps, entry_distance / dt_s), 0.0, 0.0)
        cosine, sine = math.cos(pose.theta_rad), math.sin(pose.theta_rad)
        end = (
            pose.x_m + (cosine * cmd.vx_mps - sine * cmd.vy_mps) * TRAFFIC_PROJECTION_HORIZON_S,
            pose.y_m + (sine * cmd.vx_mps + cosine * cmd.vy_mps) * TRAFFIC_PROJECTION_HORIZON_S,
        )
        if not is_corridor_clear(
            (pose.x_m, pose.y_m), end, red_positions, half_width_m=RED_STRICT_RADIUS_M
        ):
            self.reset_motion()
            return ZERO_VELOCITY_CMD
        self.previous_cmd = cmd
        return cmd

    def _step(
        self, pose: Pose2D, cube: CubeObservation, *, now_s: float, dt_s: float
    ) -> VelocityCmd:
        """Returns a bounded body command; stalled phases time out to zero."""
        values = (pose.x_m, pose.y_m, pose.theta_rad, cube.x_m, cube.y_m, now_s, dt_s)
        if not all(math.isfinite(value) for value in values) or dt_s <= 0.0:
            return ZERO_VELOCITY_CMD
        if now_s - self.started_s > PHASE_TIMEOUT_S:
            self.stage = Stage.BLOCKED
        if self.stage == Stage.BLOCKED:
            return ZERO_VELOCITY_CMD
        is_rotation = self.stage in (Stage.ROTATE, Stage.FINAL_ROTATE)
        arrived = (
            abs(wrap_angle(self.target.theta_rad - pose.theta_rad)) <= ALIGN_TOL_RAD
            if is_rotation
            else math.hypot(self.target.x_m - pose.x_m, self.target.y_m - pose.y_m) <= ALIGN_TOL_M
        )
        if self.stage == Stage.PUSH:
            # Stage termination observes the cube, never pretends the robot center is the cube.
            arrived = abs(cube.y_m - self.delivery_y_m) <= ALIGN_TOL_M or (
                (cube.y_m - self.delivery_y_m) * math.sin(self.heading) >= 0.0
            )
        if arrived and self.stage != Stage.FINAL_PUSH:
            self._advance(pose, cube, now_s)
            return ZERO_VELOCITY_CMD
        if self.stage in (Stage.PUSH, Stage.FINAL_PUSH):
            speed = self.config.max_linear_mps
            if self.stage == Stage.FINAL_PUSH:
                front_extent = (
                    abs(math.cos(pose.theta_rad)) * ROBOT_CHASSIS_LENGTH_M / 2.0
                    + abs(math.sin(pose.theta_rad)) * ROBOT_CHASSIS_WIDTH_M / 2.0
                )
                lateral_extent = (
                    abs(math.sin(pose.theta_rad)) * ROBOT_CHASSIS_LENGTH_M / 2.0
                    + abs(math.cos(pose.theta_rad)) * ROBOT_CHASSIS_WIDTH_M / 2.0
                )
                fits_notch = (
                    pose.y_m - lateral_extent >= ZONE_MIN_Y_M
                    and pose.y_m + lateral_extent <= ZONE_MAX_Y_M
                )
                right_bound = ZONE_MAX_X_M if fits_notch else ARENA_WIDTH_M
                remaining = right_bound - front_extent - pose.x_m
                entry_distance = max(0.0, self.delivery_x_m - cube.x_m)
                stopping_speed = math.sqrt(2.0 * self.config.max_linear_accel_mps2 * entry_distance)
                speed = min(
                    speed, stopping_speed, max(0.0, remaining) / TRAFFIC_PROJECTION_HORIZON_S
                )
            return VelocityCmd(speed, 0.0, 0.0)
        cmd = compute_go_to_pose(pose, self.target, self.config)
        distance = math.hypot(self.target.x_m - pose.x_m, self.target.y_m - pose.y_m)
        speed = math.hypot(cmd.vx_mps, cmd.vy_mps)
        scale = min(1.0, distance / (speed * dt_s)) if speed else 0.0
        if is_rotation:
            angle = abs(wrap_angle(self.target.theta_rad - pose.theta_rad))
            angular = math.copysign(min(abs(cmd.wz_radps), angle / dt_s), cmd.wz_radps)
            return VelocityCmd(0.0, 0.0, angular)
        return VelocityCmd(cmd.vx_mps * scale, cmd.vy_mps * scale, 0.0)
