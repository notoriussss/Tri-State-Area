"""Per-robot temporal pose gate rejecting isolated position and heading jumps."""

import math
from dataclasses import dataclass

from overhead_core.constants import (
    ROBOT_GATE_CONFIRM_FRAMES,
    ROBOT_GATE_CONFIRM_TOLERANCE_M,
    ROBOT_GATE_CONFIRM_TOLERANCE_RAD,
    ROBOT_GATE_MAX_JUMP_M,
    ROBOT_GATE_MAX_SPEED_MPS,
    ROBOT_GATE_MAX_TURN_RAD,
    ROBOT_GATE_MAX_TURN_RATE_RADPS,
)
from overhead_core.geometry import wrap_angle_rad
from overhead_core.types import RobotPose


@dataclass
class _RobotGateState:
    """Internal per-robot gate state tracking last accepted pose and pending candidate."""

    last_accepted: RobotPose | None = None
    last_accepted_s: float = 0.0
    candidate_anchor: RobotPose | None = None
    candidate_count: int = 0


class RobotGate:
    """Filters isolated robot position and heading jumps while allowing sustained moves."""

    def __init__(
        self,
        *,
        max_jump_m: float = ROBOT_GATE_MAX_JUMP_M,
        max_speed_mps: float = ROBOT_GATE_MAX_SPEED_MPS,
        max_turn_rad: float = ROBOT_GATE_MAX_TURN_RAD,
        max_turn_rate_radps: float = ROBOT_GATE_MAX_TURN_RATE_RADPS,
        confirm_frames: int = ROBOT_GATE_CONFIRM_FRAMES,
        confirm_tolerance_m: float = ROBOT_GATE_CONFIRM_TOLERANCE_M,
        confirm_tolerance_rad: float = ROBOT_GATE_CONFIRM_TOLERANCE_RAD,
    ) -> None:
        """Initializes the temporal pose gate.

        Args:
            max_jump_m: Base allowed position displacement in meters between accepted poses.
            max_speed_mps: Additional allowed linear speed in m/s scaled by elapsed time.
            max_turn_rad: Base allowed heading change in radians between accepted poses.
            max_turn_rate_radps: Additional allowed angular rate in rad/s scaled by elapsed time.
            confirm_frames: Consecutive frames required to accept a jumped candidate pose.
            confirm_tolerance_m: Maximum position spread in meters between candidate frames.
            confirm_tolerance_rad: Maximum heading spread in radians between candidate frames.
        """
        self._max_jump_m = max_jump_m
        self._max_speed_mps = max_speed_mps
        self._max_turn_rad = max_turn_rad
        self._max_turn_rate_radps = max_turn_rate_radps
        self._confirm_frames = confirm_frames
        self._confirm_tolerance_m = confirm_tolerance_m
        self._confirm_tolerance_rad = confirm_tolerance_rad
        self._states: dict[str, _RobotGateState] = {}

    def _accept(
        self,
        state: _RobotGateState,
        pose: RobotPose,
        now_s: float,
    ) -> RobotPose:
        """Records pose as accepted and clears any pending jump candidate."""
        state.last_accepted = pose
        state.last_accepted_s = now_s
        state.candidate_anchor = None
        state.candidate_count = 0
        return pose

    def _is_within_envelope(
        self,
        state: _RobotGateState,
        pose: RobotPose,
        now_s: float,
    ) -> bool:
        """Returns whether pose lies within the position and heading envelope."""
        if state.last_accepted is None:
            return True

        dt_s = max(0.0, now_s - state.last_accepted_s)
        allowed_dist_m = self._max_jump_m + self._max_speed_mps * dt_s
        jump_m = math.hypot(
            pose.x - state.last_accepted.x,
            pose.y - state.last_accepted.y,
        )
        allowed_turn_rad = self._max_turn_rad + self._max_turn_rate_radps * dt_s
        turn_rad = abs(wrap_angle_rad(pose.theta - state.last_accepted.theta))
        return jump_m <= allowed_dist_m and turn_rad <= allowed_turn_rad

    def _matches_candidate_anchor(
        self,
        anchor: RobotPose | None,
        pose: RobotPose,
    ) -> bool:
        """Returns whether pose matches the pending jump anchor in position and heading."""
        if anchor is None:
            return False

        pos_diff_m = math.hypot(
            pose.x - anchor.x,
            pose.y - anchor.y,
        )
        heading_diff_rad = abs(wrap_angle_rad(pose.theta - anchor.theta))
        return (
            pos_diff_m <= self._confirm_tolerance_m
            and heading_diff_rad <= self._confirm_tolerance_rad
        )

    def _step_robot(
        self,
        name: str,
        pose: RobotPose,
        now_s: float,
    ) -> RobotPose | None:
        """Evaluates one robot observation against its temporal gate."""
        state = self._states.get(name)
        if state is None:
            state = _RobotGateState()
            self._states[name] = state

        if self._is_within_envelope(
            state,
            pose,
            now_s,
        ):
            return self._accept(
                state,
                pose,
                now_s,
            )

        if self._matches_candidate_anchor(
            state.candidate_anchor,
            pose,
        ):
            state.candidate_count += 1
        else:
            state.candidate_anchor = pose
            state.candidate_count = 1

        if state.candidate_count >= self._confirm_frames:
            return self._accept(
                state,
                pose,
                now_s,
            )

        return None

    def update(
        self,
        seen_robots: dict[str, RobotPose],
        now_s: float,
    ) -> dict[str, RobotPose]:
        """Filters seen robot poses, treating unconfirmed jumps as not seen.

        Args:
            seen_robots: Mapping from robot name to raw detected RobotPose.
            now_s: Current monotonic timestamp in seconds.

        Returns:
            Mapping from robot name to accepted RobotPose for this frame.
        """
        for name, state in self._states.items():
            if name not in seen_robots:
                state.candidate_anchor = None
                state.candidate_count = 0

        accepted: dict[str, RobotPose] = {}
        for name, pose in seen_robots.items():
            gated_pose = self._step_robot(
                name,
                pose,
                now_s,
            )
            if gated_pose is not None:
                accepted[name] = gated_pose

        return accepted
