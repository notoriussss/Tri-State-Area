"""Per-robot temporal pose gate rejecting isolated false detections."""

import math
from dataclasses import dataclass

from overhead_core.constants import (
    ROBOT_GATE_CONFIRM_FRAMES,
    ROBOT_GATE_CONFIRM_TOLERANCE_M,
    ROBOT_GATE_MAX_JUMP_M,
    ROBOT_GATE_MAX_SPEED_MPS,
)
from overhead_core.types import RobotPose


@dataclass
class _RobotGateState:
    """Internal per-robot gate state tracking last accepted pose and pending candidate."""

    last_accepted: RobotPose | None = None
    last_accepted_s: float = 0.0
    candidate_anchor: RobotPose | None = None
    candidate_count: int = 0


class RobotGate:
    """Filters isolated robot pose jumps while allowing sustained relocations."""

    def __init__(
        self,
        *,
        max_jump_m: float = ROBOT_GATE_MAX_JUMP_M,
        max_speed_mps: float = ROBOT_GATE_MAX_SPEED_MPS,
        confirm_frames: int = ROBOT_GATE_CONFIRM_FRAMES,
        confirm_tolerance_m: float = ROBOT_GATE_CONFIRM_TOLERANCE_M,
    ) -> None:
        """Initializes the temporal pose gate.

        Args:
            max_jump_m: Base allowed displacement in meters between accepted poses.
            max_speed_mps: Additional allowed speed in m/s scaled by elapsed time.
            confirm_frames: Consecutive frames required to accept a jumped candidate pose.
            confirm_tolerance_m: Maximum spread in meters between consecutive candidate frames.
        """
        self._max_jump_m = max_jump_m
        self._max_speed_mps = max_speed_mps
        self._confirm_frames = confirm_frames
        self._confirm_tolerance_m = confirm_tolerance_m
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

        if state.last_accepted is None:
            return self._accept(
                state,
                pose,
                now_s,
            )

        dt_s = max(0.0, now_s - state.last_accepted_s)
        allowed_dist_m = self._max_jump_m + self._max_speed_mps * dt_s
        jump_m = math.hypot(
            pose.x - state.last_accepted.x,
            pose.y - state.last_accepted.y,
        )
        if jump_m <= allowed_dist_m:
            return self._accept(
                state,
                pose,
                now_s,
            )

        is_same_candidate = (
            state.candidate_anchor is not None
            and math.hypot(
                pose.x - state.candidate_anchor.x,
                pose.y - state.candidate_anchor.y,
            )
            <= self._confirm_tolerance_m
        )
        if is_same_candidate:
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
