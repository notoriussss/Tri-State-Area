"""Multi-object tracking with greedy nearest-neighbor data association for cubes."""

import math
from collections.abc import Sequence
from dataclasses import dataclass

from overhead_core.constants import (
    CUBE_CARRIED_GRACE_S,
    CUBE_CARRIED_MIN_CONFIDENCE,
    CUBE_CARRIED_ZONE_X_M,
    CUBE_DELIVERED_GRACE_S,
    CUBE_MAX_ASSOC_DISTANCE_M,
    CUBE_MAX_SPEED_MPS,
    CUBE_OCCLUDED_GRACE_S,
    CUBE_OCCLUDED_MIN_CONFIDENCE,
    CUBE_OCCLUSION_RADIUS_M,
    CUBE_PENDING_GRACE_S,
    DEFAULT_CUBE_CONFIRM_FRAMES,
    DEFAULT_GRACE_S,
    DEFAULT_MAX_JUMP_M,
)
from overhead_core.cube_carry import (
    find_scoop_carrier,
    is_robot_reversing,
    robot_to_world,
)
from overhead_core.types import RobotPose


@dataclass
class _Track:
    """Internal representation of an active cube track."""

    track_id: int
    color: str
    x: float
    y: float
    confidence: float
    initial_conf: float
    last_seen_s: float
    carrier_name: str | None = None
    carrier_offset: tuple[float, float] | None = None
    was_carried: bool = False


@dataclass
class _PendingTrack:
    """Unconfirmed detection candidate awaiting consecutive-frame confirmation."""

    color: str
    x: float
    y: float
    confidence: float
    last_seen_s: float
    hits: int


class CubeTracker:
    """Tracks detected cubes across frames using greedy nearest-neighbor association."""

    def __init__(
        self,
        max_jump_m: float = DEFAULT_MAX_JUMP_M,
        grace_s: float = DEFAULT_GRACE_S,
        *,
        max_speed_mps: float = CUBE_MAX_SPEED_MPS,
        max_assoc_distance_m: float = CUBE_MAX_ASSOC_DISTANCE_M,
        occlusion_radius_m: float = CUBE_OCCLUSION_RADIUS_M,
        occluded_grace_s: float = CUBE_OCCLUDED_GRACE_S,
        occluded_min_confidence: float = CUBE_OCCLUDED_MIN_CONFIDENCE,
        min_confirm_frames: int = DEFAULT_CUBE_CONFIRM_FRAMES,
    ) -> None:
        """Initializes the cube tracker.

        Args:
            max_jump_m: Base association distance in meters between consecutive frames.
            grace_s: Duration in seconds to retain an unmatched, unoccluded track.
            max_speed_mps: Maximum expected cube speed in m/s for expanding association radius.
            max_assoc_distance_m: Upper cap on association distance in meters.
            occlusion_radius_m: Distance in meters from an occluder to treat a track as occluded.
            occluded_grace_s: Duration in seconds to retain an occluded track.
            occluded_min_confidence: Minimum published confidence while a track is occluded.
            min_confirm_frames: Detections required before promoting a new track ID.
        """
        self._max_jump_m = max_jump_m
        self._grace_s = grace_s
        self._max_speed_mps = max_speed_mps
        self._max_assoc_distance_m = max_assoc_distance_m
        self._occlusion_radius_m = occlusion_radius_m
        self._occluded_grace_s = occluded_grace_s
        self._occluded_min_confidence = occluded_min_confidence
        self._min_confirm_frames = max(
            1,
            min_confirm_frames,
        )
        self._next_id = 1
        self._tracks: dict[int, _Track] = {}
        self._pending: list[_PendingTrack] = []
        self._prev_robots: dict[str, RobotPose] = {}

    def _allowed_assoc_distance_m(
        self,
        track: _Track,
        now_s: float,
    ) -> float:
        """Computes the maximum association distance in meters for a track at now_s."""
        seconds_since_last_seen = max(
            0.0,
            now_s - track.last_seen_s,
        )
        return min(
            self._max_jump_m + self._max_speed_mps * seconds_since_last_seen,
            self._max_assoc_distance_m,
        )

    def _is_near_occluder(
        self,
        track: _Track,
        occluders: Sequence[tuple[float, float]],
    ) -> bool:
        """Returns whether a track's last position is within the occlusion radius."""
        for occluder_x, occluder_y in occluders:
            dist = math.hypot(
                track.x - occluder_x,
                track.y - occluder_y,
            )
            if dist <= self._occlusion_radius_m:
                return True
        return False

    def _find_candidate_pairs(
        self,
        tracks: list[_Track],
        detections: list[tuple[str, float, float, float]],
        *,
        now_s: float,
    ) -> list[tuple[float, int, int]]:
        """Finds candidate match pairs within each track's allowed association distance."""
        candidate_pairs: list[tuple[float, int, int]] = []
        for track_idx, track in enumerate(tracks):
            max_distance_m = self._allowed_assoc_distance_m(
                track,
                now_s,
            )
            for det_idx, det in enumerate(detections):
                dist = math.hypot(
                    track.x - det[1],
                    track.y - det[2],
                )
                if dist <= max_distance_m:
                    candidate_pairs.append(
                        (
                            dist,
                            track_idx,
                            det_idx,
                        )
                    )
        candidate_pairs.sort(key=lambda p: p[0])
        return candidate_pairs

    def _match_detections(
        self,
        tracks: list[_Track],
        detections: list[tuple[str, float, float, float]],
        *,
        now_s: float,
    ) -> set[int]:
        """Matches candidate pairs greedily and updates matched tracks."""
        candidate_pairs = self._find_candidate_pairs(
            tracks,
            detections,
            now_s=now_s,
        )
        matched_track_indices: set[int] = set()
        matched_det_indices: set[int] = set()

        for _dist, t_idx, d_idx in candidate_pairs:
            if t_idx in matched_track_indices or d_idx in matched_det_indices:
                continue
            matched_track_indices.add(t_idx)
            matched_det_indices.add(d_idx)

            track = tracks[t_idx]
            det = detections[d_idx]
            track.x = float(det[1])
            track.y = float(det[2])
            track.confidence = float(det[3])
            track.initial_conf = float(det[3])
            track.last_seen_s = now_s
            track.was_carried = False

        return matched_det_indices

    def _spawn_tracks(
        self,
        detections: list[tuple[str, float, float, float]],
        matched_indices: set[int],
        *,
        now_s: float,
    ) -> None:
        """Creates new confirmed tracks or updates pending candidates for debounce."""
        unmatched = [det for idx, det in enumerate(detections) if idx not in matched_indices]
        if self._min_confirm_frames <= 1:
            for det in unmatched:
                self._promote_detection(det, now_s=now_s)
            return

        for det in unmatched:
            self._record_pending_detection(det, now_s=now_s)

    def _promote_detection(
        self,
        det: tuple[str, float, float, float],
        *,
        now_s: float,
    ) -> None:
        new_track = _Track(
            track_id=self._next_id,
            color=str(det[0]),
            x=float(det[1]),
            y=float(det[2]),
            confidence=float(det[3]),
            initial_conf=float(det[3]),
            last_seen_s=now_s,
        )
        self._tracks[self._next_id] = new_track
        self._next_id += 1

    def _record_pending_detection(
        self,
        det: tuple[str, float, float, float],
        *,
        now_s: float,
    ) -> None:
        color = str(det[0])
        det_x = float(det[1])
        det_y = float(det[2])
        det_conf = float(det[3])
        best_idx = -1
        best_dist = self._max_jump_m
        for idx, pending in enumerate(self._pending):
            if pending.color != color:
                continue
            dist_m = math.hypot(pending.x - det_x, pending.y - det_y)
            if dist_m <= best_dist:
                best_dist = dist_m
                best_idx = idx

        if best_idx < 0:
            self._pending.append(
                _PendingTrack(
                    color=color,
                    x=det_x,
                    y=det_y,
                    confidence=det_conf,
                    last_seen_s=now_s,
                    hits=1,
                )
            )
            return

        pending = self._pending[best_idx]
        pending.x = det_x
        pending.y = det_y
        pending.confidence = det_conf
        pending.last_seen_s = now_s
        pending.hits += 1
        if pending.hits >= self._min_confirm_frames:
            self._pending.pop(best_idx)
            self._promote_detection(det, now_s=now_s)

    def _expire_pending(self, now_s: float) -> None:
        self._pending = [
            pending
            for pending in self._pending
            if (now_s - pending.last_seen_s) <= CUBE_PENDING_GRACE_S
        ]

    def _update_carried_tracks(
        self,
        now_s: float,
        robots: Sequence[RobotPose],
    ) -> None:
        """Remembers scoop carriers on matched tracks and dead-reckons hidden ones."""
        robots_by_name = {robot.name: robot for robot in robots}
        for track in self._tracks.values():
            if track.last_seen_s == now_s:
                carrier = find_scoop_carrier(
                    (track.x, track.y),
                    robots,
                )
                if carrier is not None:
                    track.carrier_name, track.carrier_offset = carrier
                else:
                    track.carrier_name = None
                    track.carrier_offset = None
                continue

            if track.carrier_name is None or track.carrier_offset is None:
                continue

            robot = robots_by_name.get(track.carrier_name)
            if robot is None:
                continue

            prev_robot = self._prev_robots.get(track.carrier_name)
            if is_robot_reversing(prev_robot, robot):
                track.carrier_name = None
                track.carrier_offset = None
                continue

            track.x, track.y = robot_to_world(
                (robot.x, robot.y, robot.theta),
                track.carrier_offset,
            )
            track.was_carried = True

    def _grace_and_floor(
        self,
        track: _Track,
        occluders: Sequence[tuple[float, float]],
    ) -> tuple[float, float]:
        """Returns (effective_grace_s, confidence_floor) for an unobserved track."""
        if track.was_carried:
            grace_s = (
                CUBE_CARRIED_GRACE_S if track.x >= CUBE_CARRIED_ZONE_X_M else self._occluded_grace_s
            )
            return grace_s, CUBE_CARRIED_MIN_CONFIDENCE

        if track.x >= CUBE_CARRIED_ZONE_X_M:
            return CUBE_DELIVERED_GRACE_S, CUBE_OCCLUDED_MIN_CONFIDENCE

        if self._is_near_occluder(track, occluders):
            return self._occluded_grace_s, self._occluded_min_confidence

        return self._grace_s, 0.0

    def _expire_tracks(
        self,
        now_s: float,
        occluders: Sequence[tuple[float, float]],
    ) -> None:
        """Drops expired tracks and updates confidence of unobserved tracks."""
        expired_track_ids: list[int] = []
        for track_id, track in self._tracks.items():
            dt_s = now_s - track.last_seen_s
            if dt_s <= 0.0:
                continue

            effective_grace_s, conf_floor = self._grace_and_floor(
                track,
                occluders,
            )
            if dt_s > effective_grace_s:
                expired_track_ids.append(track_id)
                continue

            decay_ratio = max(0.0, 1.0 - (dt_s / effective_grace_s))
            track.confidence = max(track.initial_conf * decay_ratio, conf_floor)

        for track_id in expired_track_ids:
            del self._tracks[track_id]

    def _collect_active_tracks(self) -> list[tuple[int, str, float, float, float]]:
        """Returns a sorted list of active tracks."""
        active = [
            (
                t.track_id,
                t.color,
                t.x,
                t.y,
                t.confidence,
            )
            for t in self._tracks.values()
        ]
        active.sort(key=lambda item: item[0])
        return active

    def update(
        self,
        detections: list[tuple[str, float, float, float]],
        now_s: float,
        *,
        occluders: Sequence[tuple[float, float]] = (),
        robots: Sequence[RobotPose] = (),
    ) -> list[tuple[int, str, float, float, float]]:
        """Updates tracks with a new batch of detections.

        Matches detections to tracks greedily per color. Unmatched tracks survive
        for up to grace_s with decaying confidence, up to occluded_grace_s when near
        an occluder, or follow their carrying robot via dead reckoning when hidden
        inside its scoop envelope. New cubes are assigned incrementing IDs.

        Args:
            detections: List of detections as (color, x_m, y_m, confidence).
            now_s: Current timestamp in seconds.
            occluders: Optional (x_m, y_m) positions of occluders such as robots.
            robots: Optional RobotPose objects used to dead-reckon carried cubes.

        Returns:
            List of active tracks as (track_id, color, x_m, y_m, confidence).
        """
        all_colors = {t.color for t in self._tracks.values()} | {d[0] for d in detections}

        for color in all_colors:
            tracks_of_color = [t for t in self._tracks.values() if t.color == color]
            dets_of_color = [d for d in detections if d[0] == color]
            matched_indices = self._match_detections(
                tracks_of_color,
                dets_of_color,
                now_s=now_s,
            )
            self._spawn_tracks(
                dets_of_color,
                matched_indices,
                now_s=now_s,
            )

        self._expire_pending(now_s)
        self._update_carried_tracks(
            now_s,
            robots,
        )
        self._expire_tracks(
            now_s,
            occluders,
        )
        self._prev_robots = {robot.name: robot for robot in robots}
        return self._collect_active_tracks()
