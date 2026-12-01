"""Multi-object tracking with greedy nearest-neighbor data association for cubes."""

import math
from collections.abc import Sequence
from dataclasses import dataclass

from overhead_core.constants import (
    CUBE_MAX_ASSOC_DISTANCE_M,
    CUBE_MAX_SPEED_MPS,
    CUBE_OCCLUDED_GRACE_S,
    CUBE_OCCLUDED_MIN_CONFIDENCE,
    CUBE_OCCLUSION_RADIUS_M,
    DEFAULT_GRACE_S,
    DEFAULT_MAX_JUMP_M,
)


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
        """
        self._max_jump_m = max_jump_m
        self._grace_s = grace_s
        self._max_speed_mps = max_speed_mps
        self._max_assoc_distance_m = max_assoc_distance_m
        self._occlusion_radius_m = occlusion_radius_m
        self._occluded_grace_s = occluded_grace_s
        self._occluded_min_confidence = occluded_min_confidence
        self._next_id = 1
        self._tracks: dict[int, _Track] = {}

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

        return matched_det_indices

    def _spawn_tracks(
        self,
        detections: list[tuple[str, float, float, float]],
        matched_indices: set[int],
        *,
        now_s: float,
    ) -> None:
        """Creates new tracks for unmatched detections."""
        for d_idx, det in enumerate(detections):
            if d_idx not in matched_indices:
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

            is_occluded = self._is_near_occluder(
                track,
                occluders,
            )
            effective_grace_s = self._occluded_grace_s if is_occluded else self._grace_s
            if dt_s > effective_grace_s:
                expired_track_ids.append(track_id)
                continue

            decay_ratio = max(
                0.0,
                1.0 - (dt_s / effective_grace_s),
            )
            decayed_conf = track.initial_conf * decay_ratio
            if is_occluded:
                track.confidence = max(
                    decayed_conf,
                    self._occluded_min_confidence,
                )
            else:
                track.confidence = decayed_conf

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
    ) -> list[tuple[int, str, float, float, float]]:
        """Updates tracks with a new batch of detections.

        Matches detections to tracks greedily per color. Unmatched tracks survive
        for up to grace_s with decaying confidence, or up to occluded_grace_s with
        a confidence floor when near an occluder. New cubes are assigned incrementing IDs.

        Args:
            detections: List of detections as (color, x_m, y_m, confidence).
            now_s: Current timestamp in seconds.
            occluders: Optional (x_m, y_m) positions of occluders such as robots.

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

        self._expire_tracks(
            now_s,
            occluders,
        )
        return self._collect_active_tracks()
