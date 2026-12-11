"""Worker-only certification of a supplied nominal push candidate and captured scene.

No mission execution, future arrival robustness or delivery success is implied.
The actual executor must revalidate observations, authority and all runtime guards.
"""

import math
from dataclasses import dataclass, fields, replace

from fleet_core.constants import (
    CUBE_SIZE_M,
    MIN_OBSERVATION_CONFIDENCE,
    NOMINAL_RED_CHASSIS_CLEARANCE_M,
    ROBOT_CHASSIS_LENGTH_M,
    ROBOT_CHASSIS_WIDTH_M,
    CubeColor,
    PushMode,
)
from fleet_core.navigation import (
    CircularObstacle,
    NavigationConfig,
    Point2D,
    PushPlan,
    compute_approach_pose,
    distance_point_to_segment,
    is_inside_virtual_margin,
)
from fleet_core.observed_push_corridor import (
    MIN_NON_TARGET_RESERVE_M,
    NOMINAL_CONTACT_OFFSET_M,
    is_observed_push_corridor_safe,
)
from fleet_core.reapproach_transition import ReapproachPlan, plan_reapproach_transition
from fleet_core.types import CubeObservation, Pose2D

MAX_NOMINAL_PUSH_STAGES = 3
GEOMETRY_ROUNDOFF = 1e-9
POINT_COMPONENT_COUNT = 2
CIRCLE_COMPONENT_COUNT = 3
CHASSIS_RADIUS_M = math.hypot(ROBOT_CHASSIS_LENGTH_M, ROBOT_CHASSIS_WIDTH_M) / 2.0
CUBE_RADIUS_M = math.sqrt(2.0) * CUBE_SIZE_M / 2.0


@dataclass(frozen=True)
class ValidatedPushCandidate:
    """Captures a conditional nominal certificate, never live motion authority.

    Initial ingress begins at the supplied observed pose. Transition index i
    certifies the released nominal arrival at push waypoint i before push i+1.
    Peer circles remain exactly the caller's captured static occupancy assumption.
    """

    start: Pose2D
    target: CubeObservation
    plan: PushPlan
    other_cubes: tuple[CubeObservation, ...]
    peer_obstacles: tuple[CircularObstacle, ...]
    navigation: NavigationConfig
    release_distance_m: float
    initial_ingress: ReapproachPlan
    transitions: tuple[ReapproachPlan, ...]

    def __post_init__(self) -> None:
        """Rejects mutable or structurally inconsistent certificate payloads."""
        if not _valid_inputs(
            self.start,
            self.target,
            self.plan,
            other_cubes=self.other_cubes,
            peers=self.peer_obstacles,
            navigation=self.navigation,
            release_distance_m=self.release_distance_m,
        ) or not isinstance(self.initial_ingress, ReapproachPlan):
            raise ValueError("Candidate certificate requires valid immutable captured inputs")
        if (
            not isinstance(self.transitions, tuple)
            or len(self.transitions) != len(self.plan.waypoints) - 1
            or any(not isinstance(p, ReapproachPlan) for p in self.transitions)
        ):
            raise ValueError("Every between-push transition needs its own immutable proof")
        if (
            self.initial_ingress.stages[0].start != self.start
            or self.initial_ingress.stages[-1].waypoints[-1] != self.plan.approach_pose
        ):
            raise ValueError("Initial ingress must join actual start to the first stance")
        if self.initial_ingress.stages[0].waypoints[-1] != self.start:
            raise ValueError("Initial ingress must not invent a prior contact backoff")
        points = ((self.target.x_m, self.target.y_m), *self.plan.waypoints)
        for index, proof in enumerate(self.transitions):
            incoming = compute_approach_pose(
                points[index], points[index + 1], offset_m=self.navigation.approach_offset_m
            )
            outgoing = compute_approach_pose(
                points[index + 1], points[index + 2], offset_m=self.navigation.approach_offset_m
            )
            contact = _contact_pose(points[index + 1], incoming.theta_rad)
            retreat = Pose2D(
                contact.x_m - self.release_distance_m * math.cos(contact.theta_rad),
                contact.y_m - self.release_distance_m * math.sin(contact.theta_rad),
                contact.theta_rad,
            )
            if (
                not _same_pose(proof.stages[0].start, contact)
                or not _same_pose(proof.stages[0].waypoints[-1], retreat)
                or not _same_pose(proof.stages[-1].waypoints[-1], outgoing)
            ):
                raise ValueError("Transition proof must match its nominal contact and next stance")


def validate_push_candidate(
    start: Pose2D,
    target: CubeObservation,
    plan: PushPlan,
    *,
    other_cubes: tuple[CubeObservation, ...],
    peer_obstacles: tuple[CircularObstacle, ...],
    navigation: NavigationConfig,
    release_distance_m: float,
) -> ValidatedPushCandidate | None:
    """Certifies at most three pushes and their explicit nominal approach maneuvers.

    This expensive pure search belongs in a worker. It has no 500 ms guarantee.
    Supplied peer occupancy is never replaced by a hypothetical holding location.
    Nonzero requested arrival uncertainty is unsupported and fails closed.
    """
    if not _valid_inputs(
        start,
        target,
        plan,
        other_cubes=other_cubes,
        peers=peer_obstacles,
        navigation=navigation,
        release_distance_m=release_distance_m,
    ):
        return None
    reserve = max(
        MIN_NON_TARGET_RESERVE_M,
        navigation.corridor_half_width_m - NOMINAL_RED_CHASSIS_CLEARANCE_M,
        navigation.red_transit_radius_m - NOMINAL_RED_CHASSIS_CLEARANCE_M,
    )
    points = ((target.x_m, target.y_m), *plan.waypoints)
    stances = tuple(
        compute_approach_pose(a, b, offset_m=navigation.approach_offset_m)
        for a, b in zip(points[:-1], points[1:], strict=True)
    )
    if not _same_pose(stances[0], plan.approach_pose):
        return None
    for a, b, stance in zip(points[:-1], points[1:], stances, strict=True):
        observed = replace(target, x_m=a[0], y_m=a[1])
        if (
            not is_inside_virtual_margin(
                (stance.x_m, stance.y_m), margin_m=navigation.border_margin_m
            )
            or not is_observed_push_corridor_safe(
                observed,
                b,
                other_cubes=other_cubes,
                approach_offset_m=navigation.approach_offset_m,
                reserve_m=reserve,
                arrival_reserve_m=navigation.stage_arrival_reserve_m,
            )
            or not _push_peer_clear(a, b, stance, peers=peer_obstacles, reserve_m=reserve)
        ):
            return None
    initial = _maneuver(
        start,
        target,
        plan.approach_pose,
        other_cubes=other_cubes,
        peers=peer_obstacles,
        navigation=navigation,
        reserve_m=reserve,
        backoff_m=0.0,
    )
    if initial is None:
        return None
    transitions = []
    for index, point in enumerate(plan.waypoints[:-1]):
        heading = stances[index].theta_rad
        contact = _contact_pose(point, heading)
        observed = replace(target, x_m=point[0], y_m=point[1])
        proof = _maneuver(
            contact,
            observed,
            stances[index + 1],
            other_cubes=other_cubes,
            peers=peer_obstacles,
            navigation=navigation,
            reserve_m=reserve,
            backoff_m=release_distance_m,
        )
        if proof is None:
            return None
        transitions.append(proof)
    return ValidatedPushCandidate(
        start,
        target,
        plan,
        other_cubes,
        peer_obstacles,
        navigation,
        release_distance_m,
        initial,
        tuple(transitions),
    )


def _contact_pose(point: Point2D, heading: float) -> Pose2D:
    """Rounds nominal contact coordinates away from cargo, never into its body."""
    cosine, sine = math.cos(heading), math.sin(heading)
    return Pose2D(
        math.nextafter(
            point[0] - NOMINAL_CONTACT_OFFSET_M * cosine, -math.inf if cosine > 0.0 else math.inf
        ),
        math.nextafter(
            point[1] - NOMINAL_CONTACT_OFFSET_M * sine, -math.inf if sine > 0.0 else math.inf
        ),
        heading,
    )


def _maneuver(
    start: Pose2D,
    target: CubeObservation,
    goal: Pose2D,
    *,
    other_cubes: tuple[CubeObservation, ...],
    peers: tuple[CircularObstacle, ...],
    navigation: NavigationConfig,
    reserve_m: float,
    backoff_m: float,
) -> ReapproachPlan | None:
    stages = plan_reapproach_transition(
        start,
        target,
        goal,
        other_cubes=other_cubes,
        peer_obstacles=peers,
        reserve_m=reserve_m,
        backoff_distance_m=backoff_m,
    )
    if stages is None or any(
        not is_inside_virtual_margin((p.x_m, p.y_m), margin_m=navigation.border_margin_m)
        for stage in stages
        for p in (stage.start, *stage.waypoints)
    ):
        return None
    return ReapproachPlan(stages)


def _push_peer_clear(
    a: Point2D,
    b: Point2D,
    stance: Pose2D,
    *,
    peers: tuple[CircularObstacle, ...],
    reserve_m: float,
) -> bool:
    finish = (
        b[0] - NOMINAL_CONTACT_OFFSET_M * math.cos(stance.theta_rad),
        b[1] - NOMINAL_CONTACT_OFFSET_M * math.sin(stance.theta_rad),
    )
    for x, y, supplied in peers:
        combined = max(supplied, 2.0 * CHASSIS_RADIUS_M + reserve_m)
        if (
            distance_point_to_segment((x, y), (stance.x_m, stance.y_m), finish) < combined
            or distance_point_to_segment((x, y), a, b) < combined - CHASSIS_RADIUS_M + CUBE_RADIUS_M
        ):
            return False
    return True


def _same_pose(a: Pose2D, b: Pose2D) -> bool:
    return (
        math.hypot(a.x_m - b.x_m, a.y_m - b.y_m) <= GEOMETRY_ROUNDOFF
        and abs(math.remainder(a.theta_rad - b.theta_rad, math.tau)) <= GEOMETRY_ROUNDOFF
    )


def _valid_inputs(
    start: Pose2D,
    target: CubeObservation,
    plan: PushPlan,
    *,
    other_cubes: tuple[CubeObservation, ...],
    peers: tuple[CircularObstacle, ...],
    navigation: NavigationConfig,
    release_distance_m: float,
) -> bool:
    if (
        not isinstance(start, Pose2D)
        or not isinstance(target, CubeObservation)
        or not isinstance(plan, PushPlan)
        or not isinstance(plan.approach_pose, Pose2D)
        or not isinstance(navigation, NavigationConfig)
        or not isinstance(other_cubes, tuple)
        or not isinstance(peers, tuple)
        or not isinstance(plan.waypoints, tuple)
        or not 1 <= len(plan.waypoints) <= MAX_NOMINAL_PUSH_STAGES
    ):
        return False
    if (
        any(not isinstance(c, CubeObservation) for c in other_cubes)
        or any(not isinstance(p, tuple) or len(p) != POINT_COMPONENT_COUNT for p in plan.waypoints)
        or any(not isinstance(p, tuple) or len(p) != CIRCLE_COMPONENT_COUNT for p in peers)
    ):
        return False
    if not isinstance(navigation.break_offsets_m, tuple) or not isinstance(
        navigation.break_fractions, tuple
    ):
        return False
    values = (
        release_distance_m,
        *(v for p in (start, plan.approach_pose) for v in (p.x_m, p.y_m, p.theta_rad)),
        *(v for c in (target, *other_cubes) for v in (c.x_m, c.y_m, c.confidence)),
        *(v for p in (*plan.waypoints, *peers) for v in p),
        *(
            v
            for f in fields(navigation)
            for v in (
                getattr(navigation, f.name)
                if isinstance(getattr(navigation, f.name), tuple)
                else (getattr(navigation, f.name),)
            )
        ),
    )
    return (
        all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)
        and plan.mode in (PushMode.DIRECT, PushMode.TWO_STAGE, PushMode.BORDER_SWEEP)
        and target.color in (CubeColor.BLUE, CubeColor.YELLOW)
        and MIN_OBSERVATION_CONFIDENCE <= target.confidence <= 1.0
        and all(0.0 <= c.confidence <= 1.0 for c in other_cubes)
        and len({c.cube_id for c in (target, *other_cubes)}) == len(other_cubes) + 1
        and release_distance_m >= 0.0
        and navigation.stage_arrival_reserve_m == 0.0
        and navigation.border_margin_m >= 0.0
        and all(radius >= 0.0 for _, _, radius in peers)
    )
