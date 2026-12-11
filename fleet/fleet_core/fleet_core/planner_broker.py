"""Single-owner immutable planning mailbox, without execution or motion authority.

The caller serializes these methods. A worker receives only PlanningRequest and
returns PlanningResult; no thread, process, clock, FSM or ROS object is retained.
Admission confirms identity/freshness, not geometric safety or actuation authority.
"""

import math
from dataclasses import dataclass, fields, is_dataclass, replace
from enum import StrEnum
from typing import Literal

from fleet_core.constants import PEER_PLAN_TIMEOUT_S, PlannerState
from fleet_core.mission import MissionConfig, MissionDecision
from fleet_core.navigation import NavigationConfig, Point2D, PushPlan
from fleet_core.reapproach_transition import MIN_NON_TARGET_RESERVE_M, ReapproachPlan
from fleet_core.types import CubeObservation, PlanSnapshot, Pose2D, RobotObservation

XY_COORDINATE_COUNT = 2
CIRCLE_COMPONENT_COUNT = 3


class PlanningKind(StrEnum):
    """Identifies a pure search boundary, not a controller action."""

    MISSION = "mission"
    PUSH = "push"
    TRANSIT = "transit"
    ORIENTED_INGRESS = "oriented_ingress"
    COOPERATIVE_HOLD = "cooperative_hold"
    CUBE_TRANSIT = "cube_transit"
    REAPPROACH = "reapproach"


class PlanningStatus(StrEnum):
    """Separates missing work, search outcomes and invalidated lifecycle states."""

    IDLE = "idle"
    PENDING = "pending"
    FEASIBLE = "feasible"
    UNREACHABLE = "unreachable"
    NO_MISSION = "no_mission"
    FAILED = "failed"
    CANCELLED = "cancelled"
    TIMED_OUT = "timed_out"
    STALE = "stale"


@dataclass(frozen=True)
class MissionQuery:
    """Captures every semantic argument to select_target_cube, without shared cache."""

    own_pose: Pose2D
    cubes: tuple[CubeObservation, ...]
    now_s: float
    config: MissionConfig
    current_target_id: int | None
    peer_plan: PlanSnapshot | None
    excluded_ids: frozenset[int]

    def __post_init__(self) -> None:
        """Rejects mutable or nonfinite captured inputs."""
        _require_immutable(self)
        if not isinstance(self.config, MissionConfig) or not isinstance(self.own_pose, Pose2D):
            raise ValueError("Mission queries require actual mission config and own pose")
        if not isinstance(self.cubes, tuple) or any(
            not isinstance(cube, CubeObservation) for cube in self.cubes
        ):
            raise ValueError("Mission queries require immutable cube observations")
        if not isinstance(self.excluded_ids, frozenset):
            raise ValueError("Mission exclusions must be a frozen set")
        if len({cube.cube_id for cube in self.cubes}) != len(self.cubes):
            raise ValueError("Mission cube identities must be unique")


@dataclass(frozen=True)
class PushQuery:
    """Captures the exact target, destination and non-target obstacle positions."""

    cube_xy: Point2D
    goal_xy: Point2D
    obstacles: tuple[Point2D, ...]
    config: NavigationConfig

    def __post_init__(self) -> None:
        """Rejects mutable or nonfinite captured inputs."""
        _require_immutable(self)
        if not isinstance(self.config, NavigationConfig):
            raise ValueError("Push queries require actual navigation configuration")
        for point in (self.cube_xy, self.goal_xy, *self.obstacles):
            _validate_point(point)


@dataclass(frozen=True)
class TransitQuery:
    """Captures prepared circular obstacles, including caller-selected peer radii."""

    start_xy: Point2D
    goal_xy: Point2D
    obstacles: tuple[tuple[float, float, float], ...]
    config: NavigationConfig

    def __post_init__(self) -> None:
        """Rejects mutable or nonfinite captured inputs."""
        _require_immutable(self)
        _validate_circles(self.obstacles)
        if not isinstance(self.config, NavigationConfig):
            raise ValueError("Transit queries require actual navigation configuration")
        _validate_point(self.start_xy)
        _validate_point(self.goal_xy)


@dataclass(frozen=True)
class OrientedIngressQuery:
    """Captures one actual or desired yaw query; it never requests a command."""

    start: Pose2D
    goal: Pose2D
    target: CubeObservation
    obstacles: tuple[tuple[float, float, float], ...]
    border_margin_m: float

    def __post_init__(self) -> None:
        """Rejects mutable or nonfinite captured inputs."""
        _require_immutable(self)
        _validate_circles(self.obstacles)
        if (
            not isinstance(self.start, Pose2D)
            or not isinstance(self.goal, Pose2D)
            or not isinstance(self.target, CubeObservation)
            or self.border_margin_m < 0
        ):
            raise ValueError("Oriented queries require poses, target and nonnegative border margin")


@dataclass(frozen=True)
class CooperativeHoldQuery:
    """Captures all inputs to the multi-search cooperative holding selector."""

    own_pose: Pose2D
    current: Pose2D
    peer_pose: Pose2D
    peer_plan: PlanSnapshot
    cubes: tuple[CubeObservation, ...]
    navigation: NavigationConfig
    now_s: float
    peer_release_distance_assumption_m: float | None = None

    def __post_init__(self) -> None:
        """Rejects missing geometry or mutable worker inputs."""
        _require_immutable(self)
        if not all(
            isinstance(pose, Pose2D) for pose in (self.own_pose, self.current, self.peer_pose)
        ) or not isinstance(self.peer_plan, PlanSnapshot):
            raise ValueError("Holding queries require actual poses and peer intent")
        if not isinstance(self.navigation, NavigationConfig):
            raise ValueError("Holding queries require actual navigation configuration")
        if (
            self.peer_release_distance_assumption_m is not None
            and self.peer_release_distance_assumption_m < 0
        ):
            raise ValueError("Peer release assumption must be nonnegative")
        _validate_cubes(self.cubes)


@dataclass(frozen=True)
class CubeTransitQuery:
    """Captures all noncontact cubes, peer circles and the explicit route reserve."""

    start: Pose2D
    goal: Pose2D
    cubes: tuple[CubeObservation, ...]
    peer_obstacles: tuple[tuple[float, float, float], ...]
    reserve_m: float

    def __post_init__(self) -> None:
        """Rejects missing geometry or mutable worker inputs."""
        _require_immutable(self)
        _validate_cubes(self.cubes)
        _validate_circles(self.peer_obstacles)
        if not isinstance(self.start, Pose2D) or not isinstance(self.goal, Pose2D):
            raise ValueError("Cube transit queries require actual poses")
        if self.reserve_m < 0:
            raise ValueError("Cube transit reserve cannot be negative")


@dataclass(frozen=True)
class ReapproachQuery:
    """Captures an observed release/reposition transition with explicit safety distances."""

    start: Pose2D
    target: CubeObservation
    next_approach: Pose2D
    other_cubes: tuple[CubeObservation, ...]
    peer_obstacles: tuple[tuple[float, float, float], ...]
    reserve_m: float
    backoff_distance_m: float

    def __post_init__(self) -> None:
        """Rejects missing geometry, duplicate identities and reduced clearance."""
        _require_immutable(self)
        _validate_cubes(self.other_cubes)
        _validate_circles(self.peer_obstacles)
        if (
            not isinstance(self.start, Pose2D)
            or not isinstance(self.next_approach, Pose2D)
            or not isinstance(self.target, CubeObservation)
        ):
            raise ValueError("Reapproach requires observed poses and target identity")
        if self.target.cube_id in {cube.cube_id for cube in self.other_cubes}:
            raise ValueError("Reapproach target cannot also be a non-target obstacle")
        if self.reserve_m < MIN_NON_TARGET_RESERVE_M or self.backoff_distance_m < 0:
            raise ValueError("Reapproach requires full reserve and nonnegative release distance")


def _validate_cubes(cubes: tuple[CubeObservation, ...]) -> None:
    if not isinstance(cubes, tuple) or any(not isinstance(c, CubeObservation) for c in cubes):
        raise ValueError("Queries require immutable cube observations")
    if len({c.cube_id for c in cubes}) != len(cubes):
        raise ValueError("Query cube identities must be unique")


PlanningQuery = (
    MissionQuery
    | PushQuery
    | TransitQuery
    | OrientedIngressQuery
    | CooperativeHoldQuery
    | CubeTransitQuery
    | ReapproachQuery
)


@dataclass(frozen=True)
class PlanningScene:
    """Captures exact immutable geometry and intent; revisions are caller-owned.

    Excludes raw frame receipt time so a new identical frame can reuse geometry.
    Configuration revisions must include settings outside NavigationConfig. The
    future adapter must capture every query input before using this boundary.
    """

    revision: int
    config_revision: int
    navigation: NavigationConfig
    robot_name: str
    start: Pose2D
    goal: Pose2D
    cubes: tuple[CubeObservation, ...]
    robots: tuple[RobotObservation, ...]
    target_id: int | None
    stage_index: int
    peer_plan: PlanSnapshot | None = None
    query: PlanningQuery | None = None

    def __post_init__(self) -> None:
        """Rejects mutable or nonfinite snapshot data at the boundary."""
        if not isinstance(self.cubes, tuple) or not isinstance(self.robots, tuple):
            raise ValueError("Planning observations must be immutable tuples")
        _require_immutable(self)
        identifiers = (self.revision, self.config_revision, self.stage_index)
        if any(type(value) is not int or value < 0 for value in identifiers):
            raise ValueError("Planning revisions and stage index must be nonnegative")


@dataclass(frozen=True)
class PlanningContext:
    """Captures explicit execution/configuration and peer occupancy authority context.

    A never-seen peer is an explicit standalone policy, not missing context. After an
    observation, the caller retains its occupancy rather than reverting to that policy.
    Phase generation changes on semantic transitions, including A-to-B-to-A sequences.
    """

    phase: PlannerState
    phase_generation: int
    config_revision: int
    peer_name: str
    peer_pose: Pose2D | None
    peer_occupancy: tuple[tuple[float, float, float], ...]
    peer_state: Literal["observed", "retained", "never_seen_policy"]
    peer_plan_fresh: bool
    configuration: tuple[object, ...]

    def __post_init__(self) -> None:
        """Rejects unspecified or internally inconsistent authority context."""
        _require_immutable(self)
        if (not isinstance(self.phase, PlannerState) or self.phase == PlannerState.WAIT
                or type(self.phase_generation) is not int or self.phase_generation < 0
                or type(self.config_revision) is not int or self.config_revision <= 0
                or not isinstance(self.peer_name, str) or not self.peer_name.strip()
                or type(self.peer_plan_fresh) is not bool
                or not isinstance(self.configuration, tuple) or not self.configuration
                or any(not is_dataclass(config) or isinstance(config, type)
                       or not config.__dataclass_params__.frozen for config in self.configuration)):
            raise ValueError("Planning context requires explicit phase, configuration and peer")
        _validate_circles(self.peer_occupancy)
        if self.peer_state == "never_seen_policy":
            if self.peer_pose is not None or self.peer_occupancy:
                raise ValueError("Never-seen policy cannot erase an observed occupancy")
        elif self.peer_state in ("observed", "retained"):
            if (not isinstance(self.peer_pose, Pose2D) or not self.peer_occupancy
                    or any(radius <= 0 for _, _, radius in self.peer_occupancy)
                    or self.peer_occupancy[0][:2] != (self.peer_pose.x_m, self.peer_pose.y_m)):
                raise ValueError("Known peers require explicit retained pose and occupancy")
        else:
            raise ValueError("Peer occupancy state must be explicit")


@dataclass(frozen=True)
class CurrentPlanningObservation:
    """Records a separate current receipt and validation without rewriting worker capture."""

    scene: PlanningScene
    context: PlanningContext
    received_at_s: float
    validated_at_s: float

    def __post_init__(self) -> None:
        """Requires full current own/peer geometry, typed query and local time provenance."""
        _require_immutable(self)
        _finite_times(self.received_at_s, self.validated_at_s)
        if (not isinstance(self.scene, PlanningScene)
                or not isinstance(self.context, PlanningContext)
                or self.received_at_s > self.validated_at_s
                or self.scene.config_revision != self.context.config_revision
                or not isinstance(self.scene.query, (
                    MissionQuery, PushQuery, TransitQuery, OrientedIngressQuery,
                    CooperativeHoldQuery, CubeTransitQuery, ReapproachQuery,
                ))):
            raise ValueError("Current observation requires a complete scene and context")
        _validate_current_robots(self.scene, self.context)
        _validate_cubes(self.scene.cubes)
        peer = self.scene.peer_plan
        fresh = peer is not None and (
            0 <= self.validated_at_s - peer.received_at_s <= PEER_PLAN_TIMEOUT_S
        )
        if (fresh != self.context.peer_plan_fresh
                or (peer is not None and peer.name != self.context.peer_name)):
            raise ValueError("Peer freshness class must describe current intent")
        if isinstance(self.scene.query, (MissionQuery, CooperativeHoldQuery)) and (
            self.scene.query.peer_plan != peer
            or self.scene.query.now_s != self.validated_at_s
        ):
            raise ValueError("Query and current scene must capture the same peer intent")


def _validate_current_robots(scene: PlanningScene, context: PlanningContext) -> None:
    robots = scene.robots
    if (any(not isinstance(robot, RobotObservation) for robot in robots)
            or len({robot.name for robot in robots}) != len(robots)
            or scene.robot_name == context.peer_name):
        raise ValueError("Current robot identities must be unique")
    own = next((robot for robot in robots if robot.name == scene.robot_name), None)
    if own is None or Pose2D(own.x_m, own.y_m, own.theta_rad) != scene.start:
        raise ValueError("Current scene requires observed own pose")
    peer = next((robot for robot in robots if robot.name == context.peer_name), None)
    if context.peer_state == "observed":
        if peer is None or Pose2D(peer.x_m, peer.y_m, peer.theta_rad) != context.peer_pose:
            raise ValueError("Observed peer context requires matching current geometry")
    elif peer is not None:
        raise ValueError("A present peer cannot be described as retained or never seen")


@dataclass(frozen=True)
class PlanningRequest:
    """Identifies one snapshot-bound task with local monotonic time bounds."""

    epoch: int
    generation: int
    kind: PlanningKind
    scene: PlanningScene
    observed_at_s: float
    requested_at_s: float
    deadline_s: float
    validation_context: PlanningContext | None = None

    def __post_init__(self) -> None:
        """Rejects invalid direct construction before a request crosses the boundary."""
        if (
            type(self.epoch) is not int
            or type(self.generation) is not int
            or self.epoch < 0
            or self.generation <= 0
        ):
            raise ValueError("Epoch must be nonnegative and generation a positive integer")
        if not isinstance(self.kind, PlanningKind) or not isinstance(self.scene, PlanningScene):
            raise ValueError("Requests require a known planning kind and immutable scene")
        _finite_times(self.observed_at_s, self.requested_at_s, self.deadline_s)
        if self.observed_at_s > self.requested_at_s or self.deadline_s <= self.requested_at_s:
            raise ValueError("Request observation/deadline ordering is invalid")


PlanValue = MissionDecision | PushPlan | Pose2D | ReapproachPlan | tuple[Point2D, ...]


@dataclass(frozen=True)
class PlanningResult:
    """Carries a search outcome, never a velocity command or lease operation."""

    request: PlanningRequest
    status: PlanningStatus
    value: PlanValue | None
    error_type: str | None = None
    source_request: PlanningRequest | None = None

    def __post_init__(self) -> None:
        """Validates immutable search outcome shape, not geometric feasibility."""
        _require_immutable(self)
        allowed = (
            PlanningStatus.FEASIBLE,
            PlanningStatus.UNREACHABLE,
            PlanningStatus.NO_MISSION,
            PlanningStatus.FAILED,
        )
        if self.status not in allowed:
            raise ValueError("Workers return only completed search outcomes")
        if self.status == PlanningStatus.NO_MISSION and self.request.kind != PlanningKind.MISSION:
            raise ValueError("Only mission queries can report no eligible mission")
        if (self.status == PlanningStatus.FAILED) != bool(self.error_type):
            raise ValueError("Only failed searches carry an exception type")
        if (self.status == PlanningStatus.FEASIBLE) != (self.value is not None):
            raise ValueError("Only feasible results carry a plan")
        expected_type = {
            PlanningKind.MISSION: MissionDecision,
            PlanningKind.PUSH: PushPlan,
            PlanningKind.TRANSIT: tuple,
            PlanningKind.ORIENTED_INGRESS: tuple,
            PlanningKind.CUBE_TRANSIT: tuple,
            PlanningKind.COOPERATIVE_HOLD: Pose2D,
            PlanningKind.REAPPROACH: ReapproachPlan,
        }[self.request.kind]
        if self.value is not None and not isinstance(self.value, expected_type):
            raise ValueError("Result payload does not match its planning query kind")
        if isinstance(self.value, tuple) and (
            not self.value
            or any(
                not isinstance(point, tuple)
                or len(point) != XY_COORDINATE_COUNT
                or any(not isinstance(coordinate, (int, float)) for coordinate in point)
                for point in self.value
            )
        ):
            raise ValueError("Feasible transit paths require nonempty finite XY points")


@dataclass(frozen=True)
class PlanningPoll:
    """Reports lifecycle admission; geometric command guards remain mandatory."""

    status: PlanningStatus
    result: PlanningResult | None = None
    observation: CurrentPlanningObservation | None = None


def _validate_point(point: Point2D) -> None:
    if (
        not isinstance(point, tuple)
        or len(point) != XY_COORDINATE_COUNT
        or any(not isinstance(value, (int, float)) for value in point)
    ):
        raise ValueError("Planning points require finite XY coordinates")


def _validate_circles(obstacles: tuple[tuple[float, float, float], ...]) -> None:
    if any(
        not isinstance(circle, tuple)
        or len(circle) != CIRCLE_COMPONENT_COUNT
        or any(not isinstance(value, (int, float)) for value in circle)
        or circle[-1] < 0
        for circle in obstacles
    ):
        raise ValueError("Obstacles require finite XY coordinates and nonnegative radius")


def _require_immutable(value: object) -> None:
    if value is None or isinstance(value, (str, int, bool)):
        return
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError("Planning data must be finite")
        return
    if isinstance(value, (tuple, frozenset)):
        for item in value:
            _require_immutable(item)
        return
    if is_dataclass(value) and not isinstance(value, type):
        if not value.__dataclass_params__.frozen:
            raise ValueError("Planning data classes must be frozen")
        for field in fields(value):
            _require_immutable(getattr(value, field.name))
        return
    raise ValueError("Planning data must contain only immutable values")


def _finite_times(*values: float) -> None:
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Planning times must be finite")


class PlannerBroker:
    """Bounds storage to one running task, latest pending task and exact cache.

    This is deliberately not thread-safe: the control-side owner calls complete
    after receiving a worker message. Cancellation does not pretend running work
    has stopped; its slot remains occupied until its completion is acknowledged.
    """

    def __init__(self) -> None:
        """Initializes an empty mailbox with no execution backend."""
        self._epoch = 0
        self._generation = 0
        self._active: PlanningRequest | None = None
        self._pending: PlanningRequest | None = None
        self._running: PlanningRequest | None = None
        self._result: PlanningResult | None = None
        self._cache: PlanningResult | None = None
        self._status = PlanningStatus.IDLE

    def submit(
        self,
        scene: PlanningScene,
        *,
        kind: PlanningKind,
        observed_at_s: float,
        now_s: float,
        deadline_s: float,
        observation: CurrentPlanningObservation | None = None,
    ) -> PlanningRequest:
        """Replaces pending work; identical in-flight geometry does not restart it.

        A cache hit is a candidate with the new observation timestamp, because the
        caller supplies a fresh exactly equal scene. Poll still checks freshness.
        """
        _finite_times(observed_at_s, now_s, deadline_s)
        if observed_at_s > now_s or deadline_s <= now_s:
            raise ValueError("Observation cannot be future and deadline must be future")
        context = None
        if observation is not None:
            if (not isinstance(observation, CurrentPlanningObservation)
                    or observation.scene != scene or observation.received_at_s != observed_at_s
                    or observation.validated_at_s != now_s):
                raise ValueError("Capture witness must match original scene and local times")
            context = observation.context
        active = self._active
        if (
            active is not None
            and self._status == PlanningStatus.PENDING
            and active.scene == scene
            and active.kind == kind
            and active.validation_context == context
            and now_s <= active.deadline_s
        ):
            return active
        self._generation += 1
        request = PlanningRequest(
            self._epoch, self._generation, kind, scene, observed_at_s, now_s, deadline_s, context
        )
        self._active = request
        self._pending = request
        self._result = None
        self._status = PlanningStatus.PENDING
        if self._cache is not None:
            cached = self._cache
            if (cached.request.scene == scene and cached.request.kind == kind
                    and cached.request.validation_context == context
                    and (context is None or now_s <= cached.request.deadline_s)):
                self._pending = None
                self._result = PlanningResult(
                    request, cached.status, cached.value,
                    source_request=cached.source_request or cached.request,
                )
                self._status = cached.status
        return request

    def take(self, *, now_s: float) -> PlanningRequest | None:
        """Takes pending work only when the prior worker task has actually returned."""
        _finite_times(now_s)
        if self._pending is not None and now_s < self._pending.requested_at_s:
            self._discard(PlanningStatus.STALE)
        if self._pending is not None and now_s > self._pending.deadline_s:
            self._discard(PlanningStatus.TIMED_OUT)
        if self._running is not None or self._pending is None:
            return None
        self._running = self._pending
        self._pending = None
        return self._running

    def complete(self, result: PlanningResult) -> bool:
        """Acknowledges the running request and stores only the latest matching result.

        A true return means stored, not safe to execute. Poll must still check the
        current scene, deadline and observation age on the control owner's clock.
        """
        if result.request != self._running:
            return False
        self._running = None
        if result.request != self._active or result.request.epoch != self._epoch:
            return False
        self._result = result
        self._cache = None if result.status == PlanningStatus.FAILED else result
        self._status = result.status
        return True

    def poll(
        self, scene: PlanningScene, *, now_s: float, max_age_s: float,
        observation: CurrentPlanningObservation | None = None,
    ) -> PlanningPoll:
        """Admits legacy capture age or an explicitly opted-in fresh current witness."""
        _finite_times(now_s, max_age_s)
        if max_age_s < 0:
            raise ValueError("Observation age bound must be nonnegative")
        active = self._active
        if active is not None:
            if now_s > active.deadline_s:
                self._discard(PlanningStatus.TIMED_OUT)
            elif now_s < active.requested_at_s or not _observation_matches(
                active, scene, observation, now_s=now_s, max_age_s=max_age_s
            ):
                self._discard(PlanningStatus.STALE)
        admitted_observation = observation if self._active is not None else None
        return PlanningPoll(self._status, self._result, admitted_observation)

    def cancel(self) -> None:
        """Invalidates current work without pretending the running worker stopped."""
        self._discard(PlanningStatus.CANCELLED)

    def invalidate(self) -> None:
        """Advances the safety epoch on Stop/loss/reset; never re-arms any controller."""
        self._epoch += 1
        self._discard(PlanningStatus.CANCELLED)

    def _discard(self, status: PlanningStatus) -> None:
        self._active = None
        self._pending = None
        self._result = None
        self._cache = None
        self._status = status


def _observation_matches(
    request: PlanningRequest, scene: PlanningScene,
    observation: CurrentPlanningObservation | None, *, now_s: float, max_age_s: float,
) -> bool:
    if request.validation_context is None:
        return (observation is None and request.scene == scene
                and 0 <= now_s - request.observed_at_s <= max_age_s)
    if (not isinstance(observation, CurrentPlanningObservation)
            or observation.validated_at_s != now_s
            or observation.scene != scene
            or request.validation_context != observation.context
            or not 0 <= now_s - observation.received_at_s <= max_age_s):
        return False
    return _current_scene_matches(request.scene, scene)


def _current_scene_matches(captured: PlanningScene, current: PlanningScene) -> bool:
    # Local import avoids the explicit query-schema/comparison dependency cycle.
    from fleet_core.planning_semantics import current_observation_semantically_equal  # noqa: PLC0415

    peer = _same_peer_intent(captured.peer_plan, current.peer_plan)
    query = current.query
    if type(query) is type(captured.query) and isinstance(
        query, (MissionQuery, CooperativeHoldQuery)
    ):
        query = replace(
            query, now_s=captured.query.now_s,
            peer_plan=_same_peer_intent(captured.query.peer_plan, query.peer_plan),
        )
    comparison = replace(current, peer_plan=peer, query=query)
    return current_observation_semantically_equal(captured, comparison)


def _same_peer_intent(
    captured: PlanSnapshot | None, current: PlanSnapshot | None
) -> PlanSnapshot | None:
    if captured is not None and current is not None:
        normalized = replace(current, received_at_s=captured.received_at_s)
        if normalized == captured:
            return captured
    return current
