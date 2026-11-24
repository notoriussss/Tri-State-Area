"""Pure state machine and zone arbiter simulator replacing the Perry arm."""

import threading
from collections import deque
from dataclasses import dataclass

from overhead_core.constants import (
    ERR_PERRY_SIM_EMPTY_ROBOT,
    ERR_PERRY_SIM_INVALID_COLOR_FMT,
    ERR_PERRY_SIM_INVALID_MODE_FMT,
    ERR_PERRY_SIM_INVALID_STATE_FMT,
    ERR_PERRY_SIM_NEGATIVE_CUBES,
    NO_ZONE_OCCUPANT,
    PERRY_ROBOT_NAME,
    PERRY_SIM_DROP_S,
    PERRY_SIM_EVENT_LOG_MAXLEN,
    PERRY_SIM_FULL_CUBES,
    PERRY_SIM_LEASE_S,
    PERRY_SIM_NO_DEADLINE_S,
    PERRY_SIM_NO_TIMESTAMP_S,
    PERRY_SIM_PANEL_EVENT_LIMIT,
    PERRY_SIM_PICK_S,
    PERRY_SIM_QUEUE_TTL_S,
    PERRY_SIM_ZERO_CUBES,
    PERRY_SIM_ZERO_LEASE_S,
    CubeColor,
    PerryEventKind,
    PerrySimMode,
    PerryState,
)


@dataclass(frozen=True)
class PerrySimConfig:
    """Timing and capacity parameters for PerrySimulator."""

    lease_duration_s: float = PERRY_SIM_LEASE_S
    full_cubes: int = PERRY_SIM_FULL_CUBES
    queue_ttl_s: float = PERRY_SIM_QUEUE_TTL_S
    pick_duration_s: float = PERRY_SIM_PICK_S
    drop_duration_s: float = PERRY_SIM_DROP_S
    event_log_maxlen: int = PERRY_SIM_EVENT_LOG_MAXLEN


@dataclass(frozen=True)
class PerryEvent:
    """Immutable audit log entry recorded by PerrySimulator."""

    timestamp: float
    kind: PerryEventKind
    robot: str
    detail: str


@dataclass(frozen=True)
class PerrySimSnapshot:
    """Consistent read-only snapshot of PerrySimulator state at a given timestamp."""

    mode: PerrySimMode
    state: PerryState
    holder: str
    lease_remaining_s: float
    occupant_msg: str
    gate_closed: bool
    zone_cubes: int
    parked_ok: bool
    carrying: bool
    queue: tuple[str, ...]
    delivered_by_color: dict[str, int]
    delivered_total: int
    events: tuple[PerryEvent, ...]


def _parse_mode(mode: PerrySimMode | str) -> PerrySimMode:
    """Validates and converts a mode value to PerrySimMode."""
    if isinstance(mode, PerrySimMode):
        return mode

    cleaned = str(mode).strip().lower()
    try:
        return PerrySimMode(cleaned)
    except ValueError as exc:
        raise ValueError(ERR_PERRY_SIM_INVALID_MODE_FMT.format(mode)) from exc


def _parse_state(state: PerryState | str) -> PerryState:
    """Validates and converts a state value to PerryState."""
    if isinstance(state, PerryState):
        return state

    cleaned = str(state).strip().upper()
    try:
        return PerryState(cleaned)
    except ValueError as exc:
        raise ValueError(ERR_PERRY_SIM_INVALID_STATE_FMT.format(state)) from exc


def _parse_color(color: CubeColor | str) -> CubeColor:
    """Validates and converts a color value to CubeColor."""
    if isinstance(color, CubeColor):
        return color

    cleaned = str(color).strip().lower()
    try:
        return CubeColor(cleaned)
    except ValueError as exc:
        raise ValueError(ERR_PERRY_SIM_INVALID_COLOR_FMT.format(color)) from exc


class PerrySimulator:
    """Pure, clock-injected simulator mirroring Perry's ZoneArbiter and cycle."""

    def __init__(
        self,
        *,
        mode: PerrySimMode = PerrySimMode.AUTO,
        initial_state: PerryState = PerryState.FREE,
        parked_ok: bool = True,
        config: PerrySimConfig | None = None,
    ) -> None:
        """Initializes the Perry simulator with explicit initial mode and state.

        Args:
            mode: Initial simulator mode (AUTO or MANUAL).
            initial_state: Initial PerryState value.
            parked_ok: Initial parked-home verification flag.
            config: Optional timing and capacity configuration.
        """
        self._lock = threading.Lock()
        self._config = config if config is not None else PerrySimConfig()
        self._mode = _parse_mode(mode)
        self._state = _parse_state(initial_state)
        self._parked_ok = bool(parked_ok)
        self._carrying = self._state == PerryState.DROPPING
        self._holder: str = NO_ZONE_OCCUPANT
        self._lease_expires_at_s: float = PERRY_SIM_ZERO_LEASE_S
        self._phase_deadline_s: float = PERRY_SIM_NO_DEADLINE_S
        self._zone_cubes: int = PERRY_SIM_ZERO_CUBES
        self._queue: list[tuple[str, float]] = []
        self._delivered_by_color: dict[str, int] = {color.value: 0 for color in CubeColor}
        self._delivered_total: int = 0
        self._events: deque[PerryEvent] = deque(
            maxlen=self._config.event_log_maxlen,
        )

    @property
    def mode(self) -> PerrySimMode:
        """Returns the active simulation mode."""
        with self._lock:
            return self._mode

    @property
    def state(self) -> PerryState:
        """Returns the current PerryState without advancing the clock."""
        with self._lock:
            return self._state

    @property
    def holder(self) -> str:
        """Returns the current zone lease holder or an empty string."""
        with self._lock:
            return self._holder

    @property
    def zone_cubes(self) -> int:
        """Returns the current number of cubes waiting in the delivery zone."""
        with self._lock:
            return self._zone_cubes

    @property
    def parked_ok(self) -> bool:
        """Returns whether Perry is verified parked outside the delivery zone."""
        with self._lock:
            return self._parked_ok

    @property
    def carrying(self) -> bool:
        """Returns whether Perry is currently holding a cube."""
        with self._lock:
            return self._carrying

    @property
    def delivered_total(self) -> int:
        """Returns the total count of delivered cubes."""
        with self._lock:
            return self._delivered_total

    @property
    def delivered_by_color(self) -> dict[str, int]:
        """Returns a copy of delivered cube counts keyed by color value."""
        with self._lock:
            return dict(self._delivered_by_color)

    @property
    def gate_closed(self) -> bool:
        """Returns True when Perry is STOP/BLOCKED or zone_cubes reached full_cubes."""
        with self._lock:
            return self._gate_closed_locked()

    @property
    def events(self) -> tuple[PerryEvent, ...]:
        """Returns the bounded audit log events in chronological order."""
        with self._lock:
            return tuple(self._events)

    def _gate_closed_locked(self) -> bool:
        """Evaluates gate_closed while holding self._lock."""
        is_halted = self._state in (
            PerryState.STOP,
            PerryState.BLOCKED,
        )
        return is_halted or self._zone_cubes >= self._config.full_cubes

    def _occupant_msg_locked(self) -> str:
        """Computes /zone/occupant string while holding self._lock."""
        if self._state == PerryState.FREE and self._parked_ok:
            return NO_ZONE_OCCUPANT
        if self._state == PerryState.RECEIVING:
            return self._holder
        return PERRY_ROBOT_NAME

    def _record_event_locked(
        self,
        timestamp_s: float,
        kind: PerryEventKind,
        *,
        robot: str = NO_ZONE_OCCUPANT,
        detail: str = "",
    ) -> None:
        """Appends an immutable PerryEvent to the bounded event log."""
        self._events.append(
            PerryEvent(
                timestamp=float(timestamp_s),
                kind=kind,
                robot=robot,
                detail=detail,
            )
        )

    def _fresh_queue_locked(self, now_s: float) -> list[tuple[str, float]]:
        """Prunes expired waiting robots older than queue_ttl_s and returns the queue."""
        self._queue = [
            (robot_name, seen_s)
            for robot_name, seen_s in self._queue
            if now_s - seen_s <= self._config.queue_ttl_s
        ]
        return self._queue

    def _enqueue_locked(
        self,
        robot: str,
        now_s: float,
    ) -> None:
        """Adds or refreshes a robot's timestamp in the FIFO waiting queue."""
        for index, (queued_robot, _seen_s) in enumerate(self._queue):
            if queued_robot == robot:
                self._queue[index] = (
                    robot,
                    now_s,
                )
                return
        self._queue.append(
            (
                robot,
                now_s,
            )
        )

    def _remove_from_queue_locked(self, robot: str) -> None:
        """Removes a robot from the waiting queue if present."""
        self._queue = [
            (queued_robot, seen_s) for queued_robot, seen_s in self._queue if queued_robot != robot
        ]

    def _advance_locked(self, now_s: float) -> None:
        """Advances timed AUTO transitions and lease expiry up to now_s."""
        if self._mode != PerrySimMode.AUTO:
            return

        is_lease_expired = (
            self._state == PerryState.RECEIVING
            and self._lease_expires_at_s > PERRY_SIM_NO_TIMESTAMP_S
            and now_s >= self._lease_expires_at_s
        )
        if is_lease_expired:
            expired_holder = self._holder
            expired_at_s = self._lease_expires_at_s
            self._holder = NO_ZONE_OCCUPANT
            self._lease_expires_at_s = PERRY_SIM_ZERO_LEASE_S
            self._carrying = False
            self._state = PerryState.FREE
            self._record_event_locked(
                expired_at_s,
                PerryEventKind.LEASE_EXPIRED,
                robot=expired_holder,
                detail=f"{PerryState.RECEIVING.value}->{PerryState.FREE.value}",
            )
            return

        self._advance_cycle_locked(now_s)

    def _advance_cycle_locked(self, now_s: float) -> None:
        """Advances PICKING -> DROPPING -> FREE timers up to now_s."""
        is_picking_done = (
            self._state == PerryState.PICKING
            and self._phase_deadline_s > PERRY_SIM_NO_DEADLINE_S
            and now_s >= self._phase_deadline_s
        )
        if is_picking_done:
            transition_s = self._phase_deadline_s
            self._state = PerryState.DROPPING
            self._carrying = True
            self._phase_deadline_s = transition_s + self._config.drop_duration_s
            self._record_event_locked(
                transition_s,
                PerryEventKind.STATE_CHANGED,
                detail=f"{PerryState.PICKING.value}->{PerryState.DROPPING.value}",
            )

        is_dropping_done = (
            self._state == PerryState.DROPPING
            and self._phase_deadline_s > PERRY_SIM_NO_DEADLINE_S
            and now_s >= self._phase_deadline_s
        )
        if is_dropping_done:
            transition_s = self._phase_deadline_s
            self._state = PerryState.FREE
            self._carrying = False
            self._zone_cubes = max(
                PERRY_SIM_ZERO_CUBES,
                self._zone_cubes - 1,
            )
            self._phase_deadline_s = PERRY_SIM_NO_DEADLINE_S
            self._record_event_locked(
                transition_s,
                PerryEventKind.STATE_CHANGED,
                detail=f"{PerryState.DROPPING.value}->{PerryState.FREE.value}",
            )

    def tick(self, now_s: float) -> None:
        """Advances timed AUTO transitions and lease expiration to now_s.

        Args:
            now_s: Current monotonic timestamp in seconds.
        """
        with self._lock:
            self._advance_locked(now_s)

    def occupant_msg(self, now_s: float) -> str:
        """Returns the /zone/occupant heartbeat payload at timestamp now_s.

        Args:
            now_s: Current monotonic timestamp in seconds.

        Returns:
            Empty string only when FREE and parked_ok; holder when RECEIVING; else "perry".
        """
        with self._lock:
            self._advance_locked(now_s)
            return self._occupant_msg_locked()

    def request_zone(
        self,
        robot: str,
        now_s: float,
    ) -> tuple[bool, str, float]:
        """Requests or renews an exclusive delivery-zone lease.

        Args:
            robot: Requesting robot name.
            now_s: Current monotonic timestamp in seconds.

        Returns:
            Tuple of (granted, current_holder, remaining_lease_s).
        """
        clean_robot = str(robot).strip().lower()
        with self._lock:
            self._advance_locked(now_s)
            if not clean_robot:
                return self._deny_request_locked(
                    clean_robot,
                    now_s,
                )

            if self._state == PerryState.RECEIVING and self._holder == clean_robot:
                self._lease_expires_at_s = now_s + self._config.lease_duration_s
                self._record_event_locked(
                    now_s,
                    PerryEventKind.REQUEST_RENEWED,
                    robot=clean_robot,
                    detail=f"lease={self._config.lease_duration_s:.1f}s",
                )
                return (
                    True,
                    self._holder,
                    self._config.lease_duration_s,
                )

            queue = self._fresh_queue_locked(now_s)
            first_in_queue = queue[0][0] if queue else clean_robot
            can_grant = (
                self._mode == PerrySimMode.AUTO
                and self._state == PerryState.FREE
                and self._parked_ok
                and not self._gate_closed_locked()
                and first_in_queue == clean_robot
            )
            if can_grant:
                self._remove_from_queue_locked(clean_robot)
                self._state = PerryState.RECEIVING
                self._holder = clean_robot
                self._carrying = False
                self._lease_expires_at_s = now_s + self._config.lease_duration_s
                self._phase_deadline_s = PERRY_SIM_NO_DEADLINE_S
                self._record_event_locked(
                    now_s,
                    PerryEventKind.REQUEST_GRANTED,
                    robot=clean_robot,
                    detail=f"lease={self._config.lease_duration_s:.1f}s",
                )
                return (
                    True,
                    self._holder,
                    self._config.lease_duration_s,
                )

            return self._deny_request_locked(
                clean_robot,
                now_s,
            )

    def _deny_request_locked(
        self,
        clean_robot: str,
        now_s: float,
    ) -> tuple[bool, str, float]:
        """Enqueues a denied requester and returns current holder and remaining lease."""
        if clean_robot:
            self._enqueue_locked(
                clean_robot,
                now_s,
            )
        current_holder = self._holder if self._state == PerryState.RECEIVING else PERRY_ROBOT_NAME
        remaining_s = (
            max(
                PERRY_SIM_ZERO_LEASE_S,
                self._lease_expires_at_s - now_s,
            )
            if self._state == PerryState.RECEIVING
            else PERRY_SIM_ZERO_LEASE_S
        )
        self._record_event_locked(
            now_s,
            PerryEventKind.REQUEST_DENIED,
            robot=clean_robot,
            detail=f"state={self._state.value}, holder={current_holder}",
        )
        return (
            False,
            current_holder,
            remaining_s,
        )

    def release_zone(
        self,
        robot: str,
        delivered: bool,
        color: str = "",
        *,
        now_s: float,
    ) -> tuple[bool, int]:
        """Releases the delivery zone after delivery or abort.

        Args:
            robot: Releasing robot name.
            delivered: Whether a cube was delivered into the zone.
            color: Delivered cube color string when delivered is True.
            now_s: Current monotonic timestamp in seconds.

        Returns:
            Tuple of (ok, delivered_total).
        """
        clean_robot = str(robot).strip().lower()
        clean_color = str(color).strip().lower()
        with self._lock:
            self._advance_locked(now_s)
            is_wrong_holder = self._state != PerryState.RECEIVING or (
                self._holder and self._holder != clean_robot
            )
            if self._mode == PerrySimMode.MANUAL or is_wrong_holder:
                self._record_event_locked(
                    now_s,
                    PerryEventKind.RELEASE_REJECTED,
                    robot=clean_robot,
                    detail=f"mode={self._mode.value}, state={self._state.value}",
                )
                return (
                    False,
                    self._delivered_total,
                )

            self._holder = NO_ZONE_OCCUPANT
            self._lease_expires_at_s = PERRY_SIM_ZERO_LEASE_S
            self._carrying = False
            self._remove_from_queue_locked(clean_robot)

            if delivered:
                self._delivered_total += 1
                if clean_color in self._delivered_by_color:
                    self._delivered_by_color[clean_color] += 1
                self._state = PerryState.PICKING
                self._phase_deadline_s = now_s + self._config.pick_duration_s
            else:
                self._state = PerryState.FREE
                self._phase_deadline_s = PERRY_SIM_NO_DEADLINE_S

            self._record_event_locked(
                now_s,
                PerryEventKind.RELEASED,
                robot=clean_robot,
                detail=f"delivered={delivered}, color={clean_color}, next={self._state.value}",
            )
            return (
                True,
                self._delivered_total,
            )

    def set_mode(
        self,
        mode: PerrySimMode | str,
        now_s: float,
    ) -> None:
        """Switches between AUTO and MANUAL simulator modes.

        Args:
            mode: Target PerrySimMode or string ("auto" or "manual").
            now_s: Current monotonic timestamp in seconds.
        """
        parsed_mode = _parse_mode(mode)
        with self._lock:
            self._advance_locked(now_s)
            self._mode = parsed_mode
            if parsed_mode == PerrySimMode.AUTO:
                self._arm_auto_timers_locked(now_s)
            self._record_event_locked(
                now_s,
                PerryEventKind.MODE_CHANGED,
                detail=parsed_mode.value,
            )

    def _arm_auto_timers_locked(self, now_s: float) -> None:
        """Initializes phase or lease deadlines when entering AUTO mode."""
        if self._state == PerryState.PICKING and self._phase_deadline_s <= PERRY_SIM_NO_DEADLINE_S:
            self._phase_deadline_s = now_s + self._config.pick_duration_s
        elif (
            self._state == PerryState.DROPPING and self._phase_deadline_s <= PERRY_SIM_NO_DEADLINE_S
        ):
            self._phase_deadline_s = now_s + self._config.drop_duration_s
        elif (
            self._state == PerryState.RECEIVING
            and self._lease_expires_at_s <= PERRY_SIM_NO_TIMESTAMP_S
        ):
            self._lease_expires_at_s = now_s + self._config.lease_duration_s

    def set_state(
        self,
        state: PerryState | str,
        now_s: float,
        *,
        carrying: bool | None = None,
    ) -> None:
        """Explicitly sets Perry's state and updates carrying and holder fields.

        Args:
            state: Target PerryState or state name string.
            now_s: Current monotonic timestamp in seconds.
            carrying: Optional override for the carrying flag.
        """
        parsed_state = _parse_state(state)
        with self._lock:
            prev_state = self._state
            self._state = parsed_state
            if parsed_state != PerryState.RECEIVING:
                self._holder = NO_ZONE_OCCUPANT
                self._lease_expires_at_s = PERRY_SIM_ZERO_LEASE_S
            elif self._lease_expires_at_s <= PERRY_SIM_NO_TIMESTAMP_S:
                self._lease_expires_at_s = now_s + self._config.lease_duration_s

            if self._mode == PerrySimMode.AUTO and parsed_state == PerryState.PICKING:
                self._phase_deadline_s = now_s + self._config.pick_duration_s
            elif self._mode == PerrySimMode.AUTO and parsed_state == PerryState.DROPPING:
                self._phase_deadline_s = now_s + self._config.drop_duration_s
            else:
                self._phase_deadline_s = PERRY_SIM_NO_DEADLINE_S

            self._carrying = (
                bool(carrying) if carrying is not None else parsed_state == PerryState.DROPPING
            )
            self._record_event_locked(
                now_s,
                PerryEventKind.STATE_CHANGED,
                detail=f"{prev_state.value}->{parsed_state.value}",
            )

    def set_zone_cubes(
        self,
        count: int,
        now_s: float,
    ) -> None:
        """Sets the number of cubes currently waiting inside the delivery zone.

        Args:
            count: Non-negative cube count in the zone.
            now_s: Current monotonic timestamp in seconds.
        """
        if count < PERRY_SIM_ZERO_CUBES:
            raise ValueError(ERR_PERRY_SIM_NEGATIVE_CUBES.format(count))

        with self._lock:
            self._advance_locked(now_s)
            self._zone_cubes = int(count)
            self._record_event_locked(
                now_s,
                PerryEventKind.ZONE_CUBES_CHANGED,
                detail=str(self._zone_cubes),
            )

    def set_parked_ok(
        self,
        parked_ok: bool,
        now_s: float,
    ) -> None:
        """Sets whether Perry is verified parked outside the delivery zone.

        Args:
            parked_ok: True when Perry's arm is clear of the delivery zone.
            now_s: Current monotonic timestamp in seconds.
        """
        with self._lock:
            self._advance_locked(now_s)
            self._parked_ok = bool(parked_ok)
            self._record_event_locked(
                now_s,
                PerryEventKind.PARKED_CHANGED,
                detail=str(self._parked_ok),
            )

    def force_grant(
        self,
        robot: str,
        now_s: float,
    ) -> None:
        """Forces an immediate zone grant to the specified robot.

        Args:
            robot: Robot name receiving the forced zone lease.
            now_s: Current monotonic timestamp in seconds.
        """
        clean_robot = str(robot).strip().lower()
        if not clean_robot:
            raise ValueError(ERR_PERRY_SIM_EMPTY_ROBOT)

        with self._lock:
            self._remove_from_queue_locked(clean_robot)
            self._state = PerryState.RECEIVING
            self._holder = clean_robot
            self._carrying = False
            self._phase_deadline_s = PERRY_SIM_NO_DEADLINE_S
            self._lease_expires_at_s = now_s + self._config.lease_duration_s
            self._record_event_locked(
                now_s,
                PerryEventKind.FORCE_GRANTED,
                robot=clean_robot,
                detail=f"lease={self._config.lease_duration_s:.1f}s",
            )

    def force_release(self, now_s: float) -> None:
        """Forces an immediate release of the zone back to FREE.

        Args:
            now_s: Current monotonic timestamp in seconds.
        """
        with self._lock:
            prev_holder = self._holder
            self._holder = NO_ZONE_OCCUPANT
            self._lease_expires_at_s = PERRY_SIM_ZERO_LEASE_S
            self._phase_deadline_s = PERRY_SIM_NO_DEADLINE_S
            self._carrying = False
            self._state = PerryState.FREE
            self._record_event_locked(
                now_s,
                PerryEventKind.FORCE_RELEASED,
                robot=prev_holder,
                detail=f"next={PerryState.FREE.value}",
            )

    def add_delivery(
        self,
        color: CubeColor | str,
        now_s: float,
    ) -> int:
        """Manually increments delivered cube counters for a valid cube color.

        Args:
            color: Delivered CubeColor or color string.
            now_s: Current monotonic timestamp in seconds.

        Returns:
            Updated total delivered count.
        """
        parsed_color = _parse_color(color)
        with self._lock:
            self._advance_locked(now_s)
            self._delivered_total += 1
            self._delivered_by_color[parsed_color.value] += 1
            self._record_event_locked(
                now_s,
                PerryEventKind.DELIVERY_ADDED,
                detail=f"color={parsed_color.value}, total={self._delivered_total}",
            )
            return self._delivered_total

    def snapshot(
        self,
        now_s: float,
        *,
        event_limit: int = PERRY_SIM_PANEL_EVENT_LIMIT,
    ) -> PerrySimSnapshot:
        """Returns a thread-safe snapshot of simulator state at timestamp now_s.

        Args:
            now_s: Current monotonic timestamp in seconds.
            event_limit: Maximum number of most-recent events to include.

        Returns:
            PerrySimSnapshot containing current mode, state, queue, counters, and events.
        """
        with self._lock:
            self._advance_locked(now_s)
            remaining_s = (
                max(
                    PERRY_SIM_ZERO_LEASE_S,
                    self._lease_expires_at_s - now_s,
                )
                if self._state == PerryState.RECEIVING
                else PERRY_SIM_ZERO_LEASE_S
            )
            queue_robots = tuple(
                robot_name for robot_name, _seen_s in self._fresh_queue_locked(now_s)
            )
            recent_events = tuple(self._events)[-event_limit:] if event_limit > 0 else ()
            return PerrySimSnapshot(
                mode=self._mode,
                state=self._state,
                holder=self._holder,
                lease_remaining_s=remaining_s,
                occupant_msg=self._occupant_msg_locked(),
                gate_closed=self._gate_closed_locked(),
                zone_cubes=self._zone_cubes,
                parked_ok=self._parked_ok,
                carrying=self._carrying,
                queue=queue_robots,
                delivered_by_color=dict(self._delivered_by_color),
                delivered_total=self._delivered_total,
                events=recent_events,
            )
