"""Bounded process execution for immutable pure planning requests, never motion.

One control-side owner calls start/submit/poll/cancel. Only close may join a process;
never call it inside the control tick. Broker freshness and geometric guards remain
mandatory after transport completion. Queue IPC is not a hard-real-time primitive.
"""

import math
import multiprocessing
import threading
import time
from collections.abc import Callable
from contextlib import suppress
from dataclasses import dataclass
from enum import StrEnum
from multiprocessing.process import BaseProcess
from multiprocessing.queues import Queue
from queue import Empty, Full
from queue import Queue as LocalQueue

from fleet_core.planner_broker import PlanningRequest, PlanningResult, PlanningStatus
from fleet_core.planner_dispatcher import execute_planning_request

QUEUE_CAPACITY = 1
SHUTDOWN_GRACE_FRACTION = 0.5
RESULT_READER_POLL_S = 0.05
PlanningHandler = Callable[[PlanningRequest], PlanningResult]


class ExecutionStatus(StrEnum):
    """Separates transport/lifecycle outcomes from geometric search conclusions."""

    RESULT = "result"
    CANCELLED = "cancelled"
    PROCESS_DIED = "process_died"
    TRANSPORT_ERROR = "transport_error"


@dataclass(frozen=True)
class ExecutionOutcome:
    """Carries an acknowledgement; cancelled/failed results have no usable plan."""

    status: ExecutionStatus
    result: PlanningResult


def _failure(request: PlanningRequest, error_type: str) -> PlanningResult:
    return PlanningResult(request, PlanningStatus.FAILED, None, error_type)


def _serve(requests: Queue, results: Queue, handler: PlanningHandler) -> None:
    """Executes only immutable pure requests; this process has no hardware handles."""
    while True:
        request = requests.get()
        if request is None:
            return
        try:
            result = handler(request)
            if not isinstance(result, PlanningResult) or result.request != request:
                raise ValueError("Dispatcher returned an unrelated planning result")
        except Exception as error:
            result = _failure(request, type(error).__name__)
        results.put(result)


class ProcessPlanningExecutor:
    """Owns one spawned worker and one in-flight slot, with no pending backlog."""

    def __init__(self, *, _handler: PlanningHandler = execute_planning_request) -> None:
        """Creates no process; the private handler seam is for spawn failure tests."""
        self._handler = _handler
        self._process: BaseProcess | None = None
        self._requests: Queue | None = None
        self._results: Queue | None = None
        self._active: PlanningRequest | None = None
        self._epoch = 0
        self._cancelled = False
        self._closed = False
        self._failed = False
        self._received: LocalQueue[PlanningResult | Exception] = LocalQueue(maxsize=QUEUE_CAPACITY)
        self._reader_stop = threading.Event()
        self._reader: threading.Thread | None = None

    @property
    def is_alive(self) -> bool:
        """Reports worker liveness without joining or waiting for planning."""
        return self._process is not None and self._process.is_alive()

    @property
    def busy(self) -> bool:
        """Keeps cancelled work occupied until actual completion or process death."""
        return self._active is not None

    def start(self) -> None:
        """Explicitly starts a spawn worker; call outside the control tick."""
        if self._closed or self._process is not None:
            raise RuntimeError("Planning executor is one-shot and already started or closed")
        context = multiprocessing.get_context("spawn")
        self._requests = context.Queue(maxsize=QUEUE_CAPACITY)
        self._results = context.Queue(maxsize=QUEUE_CAPACITY)
        self._process = context.Process(
            target=_serve, args=(self._requests, self._results, self._handler), daemon=True
        )
        self._process.start()
        self._start_reader()

    def _start_reader(self) -> None:
        """Keeps pipe reads and deserialization off the control-side polling call."""
        self._reader = threading.Thread(
            target=self._receive_results, name="planning-result-reader", daemon=True
        )
        self._reader.start()

    def _receive_results(self) -> None:
        """Transfers at most one decoded result into the bounded local mailbox."""
        while not self._reader_stop.is_set():
            try:
                result = self._results.get(timeout=RESULT_READER_POLL_S)
            except Empty:
                continue
            except (OSError, ValueError, EOFError) as error:
                result = error
            try:
                self._received.put_nowait(result)
            except Full:
                return
            if isinstance(result, Exception):
                return

    def submit(self, request: PlanningRequest) -> bool:
        """Enqueues without waiting; rejects busy, closed, failed or obsolete work."""
        if not isinstance(request, PlanningRequest):
            raise TypeError("Only immutable PlanningRequest instances are accepted")
        if (
            self._closed or self._failed or self.busy or not self.is_alive
            or request.epoch < self._epoch
        ):
            return False
        try:
            self._requests.put_nowait(request)
        except Full:
            return False
        except (OSError, ValueError):
            self._failed = True
            return False
        self._active = request
        self._epoch = request.epoch
        self._cancelled = False
        return True

    def cancel(self) -> None:
        """Drops eventual plan authority without pretending running work has stopped."""
        self._cancelled = self._active is not None

    def invalidate(self) -> None:
        """Advances epoch alongside broker invalidation; never rearms motion."""
        self._epoch += 1
        self.cancel()

    def poll(self) -> ExecutionOutcome | None:
        """Checks IPC once without joining; callers must still ask broker admission."""
        request = self._active
        if request is None or self._closed:
            return None
        status = ExecutionStatus.RESULT
        try:
            result = self._received.get_nowait()
        except Empty:
            if self.is_alive:
                return None
            status = ExecutionStatus.PROCESS_DIED
            result = _failure(request, "PlanningProcessDied")
            self._failed = True
        except (OSError, ValueError, EOFError):
            status = ExecutionStatus.TRANSPORT_ERROR
            result = _failure(request, "PlanningTransportError")
            self._failed = True
        if not isinstance(result, PlanningResult) or result.request != request:
            status = ExecutionStatus.TRANSPORT_ERROR
            result = _failure(request, "MismatchedPlanningResult")
            self._failed = True
        if status is ExecutionStatus.RESULT and self._cancelled:
            status = ExecutionStatus.CANCELLED
            result = _failure(request, "CancelledResult")
        self._active = None
        self._cancelled = False
        return ExecutionOutcome(status, result)

    def close(self, *, timeout_s: float = 1.0) -> bool:
        """Bounds shutdown/join; False means the process has not yet been reaped."""
        if not math.isfinite(timeout_s) or timeout_s < 0.0:
            raise ValueError("Shutdown timeout must be finite and nonnegative")
        self._closed = True
        process = self._process
        if process is None:
            return True
        deadline = time.monotonic() + timeout_s
        with suppress(Full, OSError, ValueError):
            self._requests.put_nowait(None)
        process.join(timeout=timeout_s * SHUTDOWN_GRACE_FRACTION)
        if process.is_alive():
            process.terminate()
            process.join(timeout=max(0.0, deadline - time.monotonic()))
        if process.is_alive():
            return False
        self._reader_stop.set()
        if self._reader is not None:
            self._reader.join(timeout=max(0.0, deadline - time.monotonic()))
            if self._reader.is_alive():
                return False
        process.close()
        self._process = None
        self._active = None
        for channel in (self._requests, self._results):
            channel.cancel_join_thread()
            channel.close()
        return True
