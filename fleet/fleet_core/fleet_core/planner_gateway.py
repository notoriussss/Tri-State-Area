"""Control-owned nonblocking bridge between exact planning admission and execution.

This module starts no process and owns no FSM or actuator. request begins/replaces
an intent; poll continues it without rebuilding captured query clocks. The caller
must retain the submitted immutable scene while its relevant geometry is unchanged.
"""

from dataclasses import dataclass
from typing import Protocol

from fleet_core.planner_broker import (
    CurrentPlanningObservation,
    PlannerBroker,
    PlanningKind,
    PlanningRequest,
    PlanningResult,
    PlanningScene,
    PlanningStatus,
)
from fleet_core.planner_process import ExecutionOutcome, ExecutionStatus


class PlanningExecutorPort(Protocol):
    """Defines nonblocking operations of an already-started execution backend."""

    def submit(self, request: PlanningRequest) -> bool:
        """Returns False only when ownership of this request was not accepted."""
        ...

    def poll(self) -> ExecutionOutcome | None:
        """Returns an acknowledged completion/death without waiting."""
        ...

    def cancel(self) -> None:
        """Revokes result authority without claiming execution has stopped."""
        ...

    def invalidate(self) -> None:
        """Advances the execution safety epoch alongside broker invalidation."""
        ...


@dataclass(frozen=True)
class GatewayPoll:
    """Carries planning lifecycle plus transport status, never motion authority."""

    status: PlanningStatus
    result: PlanningResult | None
    execution_status: ExecutionStatus | None
    observation: CurrentPlanningObservation | None = None


class PlanningGateway:
    """Serializes lifecycle on the control owner with one executor and one broker."""

    def __init__(self, executor: PlanningExecutorPort) -> None:
        """Binds an existing backend without starting, joining or closing it."""
        self._executor = executor
        self._broker = PlannerBroker()
        self._sent: PlanningRequest | None = None
        self._execution_status: ExecutionStatus | None = None

    def request(
        self,
        scene: PlanningScene,
        *,
        kind: PlanningKind,
        observed_at_s: float,
        now_s: float,
        deadline_s: float,
        max_age_s: float,
        observation: CurrentPlanningObservation | None = None,
    ) -> GatewayPoll:
        """Starts explicit new intent; use poll to preserve its captured time while pending."""
        self._receive()
        request = self._broker.submit(
            scene,
            kind=kind,
            observed_at_s=observed_at_s,
            now_s=now_s,
            deadline_s=deadline_s,
            observation=observation,
        )
        self._execution_status = None
        if self._sent is not None and self._sent != request:
            self._executor.cancel()
        return self._advance(scene, now_s=now_s, max_age_s=max_age_s, observation=observation)

    def poll(
        self, scene: PlanningScene, *, now_s: float, max_age_s: float,
        observation: CurrentPlanningObservation | None = None,
    ) -> GatewayPoll:
        """Continues a frozen intent with current exact-scene and local freshness admission."""
        self._receive()
        return self._advance(scene, now_s=now_s, max_age_s=max_age_s, observation=observation)

    def cancel(self) -> None:
        """Cancels intent; a running slot remains reserved until acknowledged completion."""
        self._broker.cancel()
        self._executor.cancel()

    def invalidate(self) -> None:
        """Invalidates both epochs on Stop/loss/reset; never clears an external stop latch."""
        self._broker.invalidate()
        self._executor.invalidate()

    def _receive(self) -> None:
        outcome = self._executor.poll()
        if outcome is None:
            return
        if outcome.result.request != self._sent:
            return
        self._broker.complete(outcome.result)
        self._sent = None
        self._execution_status = outcome.status

    def _advance(
        self, scene: PlanningScene, *, now_s: float, max_age_s: float,
        observation: CurrentPlanningObservation | None = None,
    ) -> GatewayPoll:
        admission = self._broker.poll(
            scene, now_s=now_s, max_age_s=max_age_s, observation=observation
        )
        if admission.status == PlanningStatus.PENDING:
            request = self._broker.take(now_s=now_s)
            if request is not None:
                if self._executor.submit(request):
                    self._sent = request
                else:
                    # The executor explicitly refused ownership; no actual work is
                    # running for this request, so this acknowledgement is truthful.
                    self._broker.complete(
                        PlanningResult(request, PlanningStatus.FAILED, None, "SubmissionRejected")
                    )
                    self._execution_status = ExecutionStatus.TRANSPORT_ERROR
            admission = self._broker.poll(
                scene, now_s=now_s, max_age_s=max_age_s, observation=observation
            )
        elif self._sent is not None and admission.status in (
            PlanningStatus.CANCELLED,
            PlanningStatus.STALE,
            PlanningStatus.TIMED_OUT,
        ):
            self._executor.cancel()
        return GatewayPoll(
            admission.status, admission.result, self._execution_status, admission.observation
        )
