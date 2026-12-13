"""Unit tests for the bounded PlannerEventLog ring buffer and telemetry summaries."""

from fleet_core.constants import PlannerLogEventKind
from fleet_core.event_log import (
    PlannerEventLog,
    format_event_line,
    summarize_velocity_cmd,
)
from fleet_core.types import VelocityCmd


def test_should_keep_last_capacity_entries_and_filter_by_since_seq() -> None:
    log = PlannerEventLog(capacity=3)

    first = log.record(PlannerLogEventKind.STATE_CHANGE, "IDLE", "IDLE->GO_TO_APPROACH", t_s=1.0)
    log.record(PlannerLogEventKind.PLAN, "GO_TO_APPROACH", "status=ok", t_s=1.1)
    third = log.record(PlannerLogEventKind.STALL, "GO_TO_APPROACH", "reason=no_path", t_s=1.2)
    fourth = log.record(PlannerLogEventKind.EXCLUDE, "IDLE", "cube=49", t_s=3.5)

    assert first["seq"] == 1
    assert log.last_seq == 4
    assert [entry["seq"] for entry in log.since(0)] == [2, 3, 4]
    assert [entry["seq"] for entry in log.since(2)] == [3, 4]
    assert log.since(4) == []
    assert "seq=4 t=3.5s state=IDLE event=exclude cube=49" == format_event_line(fourth)
    assert third["state"] == "GO_TO_APPROACH"


def test_should_summarize_signed_linear_and_angular_velocity() -> None:
    forward = summarize_velocity_cmd(VelocityCmd(vx_mps=0.12, vy_mps=0.0, wz_radps=-0.4))
    reverse = summarize_velocity_cmd(VelocityCmd(vx_mps=-0.10, vy_mps=0.0, wz_radps=0.0))
    strafe = summarize_velocity_cmd(VelocityCmd(vx_mps=0.0, vy_mps=0.08, wz_radps=0.0))

    assert forward == {"linear_mps": 0.12, "angular_rps": -0.4, "vx_mps": 0.12, "vy_mps": 0.0}
    assert reverse == {"linear_mps": -0.1, "angular_rps": 0.0, "vx_mps": -0.1, "vy_mps": 0.0}
    assert strafe == {"linear_mps": 0.08, "angular_rps": 0.0, "vx_mps": 0.0, "vy_mps": 0.08}
