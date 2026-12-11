"""Explicit uncertainty assumptions independent of cross-machine clock offsets."""

import math
from dataclasses import dataclass

INVALID_PERCEPTION_BOUND = "Perception bounds must be finite and nonnegative."


@dataclass(frozen=True)
class PerceptionEnvelopeConfig:
    """Defines measured upper bounds in seconds, meters and radians.

    Zero defaults describe the existing ideal-observation model, not a claim that
    physical perception is instantaneous or exact. Source delay includes capture,
    processing and transport before local receipt. No remote clock is subtracted.
    """

    source_latency_bound_s: float = 0.0
    position_error_bound_m: float = 0.0
    heading_error_bound_rad: float = 0.0

    def __post_init__(self) -> None:
        """Rejects negative or nonfinite assumptions rather than reducing safety margins."""
        bounds = (
            self.source_latency_bound_s,
            self.position_error_bound_m,
            self.heading_error_bound_rad,
        )
        if not all(math.isfinite(value) and value >= 0.0 for value in bounds):
            raise ValueError(INVALID_PERCEPTION_BOUND)

    def motion_uncertainty(
        self, *, receipt_age_s: float, max_linear_mps: float, max_angular_radps: float
    ) -> tuple[float, float]:
        """Returns position/heading uncertainty from bounds and local elapsed time.

        This bounds ideal motion only when the supplied speed and source-error
        assumptions hold; it does not estimate unknown delay or braking distance.
        Invalid runtime bounds or arithmetic overflow raise ValueError.
        """
        inputs = (receipt_age_s, max_linear_mps, max_angular_radps)
        if not all(math.isfinite(value) and value >= 0.0 for value in inputs):
            raise ValueError(INVALID_PERCEPTION_BOUND)
        age_s = receipt_age_s + self.source_latency_bound_s
        if not math.isfinite(age_s):
            raise ValueError(INVALID_PERCEPTION_BOUND)
        uncertainty = (
            self.position_error_bound_m + max_linear_mps * age_s,
            self.heading_error_bound_rad + max_angular_radps * age_s,
        )
        if not all(math.isfinite(value) for value in uncertainty):
            raise ValueError(INVALID_PERCEPTION_BOUND)
        return uncertainty
