"""Preserves nonzero swept segments below the navigation positioning tolerance."""

import pytest
from fleet_core.navigation import distance_point_to_segment


@pytest.mark.parametrize("scale", [1e-8, 1e-100, 1e-200])
def test_should_measure_tiny_nonzero_segment_without_treating_it_as_a_point(scale: float) -> None:
    result = distance_point_to_segment((scale, scale), (0.0, 0.0), (2.0 * scale, 0.0))

    assert result / scale == pytest.approx(1.0)


def test_should_measure_zero_length_segment_as_a_point() -> None:
    assert distance_point_to_segment((1.0, 0.0), (0.0, 0.0), (0.0, 0.0)) == 1.0
