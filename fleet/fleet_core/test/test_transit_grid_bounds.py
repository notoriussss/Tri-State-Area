"""Exercises public bounded-grid input validation independently of its caller."""

import pytest
from fleet_core.transit_grid import search_grid_transit


@pytest.mark.parametrize(
    "field,value",
    [
        ("start", (float("nan"), 0.2)),
        ("goal", (float("inf"), 0.2)),
        ("lower", (float("-inf"), 0.0)),
        ("upper", (float("inf"), 0.7)),
        ("start", (-0.01, 0.2)),
        ("goal", (1.2, 0.2)),
        ("lower", (0.8, 0.0)),
        ("upper", (-0.1, 0.7)),
    ],
)
def test_should_reject_invalid_grid_bounds_and_endpoints(field: str, value: tuple) -> None:
    inputs = dict(start=(0.2, 0.2), goal=(0.8, 0.2), lower=(0.0, 0.0), upper=(1.165, 0.7))
    inputs[field] = value
    assert search_grid_transit(**inputs, segment_clear=lambda _a, _b: True) == ()


def test_should_reject_grid_extent_overflow() -> None:
    assert (
        search_grid_transit(
            (0.0, 0.2),
            (0.8, 0.2),
            lower=(-1e308, 0.0),
            upper=(1e308, 0.7),
            segment_clear=lambda _a, _b: True,
        )
        == ()
    )


def test_should_reject_obstructed_endpoint() -> None:
    assert (
        search_grid_transit(
            (0.2, 0.2),
            (0.8, 0.2),
            lower=(0.0, 0.0),
            upper=(1.165, 0.7),
            segment_clear=lambda a, _b: a != (0.2, 0.2),
        )
        == ()
    )
