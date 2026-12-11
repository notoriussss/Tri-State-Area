"""Deterministic geometry-screened layout regressions."""

import pytest
from sim_core.layouts import generate_layout, screen_layout


def test_should_reproduce_layout_and_preserve_requested_colors() -> None:
    layout = generate_layout(101, cubes_per_color=3, difficulty=1)
    assert layout == generate_layout(101, cubes_per_color=3, difficulty=1)
    assert [c[1] for c in layout.cubes].count("blue") == 3
    assert [c[1] for c in layout.cubes].count("yellow") == 3
    assert screen_layout(layout) == ()


def test_should_reject_unbounded_density_without_silently_reducing_quota() -> None:
    with pytest.raises(ValueError, match="capacity"):
        generate_layout(101, cubes_per_color=100, difficulty=1)


def test_should_screen_multiple_difficulty_levels_without_planner() -> None:
    for difficulty in range(3):
        for seed in range(10):
            layout = generate_layout(seed, cubes_per_color=2, difficulty=difficulty)
            assert screen_layout(layout) == ()


def test_should_reserve_central_transfer_corridor_in_constructive_easy_layout() -> None:
    layout = generate_layout(1001, cubes_per_color=4, difficulty=0)
    for _, color, _, y_m in layout.cubes:
        if color == "blue":
            assert 0.50 <= y_m <= 0.54
        elif color == "yellow":
            assert 0.16 <= y_m <= 0.20
