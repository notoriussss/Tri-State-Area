"""Checks a distinct constructive access template without filtering controller outcomes."""

from sim_core.corridor_layout import corridor_access_witness, generate_corridor_layout


def test_should_construct_reproducible_two_color_access_witnesses() -> None:
    for count in (1, 2):
        for seed in range(1001, 1011):
            layout = generate_corridor_layout(seed, cubes_per_color=count)
            assert layout == generate_corridor_layout(seed, cubes_per_color=count)
            witness = corridor_access_witness(layout)
            assert witness["valid"]
            assert witness["minimum_cube_clearance_m"] > 0
            assert witness["minimum_wall_clearance_m"] > 0
            assert len(layout.cubes) == count * 2 + 1
