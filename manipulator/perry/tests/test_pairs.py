"""Pair grasp: detection (grasp.find_pairs), free-axis check and the planner decision."""
import sys
from math import hypot
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from grasp import Cube, GraspCfg, find_pairs, pair_axis_is_free  # noqa: E402
from planner import decide, reachable  # noqa: E402

# Real cubes from the 2026-12-08 arm trials (both pairs were lifted together by hand-taught grasps).
TRIAL_1 = (Cube("azul", 17.516, 3.973, 42.67), Cube("azul", 16.117, 2.625, 42.67))
TRIAL_2 = (Cube("azul", 14.776, 5.049, 42.82), Cube("azul", 16.128, 3.700, -41.56))
ANGLE_TOL_DEG = 3.0      # test tolerance on the closing direction (trial notes say "about -47")


@pytest.fixture
def cfg():
    path = Path(__file__).resolve().parent.parent / "config" / "arm.yaml"
    return yaml.safe_load(path.read_text(encoding="utf-8"))


@pytest.fixture
def g(cfg):
    return GraspCfg(**cfg["grasp"])


def row(x, y=0.0, color="azul", angle=0.0, n=2, step=1.9):
    """n cubes in a row along +X, touching."""
    return [Cube(color, x + i * step, y, angle) for i in range(n)]


def test_trial_pair_one(g):
    (pair,) = find_pairs(list(TRIAL_1), g)
    assert (pair.x, pair.y) == pytest.approx((16.82, 3.30), abs=0.01)
    assert pair.direction == pytest.approx(-46.5, abs=ANGLE_TOL_DEG)


def test_trial_pair_two_with_angle_noise(g):
    (pair,) = find_pairs(list(TRIAL_2), g)   # face angles 42.82 vs -41.56: 5.6 deg apart mod 90
    assert (pair.x, pair.y) == pytest.approx((15.45, 4.37), abs=0.01)


def test_closing_is_across_the_short_side(g):
    (pair,) = find_pairs(row(14.0), g)   # row along X: the long side is X, fingers must close along Y
    assert abs(pair.direction) == pytest.approx(90.0)


def test_gap_too_big(g):
    assert find_pairs(row(14.0, step=g.pair_dist_max_cm + 0.3), g) == []


def test_staggered_is_not_a_pair(g):
    a, b = Cube("azul", 14.0, 0.0, 0.0), Cube("azul", 15.0, 1.5, 0.0)   # 1.8 cm apart but offset
    assert find_pairs([a, b], g) == []


def test_face_angles_off(g):
    a, b = Cube("azul", 14.0, 0.0, 0.0), Cube("azul", 15.9, 0.0, 20.0)
    assert find_pairs([a, b], g) == []


def test_different_colors(g):
    a, b = Cube("azul", 14.0, 0.0, 0.0), Cube("amarillo", 15.9, 0.0, 0.0)
    assert find_pairs([a, b], g) == []


def test_three_in_a_row_is_ignored(g):
    assert find_pairs(row(13.0, n=3), g) == []


def test_each_cube_belongs_to_one_pair(g):
    cubes = row(13.0) + row(13.0, y=6.0)
    pairs = find_pairs(cubes, g)
    members = [id(k) for p in pairs for k in p.members]
    assert len(pairs) == 2 and len(set(members)) == 4


def free(cfg, g, pair, others):
    return pair_axis_is_free(pair, others, g, lambda c: reachable(cfg, c))


def test_free_pair(cfg, g):
    cubes = row(14.0)
    (pair,) = find_pairs(cubes, g)
    assert free(cfg, g, pair, [])


def test_blocked_by_third_cube(cfg, g):
    cubes = row(14.0)
    (pair,) = find_pairs(cubes, g)
    blocker = Cube("rojo", pair.x, pair.y + 2.5, 0.0)   # right where one finger lands
    assert not free(cfg, g, pair, [blocker])


def test_radial_violation(cfg, g):
    a, b = Cube("azul", 15.0, -0.95, 0.0), Cube("azul", 15.0, 0.95, 0.0)   # fingers would close in line with the arm
    (pair,) = find_pairs([a, b], g)
    assert not free(cfg, g, pair, [])


def test_unreachable_pair(cfg, g):
    cubes = row(24.0)
    (pair,) = find_pairs(cubes, g)
    assert not free(cfg, g, pair, [])


def test_decide_returns_grab_pair(cfg):
    d = decide(cfg, list(TRIAL_1))
    assert d.kind == "grab_pair"
    assert d.box == cfg["containers"]["azul"]
    assert d.cube.members == TRIAL_1
    assert hypot(d.cube.x - 16.82, d.cube.y - 3.30) < 0.02
    assert "PAR" in d.message


def test_decide_falls_back_when_pair_is_blocked(cfg):
    blocker = Cube("rojo", 18.3, 1.8, 0.0)   # on the +dir finger of trial 1
    d = decide(cfg, [*TRIAL_1, blocker])
    assert d.kind != "grab_pair"


def test_decide_no_pair_for_mixed_colors(cfg):
    mixed = [TRIAL_1[0], Cube("amarillo", TRIAL_1[1].x, TRIAL_1[1].y, TRIAL_1[1].angle)]
    assert decide(cfg, mixed).kind != "grab_pair"


def test_decide_respects_color_filter(cfg):
    assert decide(cfg, list(TRIAL_1), colors=["amarillo"]).kind != "grab_pair"


def test_decide_pair_disabled(cfg):
    cfg["grasp"]["pair_enabled"] = False
    assert decide(cfg, list(TRIAL_1)).kind == "grab"


def test_decide_skip_pairs_keeps_single_cubes(cfg):
    d = decide(cfg, list(TRIAL_1), skip_pairs=[(16.82, 3.30)])
    assert d.kind in ("grab", "push")


def test_trial_2_pair_at_29_degrees_is_accepted_with_the_pair_limit(cfg, g):
    # Worked by hand on the real arm (08-12): closing 29.3 deg off the arm line. A single cube still
    # needs 30 (radial_min_deg), a pair uses pair_radial_min_deg.
    (pair,) = find_pairs(list(TRIAL_2), g)
    assert g.pair_radial_min_deg == 15.0 and g.radial_min_deg == 30.0
    assert free(cfg, g, pair, [])


def test_decide_red_pair_goes_to_the_discard_spot(cfg):
    dec = decide(cfg, [Cube("rojo", c.x, c.y, c.angle) for c in TRIAL_1])
    assert dec.kind == "grab_pair"
    assert dec.box == "descarte"


def test_decide_red_pair_waits_for_the_sortable_cubes(cfg):
    cubes = [Cube("rojo", c.x, c.y, c.angle) for c in TRIAL_1] + [Cube("azul", 14.0, -5.0, 0.0)]
    dec = decide(cfg, cubes)
    assert dec.kind == "grab"
    assert dec.cube.color == "azul"


def test_red_pair_closing_23_degrees_off_the_arm_is_grabbed(cfg):
    # 10-12 scene: the planner pushed this pair apart when the pair limit was 25 deg.
    cubes = [Cube("rojo", 14.843, -4.528, -38.51), Cube("rojo", 15.981, -2.994, -35.46)]
    dec = decide(cfg, cubes)
    assert dec.kind == "grab_pair"
    assert dec.box == "descarte"


def test_red_pair_closing_20_degrees_off_the_arm_is_grabbed(cfg):
    # 10-12, second scene: 19.9 deg off the arm line, rejected by the 20 deg limit.
    cubes = [Cube("rojo", 15.566, -3.684, -35.52), Cube("rojo", 14.429, -5.225, -35.41)]
    assert decide(cfg, cubes).kind == "grab_pair"
