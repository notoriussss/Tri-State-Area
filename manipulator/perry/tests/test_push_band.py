"""Pushes never sink a cube deeper out of the valid band (near edge included)."""
import sys
from math import hypot
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from grasp import Cube, GraspCfg, _further_out  # noqa: E402
from planner import decide  # noqa: E402

CFG = yaml.safe_load((Path(__file__).resolve().parent.parent / "config" / "arm.yaml").read_text(encoding="utf-8"))
G = GraspCfg(**CFG["grasp"])
BAND = (12.9, 18.5)

# 2026-12-15 11:56: four cubes already at the near edge were pushed toward the base until all were unreachable
NEAR_EDGE = [Cube("azul", 12.6, 0.5, -10), Cube("azul", 10.9, 1.3, -15),
             Cube("amarillo", 10.1, -2.4, -8), Cube("amarillo", 12.0, -2.2, -16)]


def radius(c):
    return hypot(c.x, c.y)


def test_further_out_measures_distance_to_the_nearest_band_edge():
    assert _further_out(Cube("a", 10.0, 0, 0), Cube("a", 11.0, 0, 0), G, BAND)       # deeper below the near edge
    assert not _further_out(Cube("a", 12.0, 0, 0), Cube("a", 11.0, 0, 0), G, BAND)   # moved toward the band
    assert _further_out(Cube("a", 20.0, 0, 0), Cube("a", 19.0, 0, 0), G, BAND)       # deeper beyond the far edge
    assert not _further_out(Cube("a", 17.0, 0, 0), Cube("a", 19.0, 0, 0), G, BAND)


def test_cubes_at_the_near_edge_are_not_pushed_toward_the_base():
    d = decide(CFG, NEAR_EDGE)
    assert d.kind == "push"
    for before, after in zip(NEAR_EDGE, d.plan.predicted):
        out = lambda r: max(BAND[0] - r, r - BAND[1], 0.0)  # noqa: E731
        assert out(radius(after)) <= out(radius(before)) + G.push_far_tol


def test_a_pair_straddling_the_far_limit_never_ends_with_a_cube_further_out():
    pair = [Cube("azul", 17.9, 0.0, 0), Cube("azul", 19.8, 0.0, 0)]
    d = decide(CFG, pair)
    if d.kind != "push":
        pytest.skip("no push")
    for before, after in zip(pair, d.plan.predicted):
        assert radius(after) <= max(radius(before) + G.push_far_tol, BAND[1])
