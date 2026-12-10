"""Tests for the folded rest pose: ordering of unfold/fold moves and the no-regression guarantee."""
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from reach import at_rest, go_rest, move_via_top, rest_pose, unfold_rest  # noqa: E402


class RecordingMaestro:
    """Fake Maestro that records every set_us in order and echoes the last value set."""

    def __init__(self, positions):
        self.positions = dict(positions)
        self.sets = []

    def get_us(self, channel):
        return self.positions.get(channel, 0)

    def set_us(self, channel, us):
        self.sets.append((channel, us))
        self.positions[channel] = us

    def wait(self, timeout=8.0):
        return True

    def set_speed(self, channel, speed):
        pass

    def is_moving(self):
        return False


@pytest.fixture
def cfg():
    path = Path(__file__).resolve().parent.parent / "config" / "arm.yaml"
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _ch(cfg, joint):
    return cfg["joints"][joint]["channel"]


def _pose_positions(cfg, pose):
    return {_ch(cfg, j): us for j, us in pose.items()}


def _at_rest_arm(cfg):
    return RecordingMaestro(_pose_positions(cfg, rest_pose(cfg)))


def _at_travel_arm(cfg):
    positions = _pose_positions(cfg, cfg["travel"])
    positions[_ch(cfg, "base")] = cfg["poses"]["vista"]["base"]
    return RecordingMaestro(positions)


def test_at_rest_true_false_and_tolerance(cfg):
    m = _at_rest_arm(cfg)
    assert at_rest(m, cfg) is True
    m.positions[_ch(cfg, "codo")] += 25
    assert at_rest(m, cfg) is True
    m.positions[_ch(cfg, "codo")] += 25
    assert at_rest(m, cfg) is False
    assert at_rest(m, cfg, tol_us=100) is True
    assert at_rest(_at_travel_arm(cfg), cfg) is False


def test_at_rest_false_on_exception(cfg):
    class Broken:
        def get_us(self, channel):
            raise IOError("disconnected")

    assert at_rest(Broken(), cfg) is False


def test_unfold_rest_order_is_muneca_codo_hombro(cfg):
    m = _at_rest_arm(cfg)
    unfold_rest(m, cfg)
    expected = [(_ch(cfg, j), cfg["travel"][j]) for j in ("muneca", "codo", "hombro")]
    assert m.sets == expected


def test_go_rest_from_elsewhere_travels_then_folds(cfg):
    m = _at_travel_arm(cfg)
    go_rest(m, cfg)
    rest = rest_pose(cfg)
    base_ch = _ch(cfg, "base")
    assert m.sets[-4:] == [(_ch(cfg, j), rest[j]) for j in ("hombro", "codo", "muneca", "giro")]
    base_idx = m.sets.index((base_ch, rest["base"]))
    travel_sets = [(_ch(cfg, j), cfg["travel"][j]) for j in ("hombro", "codo", "muneca")]
    assert m.sets[:3] == travel_sets
    assert base_idx == 3


def test_go_rest_when_already_at_rest_does_nothing(cfg):
    m = _at_rest_arm(cfg)
    go_rest(m, cfg)
    assert m.sets == []


def test_move_via_top_from_rest_unfolds_first(cfg):
    m = _at_rest_arm(cfg)
    move_via_top(m, cfg, {"base": 1800}, precise_base=False)
    unfold = [(_ch(cfg, j), cfg["travel"][j]) for j in ("muneca", "codo", "hombro")]
    assert m.sets[:3] == unfold


def test_move_via_top_from_non_rest_is_unchanged(cfg):
    m = _at_travel_arm(cfg)
    m.positions[_ch(cfg, "hombro")] = 1200   # not the rest pose, not travel either
    move_via_top(m, cfg, {"base": 1800}, precise_base=False)
    travel = [(_ch(cfg, j), cfg["travel"][j]) for j in ("hombro", "codo", "muneca")]
    assert m.sets[:3] == travel
    assert m.sets[3] == (_ch(cfg, "base"), 1800)
    assert len(m.sets) == 4


def test_unfold_rest_flag_off_ignores_the_stagger(cfg):
    assert cfg["motion"]["stagger_s"] > 0
    m = _at_rest_arm(cfg)
    unfold_rest(m, cfg)
    assert [ch for ch, _ in m.sets] == [_ch(cfg, j) for j in ("muneca", "codo", "hombro")]
