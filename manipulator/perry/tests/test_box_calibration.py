"""Tests for the pure box calibration logic (no hardware)."""
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import box_calibration as bc  # noqa: E402

ARM_YAML = Path(__file__).resolve().parent.parent / "config" / "arm.yaml"
NEW_POSE = {"base": 2100, "hombro": 1300, "codo": 1111, "muneca": 2001, "giro": 1450}
STAMP = "2026-12-01"


def test_jog_moves_by_delta():
    assert bc.jog_target(1000, 50, 500, 2500) == (1050, False)


def test_jog_clamps_to_limits():
    assert bc.jog_target(2480, 50, 500, 2500) == (2500, True)
    assert bc.jog_target(510, -50, 500, 2500) == (500, True)


@pytest.mark.parametrize("delta", [bc.JOG_MAX_US + 1, -bc.JOG_MAX_US - 1])
def test_jog_rejects_big_delta(delta):
    with pytest.raises(ValueError):
        bc.jog_target(1000, delta, 500, 2500)


def test_check_pose_in_limits():
    limits = {j: (500, 2500) for j in bc.JOINTS}
    assert bc.check_pose_in_limits(NEW_POSE, limits) == []
    bad = {**NEW_POSE, "codo": 2600, "giro": 100}
    assert bc.check_pose_in_limits(bad, limits) == ["codo", "giro"]


@pytest.mark.parametrize("addr", ["127.0.0.1", "::1", "::ffff:127.0.0.1"])
def test_loopback_yes(addr):
    assert bc.is_loopback(addr)


@pytest.mark.parametrize("addr", ["192.168.1.5", "169.254.49.182", "", "0.0.0.0"])
def test_loopback_no(addr):
    assert not bc.is_loopback(addr)


@pytest.mark.parametrize("name", ["amarillo", "verde"])
def test_replace_only_touches_target_line(name):
    text = ARM_YAML.read_text(encoding="utf-8")
    new = bc.replace_pose_line(text, name, NEW_POSE, STAMP)
    old_lines, new_lines = text.splitlines(), new.splitlines()
    changed = [i for i, (a, b) in enumerate(zip(old_lines, new_lines)) if a != b]
    assert len(old_lines) == len(new_lines) and len(changed) == 1
    assert f"recalibrada desde el panel {STAMP}" in new_lines[changed[0]]

    old_cfg, new_cfg = yaml.safe_load(text), yaml.safe_load(new)
    assert new_cfg["poses"][name] == NEW_POSE
    new_cfg["poses"][name] = old_cfg["poses"][name]
    assert new_cfg == old_cfg


def test_commented_lines_untouched():
    text = ARM_YAML.read_text(encoding="utf-8")
    commented = [ln for ln in text.splitlines() if ln.lstrip().startswith("#") and "amarillo: {" in ln]
    assert commented  # the real file keeps the old position as a comment
    new = bc.replace_pose_line(text, "amarillo", NEW_POSE, STAMP)
    for line in commented:
        assert line in new.splitlines()


def test_idempotent_and_keeps_comment():
    text = ARM_YAML.read_text(encoding="utf-8")
    once = bc.replace_pose_line(text, "verde", NEW_POSE, STAMP)
    assert bc.replace_pose_line(once, "verde", NEW_POSE, STAMP) == once
    assert "caja izquierda" in once


def test_line_without_comment_gets_one():
    text = "poses:\n  verde: {base: 1}\nother: 1\n"
    out = bc.replace_pose_line(text, "verde", NEW_POSE, STAMP)
    assert out.splitlines()[1].endswith(f"   # recalibrada desde el panel {STAMP}")


def test_missing_or_duplicated_pose_raises():
    with pytest.raises(ValueError):
        bc.replace_pose_line("poses:\n  verde: {base: 1}\n", "amarillo", NEW_POSE, STAMP)
    dup = "poses:\n  verde: {base: 1}\n  verde: {base: 2}\n"
    with pytest.raises(ValueError):
        bc.replace_pose_line(dup, "verde", NEW_POSE, STAMP)
    with pytest.raises(ValueError):
        bc.replace_pose_line("x: 1\n", "verde", NEW_POSE, STAMP)


def test_pose_outside_poses_block_ignored():
    text = "other:\n  verde: {base: 1}\nposes:\n  amarillo: {base: 2}\n"
    with pytest.raises(ValueError):
        bc.replace_pose_line(text, "verde", NEW_POSE, STAMP)
