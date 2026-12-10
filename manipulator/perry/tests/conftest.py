"""Test-wide setup: tests must not depend on the deployment toggle in config/arm.yaml.

arm.yaml enables `motion.simultaneous` for the real arm, but most tests drive fake Maestros that
only implement the sequential API. Every yaml load in the suite therefore sees the flag off;
tests/test_sync_motion.py turns it on explicitly where it wants the synchronized path.
"""
import yaml

_real_safe_load = yaml.safe_load


def _safe_load_flag_off(stream):
    data = _real_safe_load(stream)
    if isinstance(data, dict) and isinstance(data.get("motion"), dict):
        data["motion"]["simultaneous"] = False
    return data


yaml.safe_load = _safe_load_flag_off
