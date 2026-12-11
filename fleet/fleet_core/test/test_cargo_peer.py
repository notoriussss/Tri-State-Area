"""Checks possible front cargo against the peer's bounded reachable occupancy."""

import math
import random

import pytest
from fleet_core.footprint import (
    CargoPeerUncertainty,
    is_cargo_peer_motion_safe,
    is_peer_motion_safe,
)
from fleet_core.types import Pose2D, VelocityCmd


def test_should_block_first_contact_cargo_when_chassis_alone_is_clear() -> None:
    pose, peer = Pose2D(0.5, 0.35, 0), Pose2D(0.765, 0.35, 0)
    cmd = VelocityCmd(0.12, 0, 0)
    assert is_peer_motion_safe(
        pose, cmd, 0.05, peer_pose=peer, peer_age_s=0, peer_max_speed_mps=0.24
    )
    assert not is_cargo_peer_motion_safe(
        pose,
        cmd,
        0.05,
        cargo_xy=(0.613, 0.35),
        peer_pose=peer,
        peer_age_s=0,
        peer_max_speed_mps=0.24,
    )


def test_should_block_retained_rotation_between_clear_endpoint_cargo_positions() -> None:
    offset = 0.25 / math.sqrt(2)
    assert not is_cargo_peer_motion_safe(
        Pose2D(0.5, 0.35, 0),
        VelocityCmd(0, 0, math.pi / 2),
        1,
        cargo_xy=(0.61, 0.35),
        peer_pose=Pose2D(0.5 + offset, 0.35 + offset, 0),
        peer_age_s=0,
        peer_max_speed_mps=0,
    )


def test_should_allow_cargo_sweep_with_sufficient_clearance() -> None:
    assert is_cargo_peer_motion_safe(
        Pose2D(0.3, 0.35, 0),
        VelocityCmd(0.1, 0, 0),
        0.05,
        cargo_xy=(0.41, 0.35),
        peer_pose=Pose2D(0.9, 0.35, 0),
        peer_age_s=0,
        peer_max_speed_mps=0.24,
    )


def test_should_retain_stale_peer_occupancy_for_cargo() -> None:
    assert not is_cargo_peer_motion_safe(
        Pose2D(0.3, 0.35, 0),
        VelocityCmd(0.1, 0, 0),
        0.05,
        cargo_xy=(0.41, 0.35),
        peer_pose=Pose2D(0.9, 0.35, 0),
        peer_age_s=2,
        peer_max_speed_mps=0.24,
    )


@pytest.mark.parametrize("invalid", [-1.0, float("nan"), float("inf")])
def test_should_reject_invalid_peer_age(invalid: float) -> None:
    assert not is_cargo_peer_motion_safe(
        Pose2D(0.3, 0.35, 0),
        VelocityCmd(0.1, 0, 0),
        0.05,
        cargo_xy=(0.41, 0.35),
        peer_pose=Pose2D(0.9, 0.35, 0),
        peer_age_s=invalid,
        peer_max_speed_mps=0.24,
    )


def test_should_reject_finite_inputs_whose_sweep_overflows() -> None:
    assert not is_cargo_peer_motion_safe(
        Pose2D(0.3, 0.35, 0),
        VelocityCmd(1e308, 0, 1e308),
        1e308,
        cargo_xy=(0.41, 0.35),
        peer_pose=Pose2D(0.9, 0.35, 0),
        peer_age_s=0,
        peer_max_speed_mps=0.24,
    )


def test_should_include_relative_position_and_heading_uncertainty() -> None:
    arguments = dict(
        cargo_xy=(0.41, 0.35),
        peer_pose=Pose2D(0.6, 0.35, 0),
        peer_age_s=0,
        peer_max_speed_mps=0.24,
    )
    pose, cmd = Pose2D(0.3, 0.35, 0), VelocityCmd(0.1, 0, 0)
    assert is_cargo_peer_motion_safe(pose, cmd, 0.05, **arguments)
    assert not is_cargo_peer_motion_safe(
        pose,
        cmd,
        0.05,
        **arguments,
        uncertainty=CargoPeerUncertainty(position_m=0.02, heading_rad=0.2),
    )


def test_should_not_drop_submicrometer_command_sweep_near_contact() -> None:
    radius = math.hypot(0.186, 0.161) / 2 + math.sqrt(2) * 0.025 / 2
    assert not is_cargo_peer_motion_safe(
        Pose2D(0.3, 0.35, 0),
        VelocityCmd(1e-6, 0, 0),
        0.05,
        cargo_xy=(0.41, 0.35),
        peer_pose=Pose2D(0.41 + radius + 2e-8, 0.35, 0),
        peer_age_s=0,
        peer_max_speed_mps=0,
    )


def test_should_keep_accepted_seeded_sweeps_clear_of_peer_reachable_disk() -> None:
    rng = random.Random(5521)
    radius = math.hypot(0.186, 0.161) / 2 + math.sqrt(2) * 0.025 / 2
    accepted = 0
    for _ in range(1000):
        pose = Pose2D(0.5, 0.35, rng.uniform(-math.pi, math.pi))
        offset = rng.uniform(0.09, 0.18)
        cargo = (
            pose.x_m + offset * math.cos(pose.theta_rad),
            pose.y_m + offset * math.sin(pose.theta_rad),
        )
        cmd = VelocityCmd(rng.uniform(-0.16, 0.16), rng.uniform(-0.16, 0.16), rng.uniform(-3, 3))
        peer = Pose2D(rng.uniform(0, 1.165), rng.uniform(0, 0.7), 0)
        age, horizon, speed = rng.uniform(0, 0.3), rng.uniform(0.01, 0.5), 0.24
        if not is_cargo_peer_motion_safe(
            pose,
            cmd,
            horizon,
            cargo_xy=cargo,
            peer_pose=peer,
            peer_age_s=age,
            peer_max_speed_mps=speed,
        ):
            continue
        accepted += 1
        for index in range(41):
            t = horizon * index / 40
            theta = pose.theta_rad + cmd.wz_radps * t
            dx = (
                cmd.vx_mps * (math.sin(theta) - math.sin(pose.theta_rad))
                + cmd.vy_mps * (math.cos(theta) - math.cos(pose.theta_rad))
            ) / cmd.wz_radps
            dy = (
                cmd.vx_mps * (math.cos(pose.theta_rad) - math.cos(theta))
                + cmd.vy_mps * (math.sin(theta) - math.sin(pose.theta_rad))
            ) / cmd.wz_radps
            carried = (
                pose.x_m + dx + offset * math.cos(theta),
                pose.y_m + dy + offset * math.sin(theta),
            )
            for hypothesis in (cargo, carried):
                assert math.dist(hypothesis, (peer.x_m, peer.y_m)) > radius + speed * (age + t)
    assert accepted > 200
