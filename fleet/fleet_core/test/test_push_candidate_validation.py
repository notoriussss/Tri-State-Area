"""Pure nominal push-candidate certificates retain captured scene identity."""

from dataclasses import FrozenInstanceError, replace

import pytest
from fleet_core.constants import CubeColor, PushMode
from fleet_core.navigation import NavigationConfig, PushPlan, compute_approach_pose
from fleet_core.push_candidate_validation import validate_push_candidate
from fleet_core.types import CubeObservation, Pose2D


def scene():
    target = CubeObservation(2, CubeColor.BLUE, 0.8226023977397409, 0.5436270374018454, 1.0)
    others = (
        CubeObservation(1, CubeColor.BLUE, 0.4229665096795997, 0.5355862623274804, 1.0),
        CubeObservation(3, CubeColor.YELLOW, 0.41591274034646114, 0.16402492436597554, 1.0),
        CubeObservation(4, CubeColor.YELLOW, 0.8228589605659412, 0.15906679665461035, 1.0),
        CubeObservation(5, CubeColor.RED, 0.06, 0.35, 1.0),
    )
    points = ((0.86, 0.535), (0.735, 0.485), (0.85, 0.45))
    plan = PushPlan(
        PushMode.BORDER_SWEEP,
        compute_approach_pose((target.x_m, target.y_m), points[0], offset_m=0.14),
        points,
    )
    return dict(
        start=Pose2D(0.22, 0.54, 0.0),
        target=target,
        plan=plan,
        other_cubes=others,
        peer_obstacles=((0.13550101625596433, 0.13550101625596433, 0.2760020325119287),),
        navigation=NavigationConfig(),
        release_distance_m=0.12,
    )


def test_known_four_cube_witness_has_explicit_initial_and_ordered_transition_proofs():
    inputs = scene()
    result = validate_push_candidate(**inputs)
    assert result is not None
    assert result.plan == inputs["plan"]
    assert result.initial_ingress.stages[0].start == inputs["start"]
    assert result.initial_ingress.stages[0].waypoints[-1] == inputs["start"]
    assert len(result.transitions) == 2
    assert result.peer_obstacles == inputs["peer_obstacles"]
    assert result.target == inputs["target"]
    assert result.navigation == inputs["navigation"]
    with pytest.raises(FrozenInstanceError):
        result.target = inputs["target"]


def test_actual_blocking_peer_is_not_replaced_with_a_hypothetical_hold():
    inputs = scene()
    inputs["peer_obstacles"] = ((0.22, 0.54, 0.2760020325119287),)
    assert validate_push_candidate(**inputs) is None


@pytest.mark.parametrize(
    "case",
    [
        "identity",
        "red_target",
        "nonfinite",
        "changed_approach",
        "large_reserve",
        "arrival_noise",
        "release",
        "mutable",
    ],
)
def test_invalid_or_uncertified_candidate_fails_closed(case):
    inputs = scene()
    if case == "identity":
        inputs["other_cubes"] += (inputs["target"],)
    if case == "red_target":
        inputs["target"] = replace(inputs["target"], color=CubeColor.RED)
    if case == "nonfinite":
        inputs["start"] = Pose2D(float("nan"), 0.54, 0.0)
    if case == "changed_approach":
        inputs["plan"] = replace(inputs["plan"], approach_pose=Pose2D(0.8, 0.4, 0.0))
    if case == "large_reserve":
        inputs["navigation"] = NavigationConfig(corridor_half_width_m=0.35)
    if case == "arrival_noise":
        inputs["navigation"] = NavigationConfig(stage_arrival_reserve_m=0.0125)
    if case == "release":
        inputs["release_distance_m"] = -0.1
    if case == "mutable":
        inputs["other_cubes"] = list(inputs["other_cubes"])
    assert validate_push_candidate(**inputs) is None


def test_safe_transitions_cannot_hide_a_collision_in_push_edge():
    inputs = scene()
    inputs["other_cubes"] += (CubeObservation(99, CubeColor.RED, 0.8, 0.51, 1.0),)
    assert validate_push_candidate(**inputs) is None


def test_invalid_actual_start_cannot_be_replaced_by_first_nominal_stance():
    inputs = scene()
    inputs["start"] = Pose2D(0.4229665096795997, 0.5355862623274804, 0.0)
    assert validate_push_candidate(**inputs) is None


def test_certificate_rejects_transition_proofs_in_wrong_stage_order():
    result = validate_push_candidate(**scene())
    assert result is not None
    with pytest.raises(ValueError):
        replace(result, transitions=tuple(reversed(result.transitions)))


def test_malformed_mutable_navigation_catalogue_fails_closed():
    inputs = scene()
    inputs["navigation"] = replace(inputs["navigation"], break_offsets_m=[0.1])
    assert validate_push_candidate(**inputs) is None
