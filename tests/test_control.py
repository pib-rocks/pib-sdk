"""Offline tests for pib_sdk.control (no rosbridge connection required).

These cover the pure argument-parsing helpers behind ``Write.move`` /
``Write.set``, the command-line parser, and the naming contract between the
kinematics chains and the control motor groups.
"""

import numpy as np
import pytest

from conftest import patch_roslibpy
from pib_sdk import control
from pib_sdk.control import (
    All,
    Write,
    _build_argument_parser,
    _degrees_to_internal_units,
    _expand_motor_specs,
    _expand_token,
    _parse_uniform_move,
    _parse_vector_move,
    _seconds_to_time_from_start,
    default,
    left_arm,
    open_right_hand,
    right_arm,
    right_hand,
)
from pib_sdk.robot_model import HEAD, LEFT_ARM, RIGHT_ARM

ARM_JOINT_COUNT = 6


@pytest.fixture
def fake_roslibpy(monkeypatch):
    return patch_roslibpy(monkeypatch, control)


def test_write_supports_the_context_manager_protocol(fake_roslibpy):
    with Write(host="localhost") as writer:
        assert isinstance(writer, Write)


def test_write_close_is_safe_to_call_more_than_once(fake_roslibpy):
    writer = Write(host="localhost")
    writer.close()
    writer.close()


# --------------------------------------------------------------------------- #
# Kinematics <-> control naming contract                                       #
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize(
    ("definition", "group_name"),
    [(RIGHT_ARM, "right_arm"), (LEFT_ARM, "left_arm"), (HEAD, "head")],
    ids=lambda value: getattr(value, "name", value),
)
def test_chain_motor_names_match_control_groups(definition, group_name):
    """IK output order must feed ``Write.move(<group>, *q_deg)`` unchanged."""
    assert list(definition.motor_names) == control._MOTOR_GROUPS[group_name]


# --------------------------------------------------------------------------- #
# Token expansion                                                              #
# --------------------------------------------------------------------------- #
def test_expand_token_returns_group_motors():
    assert _expand_token(right_arm) == control._MOTOR_GROUPS["right_arm"]


def test_expand_token_all_covers_every_group():
    names = _expand_token(All)
    for group in control._MOTOR_GROUPS.values():
        assert set(group) <= set(names)


def test_expand_token_action_tokens_expand_to_nothing():
    assert _expand_token(open_right_hand) == []
    assert _expand_token(default) == []


def test_expand_motor_specs_mixes_strings_and_tokens():
    names = _expand_motor_specs(["wrist_right", left_arm])
    assert names[0] == "wrist_right"
    assert names[1:] == control._MOTOR_GROUPS["left_arm"]


def test_expand_motor_specs_rejects_unsupported_types():
    with pytest.raises(TypeError, match="Unsupported motor spec"):
        _expand_motor_specs([3.14])


# --------------------------------------------------------------------------- #
# Degree conversion                                                            #
# --------------------------------------------------------------------------- #
def test_degrees_to_internal_units_scales_by_one_hundred():
    assert _degrees_to_internal_units(45.0) == 4500.0
    assert _degrees_to_internal_units(-90.0) == -9000.0


def test_degrees_to_internal_units_does_not_apply_a_global_window():
    # Per-joint limits are the authority now; the centidegree path just scales.
    assert _degrees_to_internal_units(120.0) == 12000.0
    assert _degrees_to_internal_units(-120.0) == -12000.0


# --------------------------------------------------------------------------- #
# move() argument parsing                                                      #
# --------------------------------------------------------------------------- #
def test_vector_move_one_angle_per_named_motor():
    parsed = _parse_vector_move(["wrist_right", 10.0, "elbow_right", -5.0])
    assert parsed == (["wrist_right", "elbow_right"], [10.0, -5.0])


def test_vector_move_token_consumes_one_angle_per_group_motor():
    angles = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
    parsed = _parse_vector_move([right_arm, *angles])
    assert parsed is not None
    motor_names, degrees = parsed
    assert motor_names == control._MOTOR_GROUPS["right_arm"]
    assert degrees == angles


def test_vector_move_falls_back_when_angles_are_missing():
    # Only one angle for a six-motor group: not a vector-mode call.
    assert _parse_vector_move([right_arm, -30.0]) is None


def test_vector_move_rejects_unsupported_selector_type():
    with pytest.raises(TypeError, match="Unsupported arg"):
        _parse_vector_move([object(), 1.0])


def test_uniform_move_applies_one_angle_to_every_motor():
    motor_names, angle = _parse_uniform_move([right_arm, "wrist_left", -30.0])
    assert motor_names == control._MOTOR_GROUPS["right_arm"] + ["wrist_left"]
    assert angle == -30.0


def test_uniform_move_requires_trailing_number():
    with pytest.raises(TypeError, match="trailing degree number"):
        _parse_uniform_move([right_arm, "wrist_left"])


def test_uniform_move_requires_at_least_one_motor():
    with pytest.raises(ValueError, match="No motors specified"):
        _parse_uniform_move([default, 10.0])


def test_move_parsing_supports_ik_star_unpacking():
    """`w.move(right_arm, *q_deg)` with six IK angles is a vector-mode call."""
    q_deg = [12.5, -45.0, 7.5, 30.0, -60.0, 15.0]
    parsed = _parse_vector_move([right_arm, *q_deg])
    assert parsed is not None
    assert parsed[0] == control._MOTOR_GROUPS["right_arm"]
    assert len(parsed[0]) == ARM_JOINT_COUNT


# --------------------------------------------------------------------------- #
# Command-line parser                                                          #
# --------------------------------------------------------------------------- #
def test_cli_parses_move_command():
    parser = _build_argument_parser()
    args = parser.parse_args(["--host", "pib.local", "move", "right_arm", "-20"])
    assert args.host == "pib.local"
    assert args.cmd == "move"
    assert args.names == ["right_arm", "-20"]


def test_cli_parses_set_command_with_pulse_widths():
    parser = _build_argument_parser()
    args = parser.parse_args(
        ["set", "All", "--pulse-width-min", "700", "--pulse-width-max", "2500"]
    )
    assert args.cmd == "set"
    assert args.pulse_width_min == 700
    assert args.pulse_width_max == 2500


def test_hand_tokens_expose_expected_motor_names():
    names = _expand_token(right_hand)
    assert "thumb_right_opposition" in names
    assert all(name.endswith(("_stretch", "_opposition")) for name in names)


# --------------------------------------------------------------------------- #
# Timed via-point trajectories                                                 #
# --------------------------------------------------------------------------- #
def test_seconds_to_time_from_start_splits_sec_and_nanosec():
    assert _seconds_to_time_from_start(0) == {"sec": 0, "nanosec": 0}
    assert _seconds_to_time_from_start(1.5) == {"sec": 1, "nanosec": 500_000_000}
    assert _seconds_to_time_from_start(2.5) == {"sec": 2, "nanosec": 500_000_000}


def test_send_timed_trajectory_uses_standard_layout(fake_roslibpy):
    _topics, services = fake_roslibpy
    writer = Write(host="localhost")
    services["/apply_joint_trajectory"].default_response = {"successful": True, "results": []}

    result = writer.send_timed_trajectory(
        ["elbow_right", "wrist_right"],
        [([4500.0, -1000.0], 1.0), ([0.0, -500.0], 2.5)],
    )

    assert result.successful is True
    trajectory = services["/apply_joint_trajectory"].calls[0]["joint_trajectory"]
    points = trajectory["points"]
    assert trajectory["joint_names"] == ["elbow_right", "wrist_right"]
    assert len(points) == 2
    np.testing.assert_allclose(
        points[0]["positions"],
        [np.deg2rad(45.0), np.deg2rad(-10.0)],
        rtol=0,
        atol=1e-12,
    )
    np.testing.assert_allclose(
        points[1]["positions"],
        [0.0, np.deg2rad(-5.0)],
        rtol=0,
        atol=1e-12,
    )
    assert all(len(point["positions"]) == 2 for point in points)
    assert points[0]["time_from_start"] == {"sec": 1, "nanosec": 0}
    assert points[1]["time_from_start"] == {"sec": 2, "nanosec": 500_000_000}


def test_move_vector_mode_sends_one_point_with_all_positions(fake_roslibpy):
    _topics, services = fake_roslibpy
    writer = Write(host="localhost")
    services["/apply_joint_trajectory"].default_response = {"successful": True, "results": []}

    writer.move_deg("elbow_right", 45.0, "wrist_right", -10.0)

    trajectory = services["/apply_joint_trajectory"].calls[0]["joint_trajectory"]
    points = trajectory["points"]
    assert trajectory["joint_names"] == ["elbow_right", "wrist_right"]
    assert len(points) == 1
    np.testing.assert_allclose(
        points[0]["positions"],
        [np.deg2rad(45.0), np.deg2rad(-10.0)],
        rtol=0,
        atol=1e-12,
    )
    assert points[0]["time_from_start"] == {"sec": 0, "nanosec": 1_000_000}


def test_move_uniform_mode_sends_one_point_with_repeated_angles(fake_roslibpy):
    _topics, services = fake_roslibpy
    writer = Write(host="localhost")
    services["/apply_joint_trajectory"].default_response = {"successful": True, "results": []}

    writer.move_deg(right_arm, 20.0)

    trajectory = services["/apply_joint_trajectory"].calls[0]["joint_trajectory"]
    points = trajectory["points"]
    assert trajectory["joint_names"] == control._MOTOR_GROUPS["right_arm"]
    assert len(points) == 1
    expected = [np.deg2rad(20.0)] * len(trajectory["joint_names"])
    np.testing.assert_allclose(points[0]["positions"], expected, rtol=0, atol=1e-12)


def test_apply_joint_trajectory_surfaces_per_motor_error_codes(fake_roslibpy):
    _topics, services = fake_roslibpy
    writer = Write(host="localhost")
    services["/apply_joint_trajectory"].default_response = {
        "successful": False,
        "results": [
            {
                "motor_name": "elbow_right",
                "successful": False,
                "error_code": "out_of_range",
                "detail": "position exceeds limit",
            },
            {"motor_name": "wrist_right", "successful": True, "error_code": "", "detail": ""},
        ],
    }

    assert writer.move_deg("elbow_right", 45.0, "wrist_right", -10.0) is False
    result = writer.last_joint_trajectory_result
    assert result is not None
    assert result.successful is False
    assert len(result.failed) == 1
    assert result.failed[0].motor_name == "elbow_right"
    assert result.failed[0].error_code == "out_of_range"

    with pytest.raises(control.JointTrajectoryError, match="elbow_right: out_of_range"):
        result.raise_if_failed()


def test_send_timed_trajectory_rad_uses_increasing_time_from_start(fake_roslibpy):
    _topics, services = fake_roslibpy
    writer = Write(host="localhost")
    services["/apply_joint_trajectory"].default_response = {"successful": True, "results": []}

    writer.send_timed_trajectory_rad(
        ["elbow_right", "wrist_right"],
        [([0.0, 0.0], 0.5), ([np.deg2rad(30.0), np.deg2rad(-5.0)], 2.0)],
    )

    points = services["/apply_joint_trajectory"].calls[0]["joint_trajectory"]["points"]
    assert len(points) == 2
    assert points[0]["time_from_start"] == {"sec": 0, "nanosec": 500_000_000}
    assert points[1]["time_from_start"] == {"sec": 2, "nanosec": 0}


def test_degrees_to_radians_matches_numpy_for_move_range():
    assert control._degrees_to_radians(45.0) == np.deg2rad(45.0)
    assert control._degrees_to_radians(-90.0) == np.deg2rad(-90.0)


def test_kinematics_deg_wrappers_still_match_radian_conversion():
    """Unchanged by rosbridge unit change; guards against accidental drift."""
    from pib_sdk.kinematics import fk, fk_deg

    q_deg = [0.0, 45.0, 0.0, 0.0, 90.0, 0.0]
    pose_rad = fk("right", np.deg2rad(q_deg))
    pose_deg = fk_deg("right", q_deg)
    np.testing.assert_allclose(pose_rad.translation, pose_deg.translation, atol=1e-9)
    np.testing.assert_allclose(pose_rad.rotation, pose_deg.rotation, atol=1e-9)
