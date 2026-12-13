"""Unit tests for the radian-canonical move API and per-joint limit validation.

Everything here runs offline: ``_send_joint_trajectory`` is exercised through
the fake rosbridge services from ``conftest``, so no ROS installation is
required. The tests pin the contracts that matter for the control API:

* ``move_rad`` and ``move_deg`` send the same trajectory for one command,
* each joint is checked against its own mechanical range from the release
  joint table instead of a global ±90 degree window,
* out-of-range commands raise before any trajectory is sent,
* ``move`` stays a deprecated alias of ``move_deg``,
* hand actions use the native zero pose (open = 0, closed = 90 degrees).
"""

from __future__ import annotations

import numpy as np
import pytest

from conftest import patch_roslibpy
from pib_sdk import control, joint_limits
from pib_sdk.control import (
    All,
    Write,
    close_left_hand,
    close_right_hand,
    head,
    left_arm,
    open_left_hand,
    open_right_hand,
    right_arm,
)
from pib_sdk.joint_limits import JointLimitError, limits_rad

LEFT_FINGERS = tuple(control._MOTOR_GROUPS["left_hand"])


@pytest.fixture
def fake_roslibpy(monkeypatch):
    return patch_roslibpy(monkeypatch, control)


@pytest.fixture
def writer(fake_roslibpy):
    # The fake services exist once Write has built them; accept every command.
    writer = Write(host="localhost")
    _topics, services = fake_roslibpy
    services["/apply_joint_trajectory"].default_response = {"successful": True, "results": []}
    return writer


def sent_trajectories(fake_roslibpy):
    """Every joint-trajectory request the fake service received."""
    _topics, services = fake_roslibpy
    return [call["joint_trajectory"] for call in services["/apply_joint_trajectory"].calls]


# --------------------------------------------------------------------------- #
# The release joint table                                                      #
# --------------------------------------------------------------------------- #
def test_joint_table_describes_26_unique_dof_joints():
    assert len(joint_limits.JOINT_KEYS) == 26
    assert len(set(joint_limits.JOINT_KEYS)) == 26
    for key in joint_limits.JOINT_KEYS:
        assert joint_limits.urdf_joint(key).startswith("dof_")


def test_limits_match_the_native_mechanical_ranges():
    np.testing.assert_allclose(limits_rad("shoulder_vertical_left"), (0.0, 3.14159))
    np.testing.assert_allclose(limits_rad("elbow_left"), (0.0, 2.35619))
    np.testing.assert_allclose(limits_rad("index_left_stretch"), (0.0, 1.5708))
    np.testing.assert_allclose(limits_rad("wrist_left"), (-0.523599, 0.523599))
    np.testing.assert_allclose(limits_rad("turn_head_motor"), (-1.5708, 1.5708))
    np.testing.assert_allclose(limits_rad("tilt_forward_motor"), (-0.785398, 0.785398))


def test_unknown_joint_key_is_a_key_error():
    with pytest.raises(KeyError, match="shoulder_diagonal_left"):
        limits_rad("shoulder_diagonal_left")


def test_validate_rad_accepts_the_interval_endpoints():
    joint_limits.validate_rad("elbow_left", 0.0)
    joint_limits.validate_rad("elbow_left", 3.0 * np.pi / 4.0)
    joint_limits.validate_rad("wrist_left", np.pi / 6.0)
    joint_limits.validate_rad("wrist_left", -np.pi / 6.0)


def test_validate_rad_names_key_value_and_limits():
    with pytest.raises(JointLimitError) as excinfo:
        joint_limits.validate_rad("wrist_right", 1.0)
    message = str(excinfo.value)
    assert "wrist_right" in message
    assert "1 rad" in message
    assert "-0.523599" in message and "0.523599" in message
    assert isinstance(excinfo.value, ValueError)


# --------------------------------------------------------------------------- #
# move_rad / move_deg equivalence                                              #
# --------------------------------------------------------------------------- #
def test_move_rad_and_move_deg_send_the_same_trajectory(writer, fake_roslibpy):
    writer.move_rad("shoulder_vertical_left", np.deg2rad(90.0), "wrist_left", np.deg2rad(20.0))
    writer.move_deg("shoulder_vertical_left", 90.0, "wrist_left", 20.0)

    rad_trajectory, deg_trajectory = sent_trajectories(fake_roslibpy)
    assert rad_trajectory["joint_names"] == deg_trajectory["joint_names"]
    np.testing.assert_allclose(
        rad_trajectory["points"][0]["positions"],
        deg_trajectory["points"][0]["positions"],
        rtol=0,
        atol=1e-12,
    )
    np.testing.assert_allclose(
        deg_trajectory["points"][0]["positions"],
        [np.pi / 2.0, np.deg2rad(20.0)],
        rtol=0,
        atol=1e-12,
    )


def test_move_rad_uniform_mode_passes_the_angle_through_unchanged(writer, fake_roslibpy):
    writer.move_rad(right_arm, 0.25)

    (trajectory,) = sent_trajectories(fake_roslibpy)
    assert trajectory["joint_names"] == control._MOTOR_GROUPS["right_arm"]
    np.testing.assert_allclose(
        trajectory["points"][0]["positions"],
        [0.25] * len(control._MOTOR_GROUPS["right_arm"]),
        rtol=0,
        atol=1e-12,
    )


def test_move_rad_vector_mode_maps_each_angle_to_its_joint(writer, fake_roslibpy):
    writer.move_rad("shoulder_vertical_left", 0.5, "wrist_left", -0.2)

    (trajectory,) = sent_trajectories(fake_roslibpy)
    assert trajectory["joint_names"] == ["shoulder_vertical_left", "wrist_left"]
    np.testing.assert_allclose(
        trajectory["points"][0]["positions"], [0.5, -0.2], rtol=0, atol=1e-12
    )


def test_move_deg_uses_plain_deg2rad_without_a_global_window(writer, fake_roslibpy):
    # 90 degrees sits at the old guard's edge; 150 degrees is well past it but
    # still inside the shoulder's 0...pi mechanical range.
    writer.move_deg("shoulder_vertical_left", 150.0)

    (trajectory,) = sent_trajectories(fake_roslibpy)
    np.testing.assert_allclose(
        trajectory["points"][0]["positions"], [np.deg2rad(150.0)], rtol=0, atol=1e-12
    )


# --------------------------------------------------------------------------- #
# Per-joint limit enforcement                                                  #
# --------------------------------------------------------------------------- #
def test_shoulder_at_plus_90_degrees_is_accepted(writer, fake_roslibpy):
    assert writer.move_deg("shoulder_vertical_left", 90.0) is True

    (trajectory,) = sent_trajectories(fake_roslibpy)
    np.testing.assert_allclose(
        trajectory["points"][0]["positions"], [np.pi / 2.0], rtol=0, atol=1e-12
    )


def test_out_of_range_move_raises_and_sends_nothing(writer, fake_roslibpy):
    with pytest.raises(JointLimitError) as excinfo:
        writer.move_deg("elbow_left", 200.0)

    message = str(excinfo.value)
    assert "elbow_left" in message
    assert "3.49066" in message  # deg2rad(200)
    assert "2.35619" in message  # the joint's upper limit
    assert sent_trajectories(fake_roslibpy) == []


def test_uniform_move_validates_each_joint_against_its_own_limit(writer, fake_roslibpy):
    # 0.6 rad is fine for the shoulder (0...pi) but past the wrist's +pi/6 stop,
    # so the whole command is rejected before anything is sent.
    assert limits_rad("shoulder_vertical_right")[1] > 0.6 > limits_rad("wrist_right")[1]

    with pytest.raises(JointLimitError, match="wrist_right"):
        writer.move_rad(right_arm, 0.6)

    assert sent_trajectories(fake_roslibpy) == []


def test_vector_move_validates_each_pair(writer, fake_roslibpy):
    writer.move_rad("elbow_right", 0.1, "wrist_right", 0.2)  # both inside their limits
    assert len(sent_trajectories(fake_roslibpy)) == 1

    with pytest.raises(JointLimitError, match="wrist_right"):
        writer.move_rad("elbow_right", 0.1, "wrist_right", 1.0)
    assert len(sent_trajectories(fake_roslibpy)) == 1  # the failing call sent nothing


def test_uniform_move_rejects_a_negative_shoulder_angle(writer, fake_roslibpy):
    # Native zero is the arm hanging down: shoulder_vertical cannot go negative.
    with pytest.raises(JointLimitError, match="shoulder_vertical_left"):
        writer.move_deg(left_arm, -30.0)
    assert sent_trajectories(fake_roslibpy) == []


def test_unknown_joint_key_surfaces_as_key_error(writer, fake_roslibpy):
    with pytest.raises(KeyError, match="not_a_joint"):
        writer.move_rad("not_a_joint", 0.0)
    assert sent_trajectories(fake_roslibpy) == []


# --------------------------------------------------------------------------- #
# Deprecated move() alias                                                      #
# --------------------------------------------------------------------------- #
def test_move_is_a_deprecated_alias_for_move_deg(writer, fake_roslibpy):
    with pytest.warns(DeprecationWarning, match="move_rad"):
        assert writer.move(right_arm, 10.0) is True
    assert writer.move_deg(right_arm, 10.0) is True

    deprecated_trajectory, deg_trajectory = sent_trajectories(fake_roslibpy)
    assert deprecated_trajectory["joint_names"] == deg_trajectory["joint_names"]
    np.testing.assert_allclose(
        deprecated_trajectory["points"][0]["positions"],
        deg_trajectory["points"][0]["positions"],
        rtol=0,
        atol=1e-12,
    )


def test_move_alias_keeps_hand_action_tokens_working(writer):
    with pytest.warns(DeprecationWarning):
        assert writer.move(close_right_hand) is True


# --------------------------------------------------------------------------- #
# Hand actions at the native zero pose                                         #
# --------------------------------------------------------------------------- #
def test_open_left_hand_sends_zero_radians(writer, fake_roslibpy):
    assert writer.move_rad(open_left_hand) is True

    (trajectory,) = sent_trajectories(fake_roslibpy)
    assert trajectory["joint_names"] == list(LEFT_FINGERS)
    np.testing.assert_allclose(
        trajectory["points"][0]["positions"], [0.0] * len(LEFT_FINGERS), rtol=0, atol=1e-12
    )


def test_close_left_hand_sends_half_pi_radians(writer, fake_roslibpy):
    assert writer.move_deg(close_left_hand) is True

    (trajectory,) = sent_trajectories(fake_roslibpy)
    assert trajectory["joint_names"] == list(LEFT_FINGERS)
    np.testing.assert_allclose(
        trajectory["points"][0]["positions"],
        [np.pi / 2.0] * len(LEFT_FINGERS),
        rtol=0,
        atol=1e-12,
    )


@pytest.mark.parametrize(
    ("token", "constant"),
    [(open_left_hand, control.OPEN_HAND_RAD), (close_left_hand, control.CLOSED_HAND_RAD)],
    ids=["open_left", "close_left"],
)
def test_hand_action_targets_stay_inside_the_finger_limits(token, constant):
    assert token.name in control._HAND_ACTIONS
    for finger in LEFT_FINGERS:
        lower, upper = limits_rad(finger)
        assert lower <= constant <= upper
    assert control.OPEN_HAND_RAD == 0.0
    assert control.CLOSED_HAND_RAD == pytest.approx(np.pi / 2.0)


def test_hand_actions_never_target_negative_angles(writer, fake_roslibpy):
    # The old API opened the hand at -90 degrees; native zero is the open hand.
    writer.move_rad(open_right_hand)

    (trajectory,) = sent_trajectories(fake_roslibpy)
    assert trajectory["joint_names"] == list(control._MOTOR_GROUPS["right_hand"])
    assert min(trajectory["points"][0]["positions"]) >= 0.0


# --------------------------------------------------------------------------- #
# Timed trajectories: no global clamp                                          #
# --------------------------------------------------------------------------- #
def test_send_timed_trajectory_deg_uses_plain_deg2rad(writer, fake_roslibpy):
    writer.send_timed_trajectory_deg(
        ["shoulder_vertical_left"], [([120.0], 1.0)]
    )

    (trajectory,) = sent_trajectories(fake_roslibpy)
    np.testing.assert_allclose(
        trajectory["points"][0]["positions"], [np.deg2rad(120.0)], rtol=0, atol=1e-12
    )


def test_send_timed_trajectory_keeps_centidegrees_without_a_clamp(writer, fake_roslibpy):
    writer.send_timed_trajectory(["shoulder_vertical_left"], [([12000.0], 0.5)])

    (trajectory,) = sent_trajectories(fake_roslibpy)
    np.testing.assert_allclose(
        trajectory["points"][0]["positions"], [np.deg2rad(120.0)], rtol=0, atol=1e-12
    )


# --------------------------------------------------------------------------- #
# Selector grammar still works in both units                                   #
# --------------------------------------------------------------------------- #
def test_group_tokens_and_all_still_expand_in_radian_mode(writer, fake_roslibpy):
    writer.move_rad(All, 0.0)
    writer.move_rad(head, 0.0, 0.0)

    all_trajectory, head_trajectory = sent_trajectories(fake_roslibpy)
    assert set(all_trajectory["joint_names"]) == set(control._MOTOR_GROUPS["left_arm"]) | set(
        control._MOTOR_GROUPS["right_arm"]
    ) | set(control._MOTOR_GROUPS["left_hand"]) | set(control._MOTOR_GROUPS["right_hand"]) | set(
        control._MOTOR_GROUPS["head"]
    )
    assert head_trajectory["joint_names"] == ["turn_head_motor", "tilt_forward_motor"]


def test_every_control_motor_name_exists_in_the_joint_table(writer, fake_roslibpy):
    # A group move validates each motor, so the control vocabulary and the
    # release joint table must agree exactly.
    control_motors = set(control._all_motor_names())
    assert control_motors == set(joint_limits.JOINT_KEYS)

    writer.move_rad(All, 0.0)
    (trajectory,) = sent_trajectories(fake_roslibpy)
    assert set(trajectory["joint_names"]) == control_motors


def test_left_hand_group_expands_to_finger_motors_in_the_table(writer, fake_roslibpy):
    # Group tokens must expand to joints the limit table knows about, otherwise
    # validating a group move would raise KeyError.
    writer.move_rad(close_left_hand)

    (trajectory,) = sent_trajectories(fake_roslibpy)
    assert trajectory["joint_names"] == list(LEFT_FINGERS)
    assert all(name in joint_limits.JOINT_KEYS for name in trajectory["joint_names"])
    assert all(name.endswith(("_stretch", "_opposition")) for name in trajectory["joint_names"])
