"""Offline tests for pib_sdk.features.gestures (no robot, no rosbridge)."""

from __future__ import annotations

import numpy as np
import pinocchio as pin
import pytest

from pib_sdk.features.gestures import (
    HAND_SHAPES_DEG,
    HEAD_TILT_LIMIT_DEG,
    MIN_TARGET_DISTANCE_MM,
    Gesture,
    GestureError,
    HandShape,
    greet,
    locate_object,
    look_at,
    point_to,
)
from pib_sdk.kinematics import HeadKinematics
from pib_sdk.robot_model import get_arm_model

# A point about 1.2 m in front of the robot (-Y is forward), slightly to each side.
FRONT_RIGHT = np.array([-500.0, -1000.0, 300.0])
FRONT_LEFT = np.array([300.0, -900.0, 900.0])


def _angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    cosine = np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b))
    return float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))


def _arm_points(side: str, arm_deg) -> dict[str, np.ndarray]:
    chain = get_arm_model(side)
    model, data = chain.model, chain.create_data()
    pin.forwardKinematics(model, data, np.deg2rad(np.asarray(arm_deg, dtype=float)))
    pin.updateFramePlacements(model, data)
    joint = {
        name: data.oMi[model.getJointId(name)].translation.copy() for name in chain.joint_names
    }
    return {
        "shoulder": joint[chain.joint_names[0]],
        "elbow": joint[chain.joint_names[3]],
        "palm": data.oMf[model.getFrameId(chain.definition.tip_frame)].translation.copy(),
    }


class FakeWriter:
    def __init__(self, result: bool = True):
        self.calls: list[tuple] = []
        self.result = result

    def move(self, *args):
        self.calls.append(args)
        return self.result


def test_look_at_centres_the_target_on_the_optical_axis():
    head = HeadKinematics()
    seen_from = head.camera_pose_deg(-60.0, 15.0)
    target = seen_from.translation + 1500.0 * seen_from.rotation[:, 2]

    gesture = look_at(target)

    assert gesture.motor_names == ("turn_head_motor", "tilt_forward_motor")
    pan_deg, tilt_deg = gesture.waypoints_deg[0]
    camera = head.camera_pose_deg(pan_deg, tilt_deg)
    assert _angle_deg(camera.rotation[:, 2], target - camera.translation) < 0.1
    np.testing.assert_allclose([pan_deg, tilt_deg], [-60.0, 15.0], atol=0.2)


def test_look_at_keeps_the_tilt_safety_limit():
    head = HeadKinematics()
    seen_from = head.camera_pose_deg(-60.0, 25.0)
    target = seen_from.translation + 1500.0 * seen_from.rotation[:, 2]

    assert abs(look_at(target, tilt_limit_deg=10.0).waypoints_deg[0][1]) <= 10.0 + 1e-9
    assert abs(look_at(target).waypoints_deg[0][1]) <= HEAD_TILT_LIMIT_DEG + 1e-9


def test_look_at_refuses_a_target_outside_the_pan_range():
    seen_from = HeadKinematics().camera_pose_deg(-135.0, 0.0)  # forward kinematics ignores limits
    beyond = seen_from.translation + 1500.0 * seen_from.rotation[:, 2]
    with pytest.raises(GestureError, match="out of reach"):
        look_at(beyond)


def test_locate_object_round_trips_through_the_camera_pose():
    camera_point = np.array([100.0, -50.0, 900.0])
    base_point = locate_object(camera_point, head_deg=(15.0, -10.0))

    camera = HeadKinematics().camera_pose_deg(15.0, -10.0)
    np.testing.assert_allclose(camera.actInv(base_point), camera_point, atol=1e-9)


def test_locate_object_reads_the_head_pose_from_telemetry():
    class FakeTelemetry:
        def get_positions_deg(self, names):
            assert list(names) == ["turn_head_motor", "tilt_forward_motor"]
            return {"turn_head_motor": 15.0, "tilt_forward_motor": -10.0}

    camera_point = [100.0, -50.0, 900.0]
    np.testing.assert_allclose(
        locate_object(camera_point, telemetry=FakeTelemetry()),
        locate_object(camera_point, head_deg=(15.0, -10.0)),
    )


def test_locate_object_then_look_at_points_the_camera_at_the_object():
    base_point = locate_object([0.0, 0.0, 1200.0], head_deg=(-45.0, 5.0))
    np.testing.assert_allclose(look_at(base_point).waypoints_deg[0], [-45.0, 5.0], atol=0.2)


@pytest.mark.parametrize(("side", "target"), [("right", FRONT_RIGHT), ("left", FRONT_LEFT)])
@pytest.mark.parametrize("style", ["straight_arm", "bent_arm"])
def test_point_to_aims_the_arm_at_the_target(side, target, style):
    gesture = point_to(target, side, style=style, hand="index_finger", min_distance_mm=0.0)

    arm_deg = gesture.waypoints_deg[0][:6]
    points = _arm_points(side, arm_deg)
    pivot = points["shoulder"] if style == "straight_arm" else points["elbow"]
    assert _angle_deg(points["palm"] - pivot, target - pivot) < 2.0

    lower, upper = get_arm_model(side).joint_limits_deg
    assert np.all(np.asarray(arm_deg) >= np.maximum(lower, -90.0) - 1e-6)
    assert np.all(np.asarray(arm_deg) <= np.minimum(upper, 90.0) + 1e-6)
    assert gesture.motor_names[:6] == get_arm_model(side).motor_names
    assert gesture.motor_names[6] == f"index_{side}_stretch"
    assert gesture.waypoints_deg[0][6:] == HAND_SHAPES_DEG[HandShape.INDEX_FINGER]


def test_point_to_refuses_a_target_inside_the_safety_distance():
    shoulder = _arm_points("right", [0.0] * 6)["shoulder"]
    too_close = shoulder + np.array([-200.0, -300.0, 0.0])
    with pytest.raises(GestureError, match="safety distance"):
        point_to(too_close, "right", style="straight_arm")
    assert MIN_TARGET_DISTANCE_MM["straight_arm"] > np.linalg.norm(too_close - shoulder)


def test_point_to_refuses_a_target_out_of_reach():
    behind_left = np.array([1500.0, 1500.0, 500.0])
    with pytest.raises(GestureError, match="out of reach"):
        point_to(behind_left, "right", style="straight_arm", min_distance_mm=0.0)


@pytest.mark.parametrize("style", ["wave", "shake_hands"])
def test_greet_swings_the_elbow_and_returns_to_the_aimed_pose(style):
    gesture = greet(FRONT_RIGHT, "right", style=style, repetitions=3, amplitude_deg=20.0)

    assert gesture.name == style
    assert len(gesture) == 1 + 2 * 3 + 1
    elbow = [waypoint[3] for waypoint in gesture.waypoints_deg]
    assert elbow[0] == elbow[-1]
    lower, upper = get_arm_model("right").joint_limits_deg
    for swing in elbow[1:-1]:
        assert lower[3] - 1e-9 <= swing <= upper[3] + 1e-9
        assert abs(swing - elbow[0]) <= 20.0 + 1e-9
    # Near a joint limit the swing is clipped on that side but still moves on the other.
    assert max(elbow) - min(elbow) >= 20.0 - 1e-9
    open_hand = HAND_SHAPES_DEG[HandShape.OPEN_HAND]
    assert all(waypoint[6:] == open_hand for waypoint in gesture.waypoints_deg)


def test_invalid_arguments_raise_value_error():
    with pytest.raises(ValueError, match="style"):
        point_to(FRONT_RIGHT, "right", style="wave")
    with pytest.raises(ValueError, match="hand"):
        point_to(FRONT_RIGHT, "right", hand="fist")
    with pytest.raises(ValueError, match="arm side"):
        greet(FRONT_RIGHT, "middle")
    with pytest.raises(ValueError, match="3 elements"):
        look_at([1.0, 2.0])
    with pytest.raises(ValueError, match="repetitions"):
        greet(FRONT_RIGHT, repetitions=-1)


def test_play_sends_every_waypoint_with_interleaved_motor_names():
    gesture = Gesture(
        name="demo",
        motor_names=("turn_head_motor", "tilt_forward_motor"),
        waypoints_deg=((10.0, 5.0), (20.0, -5.0)),
    )
    writer = FakeWriter()

    assert gesture.play(writer, hold_s=0.0) is True
    assert writer.calls == [
        ("turn_head_motor", 10.0, "tilt_forward_motor", 5.0),
        ("turn_head_motor", 20.0, "tilt_forward_motor", -5.0),
    ]
    assert gesture.target_deg == {"turn_head_motor": 10.0, "tilt_forward_motor": 5.0}


def test_play_reports_failures_and_honours_stop():
    gesture = Gesture(name="demo", motor_names=("wrist_right",), waypoints_deg=((1.0,), (2.0,)))
    assert gesture.play(FakeWriter(result=False), hold_s=0.0) is False

    writer = FakeWriter()
    assert gesture.play(writer, hold_s=0.0, stop=lambda: True) is True
    assert writer.calls == []


def test_gesture_validates_waypoint_width():
    with pytest.raises(ValueError):
        Gesture(name="bad", motor_names=("a", "b"), waypoints_deg=((1.0,),))
    with pytest.raises(ValueError):
        Gesture(name="empty", motor_names=("a",), waypoints_deg=())
