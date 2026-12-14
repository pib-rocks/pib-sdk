"""Pin frame conventions and rad/deg wrapper consistency for pib_sdk.kinematics."""

import inspect
import xml.etree.ElementTree as ElementTree
from pathlib import Path

import numpy as np
import pytest

from pib_sdk.kinematics import (
    FK,
    IK,
    ArmKinematics,
    HeadKinematics,
    camera_pose,
    camera_pose_deg,
    fk,
    fk_deg,
    get_hand_position_xyz_deg,
    ik,
    ik_deg,
    pose_from_xyz_rpy,
    pose_from_xyz_rpy_deg,
    pose_to_xyz_rpy,
    pose_to_xyz_rpy_deg,
)
from pib_sdk.robot_model import HEAD, LEFT_ARM, RIGHT_ARM, ArmSide, get_chain_model

REPO_ROOT = Path(__file__).resolve().parents[1]
BUNDLED_URDF = REPO_ROOT / "src" / "pib_sdk" / "data" / "pib_model.urdf"

ZERO_Q = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

# Measured zero pose (mm) on the bundled native pib_5s export in REP-103
# base_footprint (+X forward, +Y left, +Z up, z=0 at zero-pose fingertip floor).
ZERO_PALM_MM = {
    ArmSide.LEFT: np.array([-0.0002, 226.0001, 191.9500]),
    ArmSide.RIGHT: np.array([-0.0002, -225.9987, 191.9500]),
}
# The export has no camera link; the head tip is the tilt motor's output shaft.
ZERO_HEAD_MM = np.array([48.0002, -41.4998, 819.9000])

# Native joint limits in degrees, keyed by URDF joint name (from the export's <limit>).
NATIVE_LIMITS_DEG = {
    "dof_shoulder_vertical_left": (0.0, 180.0),
    "dof_shoulder_horizontal_left": (0.0, 180.0),
    "dof_upper_arm_left_rotation": (-90.0, 90.0),
    "dof_elbow_left": (0.0, 135.0),
    "dof_lower_arm_left_rotation": (-90.0, 90.0),
    "dof_wrist_left": (-30.0, 30.0),
    "dof_shoulder_vertical_right": (0.0, 180.0),
    "dof_shoulder_horizontal_right": (0.0, 180.0),
    "dof_upper_arm_right_rotation": (-90.0, 90.0),
    "dof_elbow_right": (0.0, 135.0),
    "dof_lower_arm_right_rotation": (-90.0, 90.0),
    "dof_wrist_right": (-30.0, 30.0),
    "dof_turn_head_motor": (-90.0, 90.0),
    "dof_tilt_forward_motor": (-45.0, 45.0),
}

# Effective joint rotation axes in the REP-103 base frame at the neutral configuration,
# read from the joint's Jacobian column (the raw <axis> element is a local, pre-rotated
# vector and does not describe the motion in the base frame).
EFFECTIVE_AXES = {
    "dof_shoulder_vertical_left": np.array([0.0, -1.0, 0.0]),
    "dof_shoulder_horizontal_left": np.array([1.0, 0.0, 0.0]),
    "dof_upper_arm_left_rotation": np.array([0.0, 0.0, 1.0]),
    "dof_elbow_left": np.array([0.0, -1.0, 0.0]),
    "dof_lower_arm_left_rotation": np.array([0.0, 0.0, 1.0]),
    "dof_wrist_left": np.array([-1.0, 0.0, 0.0]),
    "dof_shoulder_vertical_right": np.array([0.0, -1.0, 0.0]),
    "dof_shoulder_horizontal_right": np.array([-1.0, 0.0, 0.0]),
    "dof_upper_arm_right_rotation": np.array([0.0, 0.0, -1.0]),
    "dof_elbow_right": np.array([0.0, -1.0, 0.0]),
    "dof_lower_arm_right_rotation": np.array([0.0, 0.0, -1.0]),
    "dof_wrist_right": np.array([1.0, 0.0, 0.0]),
    "dof_turn_head_motor": np.array([0.0, 0.0, 1.0]),
    "dof_tilt_forward_motor": np.array([0.0, -1.0, 0.0]),
}


def _assert_proper_rotation(rotation: np.ndarray) -> None:
    np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-9)
    assert np.linalg.det(rotation) > 0.0
    np.testing.assert_allclose(np.linalg.det(rotation), 1.0, atol=1e-9)


def _wrapper_pairs():
    """(rad_fn, deg_fn) for one-line deg wrappers."""
    arm = ArmKinematics(ArmSide.RIGHT)
    head = HeadKinematics()
    fk_legacy = FK("right")
    ik_legacy = IK("right")

    q_deg = [70.0, 20.0, 10.0, 40.0, -20.0, 0.0]
    q_rad = np.deg2rad(q_deg)
    target = arm.forward(q_rad)
    xyz, rpy_rad = pose_to_xyz_rpy(target)
    rpy_deg = np.rad2deg(rpy_rad)

    return [
        (lambda: fk("right", q_rad), lambda: fk_deg("right", q_deg)),
        (
            lambda: ik("right", xyz=list(target.translation), restarts=20),
            lambda: ik_deg("right", xyz=list(target.translation), restarts=20),
        ),
        (lambda: arm.forward(q_rad), lambda: arm.forward_deg(q_deg)),
        (
            lambda: arm.inverse(xyz=list(target.translation), restarts=20),
            lambda: arm.inverse_deg(xyz=list(target.translation), restarts=20),
        ),
        (
            lambda: head.camera_pose(np.deg2rad(10.0), np.deg2rad(-5.0)),
            lambda: head.camera_pose_deg(10.0, -5.0),
        ),
        (
            lambda: camera_pose(np.deg2rad(20.0), 0.0),
            lambda: camera_pose_deg(20.0, 0.0),
        ),
        (lambda: fk_legacy.pose(q_rad), lambda: fk_legacy.pose_deg(q_deg)),
        (
            lambda: ik_legacy.solve(xyz=list(target.translation), max_steps=200),
            lambda: ik_legacy.solve_deg(xyz=list(target.translation), max_steps=200),
        ),
        (
            lambda: pose_from_xyz_rpy(xyz, rpy_rad),
            lambda: pose_from_xyz_rpy_deg(xyz, rpy_deg),
        ),
        (
            lambda: pose_to_xyz_rpy(target),
            lambda: pose_to_xyz_rpy_deg(target),
        ),
    ]


@pytest.mark.parametrize("rad_call,deg_call", [(p[0], p[1]) for p in _wrapper_pairs()])
def test_deg_wrapper_matches_rad_conversion(rad_call, deg_call):
    rad_result = rad_call()
    deg_result = deg_call()

    if isinstance(rad_result, tuple) and isinstance(deg_result, tuple):
        rad_a, rad_b = rad_result
        deg_a, deg_b = deg_result
        np.testing.assert_allclose(rad_a, deg_a, atol=1e-9)
        np.testing.assert_allclose(rad_b, np.deg2rad(deg_b), atol=1e-9)
        np.testing.assert_allclose(np.rad2deg(rad_b), deg_b, atol=1e-9)
        return

    if hasattr(rad_result, "translation"):
        np.testing.assert_allclose(
            rad_result.translation, deg_result.translation, atol=1e-9
        )
        np.testing.assert_allclose(rad_result.rotation, deg_result.rotation, atol=1e-9)
        return

    np.testing.assert_allclose(rad_result, np.deg2rad(deg_result), atol=1e-9)
    np.testing.assert_allclose(np.rad2deg(rad_result), deg_result, atol=1e-9)


def test_deg_wrappers_are_one_line_delegates():
    import pib_sdk.kinematics as kin

    deg_names = (
        "fk_deg",
        "ik_deg",
        "camera_pose_deg",
        "pose_from_xyz_rpy_deg",
        "pose_to_xyz_rpy_deg",
    )
    for name in deg_names:
        fn = getattr(kin, name)
        source = inspect.getsource(fn)
        return_lines = [
            line.strip()
            for line in source.splitlines()
            if line.strip().startswith("return ")
        ]
        assert (
            len(return_lines) == 1
        ), f"{name} should delegate in one return, got: {return_lines}"


def test_get_hand_position_xyz_deg_matches_rad_path():
    from pib_sdk.kinematics import get_hand_position_xyz

    class FakeTelemetry:
        def get_positions_deg(self, names):
            return {n: 0.0 for n in names}

    fake = FakeTelemetry()
    assert get_hand_position_xyz_deg("right", telemetry=fake) == get_hand_position_xyz(
        "right", telemetry=fake
    )


@pytest.mark.parametrize("side", [ArmSide.LEFT, ArmSide.RIGHT])
def test_zero_pose_palm_positions(side):
    pose = fk(side, ZERO_Q)
    np.testing.assert_allclose(pose.translation, ZERO_PALM_MM[side], atol=0.5)


def test_zero_pose_head_tip():
    np.testing.assert_allclose(camera_pose().translation, ZERO_HEAD_MM, atol=0.5)


@pytest.mark.parametrize("side", [ArmSide.LEFT, ArmSide.RIGHT])
def test_palm_rotation_is_proper_orthonormal(side):
    _assert_proper_rotation(fk(side, ZERO_Q).rotation)


def test_head_rotation_is_proper_orthonormal():
    _assert_proper_rotation(camera_pose().rotation)


def test_zero_pose_hands_hang_beside_the_hips():
    """At native zero both arms hang down along the body, elbows straight.

    In REP-103 base_footprint (z=0 at zero-pose fingertip floor), the palms sit
    beside the hips at z ~ 192 mm, on the mid-frontal plane (x ~ 0) and symmetric
    in Y (+Y left, -Y right).
    """
    for side, sign in ((ArmSide.LEFT, 1.0), (ArmSide.RIGHT, -1.0)):
        x, y, z = fk(side, ZERO_Q).translation
        assert 170.0 < z < 215.0, f"{side}: palm at z={z:.0f} mm, expected ~192 mm"
        assert 200.0 < sign * y < 250.0, f"{side}: palm only {abs(y):.0f} mm off centre"
        assert abs(x) < 2.0, f"{side}: palm {x:.1f} mm forward/behind the mid plane"


def test_left_palm_on_positive_y_right_on_negative_y():
    left_y = fk(ArmSide.LEFT, ZERO_Q).translation[1]
    right_y = fk(ArmSide.RIGHT, ZERO_Q).translation[1]
    assert left_y > 0.0
    assert right_y < 0.0


def test_head_tip_regression():
    np.testing.assert_allclose(
        camera_pose().translation, ZERO_HEAD_MM, atol=0.5
    )


def test_head_tilt_axis_is_lateral_and_pan_turns_about_vertical():
    """The head shaft frame must keep +Z up at neutral and tilt about the lateral (Y) axis."""
    at_zero = camera_pose()
    np.testing.assert_allclose(
        at_zero.rotation @ np.array([0.0, 0.0, 1.0]), [0.0, 0.0, 1.0], atol=1e-4
    )

    tilted = camera_pose(tilt_deg=45.0)
    # A positive tilt rotates the shaft's +Z about -Y (REP-103), so X tilts
    # backward (-X) while Y stays put: the rotation axis is lateral.
    shaft_direction = tilted.rotation @ np.array([0.0, 0.0, 1.0])
    assert shaft_direction[0] == pytest.approx(-np.sin(np.pi / 4), abs=1e-5)
    assert shaft_direction[1] == pytest.approx(0.0, abs=1e-5)
    assert shaft_direction[2] == pytest.approx(np.cos(np.pi / 4), abs=1e-5)

    panned = camera_pose(pan_deg=90.0)
    # Pan only rotates about the vertical: the tip stays at the same height.
    assert panned.translation[2] == pytest.approx(at_zero.translation[2], abs=1e-6)


def test_bundled_axes_match_the_expected_native_directions():
    """Every driven chain joint must rotate about the axis the export declares.

    The effective axis is read from the joint's Jacobian column at neutral, so this
    catches a name/order mix-up in the chain definitions as well as a wrong axis in
    the bundled URDF. The raw ``<axis>`` tags are local, pre-rotated vectors and
    cannot be compared in the base frame directly.
    """
    axes = _effective_axes()
    assert set(axes) == set(EFFECTIVE_AXES)
    for joint_name, expected in EFFECTIVE_AXES.items():
        np.testing.assert_allclose(
            axes[joint_name],
            expected,
            atol=1e-4,
            err_msg=f"{joint_name}: effective axis {axes[joint_name]} != {expected}",
        )


def test_bundled_limits_match_the_native_export():
    """The chain joint limits in the model are the export's own mechanical stops."""
    root = ElementTree.parse(BUNDLED_URDF).getroot()
    urdf_limits = {}
    for joint in root.findall("joint"):
        limit = joint.find("limit")
        if limit is None:
            continue
        urdf_limits[joint.get("name")] = (
            np.rad2deg(float(limit.get("lower"))),
            np.rad2deg(float(limit.get("upper"))),
        )

    for definition in (LEFT_ARM, RIGHT_ARM, HEAD):
        lower_deg, upper_deg = get_chain_model(definition).joint_limits_deg
        for joint_name, low, high in zip(
            definition.urdf_joint_names, lower_deg, upper_deg, strict=True
        ):
            expected_low, expected_high = NATIVE_LIMITS_DEG[joint_name]
            assert urdf_limits[joint_name] == pytest.approx(
                (expected_low, expected_high), abs=0.01
            )
            assert low == pytest.approx(expected_low, abs=0.01)
            assert high == pytest.approx(expected_high, abs=0.01)


def _effective_axes() -> dict[str, np.ndarray]:
    import pinocchio as pin

    axes: dict[str, np.ndarray] = {}
    for definition in (LEFT_ARM, RIGHT_ARM, HEAD):
        chain = get_chain_model(definition)
        model = chain.model
        data = model.createData()
        q = pin.neutral(model)
        pin.forwardKinematics(model, data, q)
        pin.computeJointJacobians(model, data, q)
        for joint_name in definition.urdf_joint_names:
            joint_id = model.getJointId(joint_name)
            jacobian = pin.getJointJacobian(model, data, joint_id, pin.LOCAL_WORLD_ALIGNED)
            column = model.idx_vs[joint_id]
            angular = jacobian[3:6, column]
            axes[joint_name] = angular / np.linalg.norm(angular)
    return axes
