"""Verify the SDK chains against an independent FK walk of the bundled native URDF.

Forward kinematics from ``pib_sdk.kinematics`` must agree with a plain-numpy walk of
the same bundled ``pib_model.urdf`` (the native ``pib_5s`` export): the test parses the
URDF itself, follows ``root`` -> tip, and compares the tip pose for the native zero,
the named postures and a sample pose. Nothing outside the package is read, so the check
runs unchanged wherever the SDK is installed.
"""

from __future__ import annotations

import pathlib
import xml.etree.ElementTree as ElementTree

import numpy as np
import pytest

from pib_sdk.kinematics import fk_deg
from pib_sdk.robot_model import (
    BASE_FRAME_ALIGNMENT,
    HEAD,
    LEFT_ARM,
    RIGHT_ARM,
)

BUNDLED_URDF = (
    pathlib.Path(__file__).resolve().parents[1] / "src" / "pib_sdk" / "data" / "pib_model.urdf"
)

TOLERANCE_MM = 0.5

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

SAMPLE_DEG = (30.0, 45.0, -20.0, 40.0, 15.0, 5.0)

POSES_DEG = {
    "zero": (0.0,) * 6,
    "observe_right": RIGHT_ARM.named_configurations_deg["observe"],
    "rest_right": RIGHT_ARM.named_configurations_deg["rest"],
    "observe_left": LEFT_ARM.named_configurations_deg["observe"],
    "rest_left": LEFT_ARM.named_configurations_deg["rest"],
    "sample_right": SAMPLE_DEG,
    # Mirroring is not a joint-space negation on this model (both shoulders bend the same
    # way), so the left sample keeps the same joint values and only its tip differs.
    "sample_left": SAMPLE_DEG,
}

ARM_CASES = [
    ("right", RIGHT_ARM, "zero"),
    ("right", RIGHT_ARM, "observe_right"),
    ("right", RIGHT_ARM, "rest_right"),
    ("right", RIGHT_ARM, "sample_right"),
    ("left", LEFT_ARM, "zero"),
    ("left", LEFT_ARM, "observe_left"),
    ("left", LEFT_ARM, "rest_left"),
    ("left", LEFT_ARM, "sample_left"),
]

HEAD_POSES_DEG = {
    "zero": (0.0, 0.0),
    "pan": (45.0, 0.0),
    "tilt": (0.0, -30.0),
    "both": (-60.0, 20.0),
}


def _rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rotation_z = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    rotation_y = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rotation_x = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    return rotation_z @ rotation_y @ rotation_x


def _axis_angle_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    skew = np.array(
        [
            [0.0, -axis[2], axis[1]],
            [axis[2], 0.0, -axis[0]],
            [-axis[1], axis[0], 0.0],
        ]
    )
    return np.eye(3) + np.sin(angle) * skew + (1.0 - np.cos(angle)) * (skew @ skew)


def _homogeneous(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


class NativeUrdfKinematics:
    """Minimal FK over the bundled native export, from ``root`` to a tip link."""

    def __init__(self, urdf_path: pathlib.Path) -> None:
        self._joint_by_child: dict[str, dict] = {}
        self._link_rpy: dict[str, tuple[float, float, float]] = {}
        root = ElementTree.parse(urdf_path).getroot()
        self.link_names = [link.get("name") for link in root.findall("link")]
        self.joint_names = []
        self.limits_deg: dict[str, tuple[float, float]] = {}
        for joint in root.findall("joint"):
            self.joint_names.append(joint.get("name"))
            origin = joint.find("origin")
            xyz = [float(v) for v in (origin.get("xyz") or "0 0 0").split()]
            rpy = [float(v) for v in (origin.get("rpy") or "0 0 0").split()]
            axis_element = joint.find("axis")
            axis = (
                [float(v) for v in axis_element.get("xyz").split()]
                if axis_element is not None
                else [0.0, 0.0, 1.0]
            )
            limit = joint.find("limit")
            if limit is not None and limit.get("lower") is not None:
                self.limits_deg[joint.get("name")] = (
                    float(np.rad2deg(float(limit.get("lower")))),
                    float(np.rad2deg(float(limit.get("upper")))),
                )
            self._joint_by_child[joint.find("child").get("link")] = {
                "name": joint.get("name"),
                "type": joint.get("type"),
                "parent": joint.find("parent").get("link"),
                "origin": _homogeneous(_rpy_to_matrix(*rpy), np.array(xyz)),
                "axis": np.array(axis),
            }

    def _chain_to(self, tip_link: str, root_link: str = "root") -> list[dict]:
        chain, link = [], tip_link
        while link != root_link:
            joint = self._joint_by_child[link]
            chain.append(joint)
            link = joint["parent"]
        return list(reversed(chain))

    def tip_pose(self, tip_link: str, joint_names: tuple[str, ...], q_deg) -> np.ndarray:
        """Homogeneous SDK-base-frame -> tip transform in metres for the given angles."""
        angles_rad = dict(zip(joint_names, np.deg2rad(q_deg), strict=True))
        transform = np.eye(4)
        for joint in self._chain_to(tip_link):
            transform = transform @ joint["origin"]
            if joint["type"] in ("revolute", "continuous"):
                angle = angles_rad.get(joint["name"], 0.0)
                transform = transform @ _homogeneous(
                    _axis_angle_matrix(joint["axis"], angle), np.zeros(3)
                )
        return BASE_FRAME_ALIGNMENT.homogeneous @ transform

    def tip_translation_mm(self, tip_link: str, joint_names, q_deg) -> np.ndarray:
        return self.tip_pose(tip_link, joint_names, q_deg)[:3, 3] * 1000.0


@pytest.fixture(scope="module")
def native_reference() -> NativeUrdfKinematics:
    return NativeUrdfKinematics(BUNDLED_URDF)


def test_reference_reads_the_native_export(native_reference):
    """Guard the fixture itself: the bundled model is the 45-link / 44-joint export."""
    assert len(native_reference.link_names) == 45
    assert len(native_reference.joint_names) == 44
    assert all(name.startswith("dof_") for name in native_reference.joint_names)


@pytest.mark.parametrize(
    ("side", "definition", "pose_name"),
    ARM_CASES,
    ids=[f"{side}-{pose}" for side, _, pose in ARM_CASES],
)
def test_sdk_fk_matches_native_urdf(
    side: str, definition, pose_name: str, native_reference
) -> None:
    q_deg = POSES_DEG[pose_name]
    sdk_pose = fk_deg(side, list(q_deg))
    reference_pose = native_reference.tip_pose(
        definition.tip_frame, definition.urdf_joint_names, q_deg
    )

    delta = float(np.linalg.norm(sdk_pose.translation - reference_pose[:3, 3] * 1000.0))
    assert delta < TOLERANCE_MM, (
        f"{side} {pose_name}: SDK vs native URDF FK differ by {delta:.3f} mm "
        f"(sdk={sdk_pose.translation}, reference={reference_pose[:3, 3] * 1000.0})"
    )
    np.testing.assert_allclose(sdk_pose.rotation, reference_pose[:3, :3], atol=1e-9)


@pytest.mark.parametrize("pose_name", sorted(HEAD_POSES_DEG))
def test_sdk_head_fk_matches_native_urdf(pose_name: str, native_reference) -> None:
    from pib_sdk.kinematics import camera_pose_deg

    q_deg = HEAD_POSES_DEG[pose_name]
    sdk_pose = camera_pose_deg(*q_deg)
    reference_pose = native_reference.tip_pose(
        HEAD.tip_frame, HEAD.urdf_joint_names, q_deg
    )
    np.testing.assert_allclose(
        sdk_pose.translation, reference_pose[:3, 3] * 1000.0, atol=TOLERANCE_MM
    )
    np.testing.assert_allclose(sdk_pose.rotation, reference_pose[:3, :3], atol=1e-9)


@pytest.mark.parametrize("definition", [RIGHT_ARM, LEFT_ARM, HEAD], ids=lambda d: d.name)
def test_named_configurations_are_inside_native_limits(definition) -> None:
    """Every named posture is a command the native mechanics allow."""
    limits = NATIVE_LIMITS_DEG
    for name, q_deg in definition.named_configurations_deg.items():
        for joint_name, angle in zip(definition.urdf_joint_names, q_deg, strict=True):
            low, high = limits[joint_name]
            assert low <= angle <= high, (
                f"{definition.name}:{name} puts {joint_name} at {angle} deg, "
                f"outside the native range [{low}, {high}]"
            )


@pytest.mark.parametrize("definition", [RIGHT_ARM, LEFT_ARM, HEAD], ids=lambda d: d.name)
def test_chain_limits_match_the_native_urdf(definition, native_reference) -> None:
    from pib_sdk.robot_model import get_chain_model

    lower_deg, upper_deg = get_chain_model(definition).joint_limits_deg
    for joint_name, low, high in zip(
        definition.urdf_joint_names, lower_deg, upper_deg, strict=True
    ):
        expected = native_reference.limits_deg[joint_name]
        assert (low, high) == pytest.approx(expected, abs=0.01)


@pytest.mark.parametrize("definition", [RIGHT_ARM, LEFT_ARM, HEAD], ids=lambda d: d.name)
def test_chain_joint_order_follows_the_native_tree(definition, native_reference) -> None:
    """Chain order must be the URDF's own root-to-tip order, not a rewritten one."""
    walk = [
        joint["name"] for joint in native_reference._chain_to(definition.tip_frame)
        if joint["type"] != "fixed"
    ]
    assert tuple(walk) == definition.urdf_joint_names
