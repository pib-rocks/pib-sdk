"""Kinematic models of the pib robot, built with Pinocchio from the native URDF export.

Pinocchio (https://github.com/stack-of-tasks/pinocchio) is the kinematics
backend; it replaces the unmaintained Robotics Toolbox. The robot geometry
comes from pib's native ``pib_5s`` export, which ships with the package as
``data/pib_model.urdf`` -- there are no hand-maintained Denavit-Hartenberg tables
any more.

The full-body URDF (45 links, 44 revolute joints) is loaded once and then
*reduced* to the kinematic chain of interest -- an arm or the head -- by locking
every other joint at zero. Each chain is described by a
:class:`ChainDefinition` that names its URDF joints (base to tip), the pib motor
driving each joint, and the URDF frame used as the chain's tip (end-effector).

Only the 26 driven joints are named in the API; the 18 finger followers stay in
the model but belong to no chain, so they are locked at zero like every other
joint outside the chain. Every joint is named ``dof_*`` in the export.

Zero pose
---------
Native zero is arms down, elbows straight, palms inward and fingers open. The
shoulders bend from 0 to 180 degrees, the elbows from 0 to 135 degrees, the
wrists travel +-30 degrees, the finger joints 0 to 90 degrees, the head pan
+-90 degrees and the head tilt +-45 degrees; the loaded model carries those
limits, so IK solutions are always inside them.

Units and frames
----------------
URDF lengths are metres, but the public pib-sdk API keeps the previous SDK's
conventions: **millimetres** for positions and **radians** for joint angles.
Loaded models are therefore scaled once from metres to millimetres; angles are
converted at the API boundary in :mod:`pib_sdk.kinematics`.

The export's root frame is already REP-103 (``+X`` forward, ``+Y`` the robot's
left, ``+Z`` up). The published base frame of this SDK is that same REP-103
``base_footprint`` frame: ``+X`` forward, ``+Y`` left, ``+Z`` up, shifted down
by :data:`BASE_HEIGHT_M` (0.6524 m) so ``z = 0`` sits on the zero-pose
fingertip floor, matching ``@pib/robot-view``.

Using a different URDF
----------------------
Point the loader at another file with :func:`set_urdf_path` or the
``PIB_URDF_PATH`` environment variable, or pass ``urdf_path`` directly to
:func:`build_chain_model`.
"""

from __future__ import annotations

import os
from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path

import numpy as np
import pinocchio as pin

# URDFs express lengths in metres; the public API works in millimetres.
MILLIMETRES_PER_METRE = 1000.0

# Root height above the zero-pose fingertip floor (d55_finger_tip at -0.6524 m
# in both pib5advanced and pib5edu), matching @pib/robot-view alignModelToBaseFrame.
BASE_HEIGHT_M = 0.6524

_URDF_PATH_ENVIRONMENT_VARIABLE = "PIB_URDF_PATH"

# pib's native export, bundled with the package.
DEFAULT_URDF_PATH = Path(__file__).resolve().parent / "data" / "pib_model.urdf"

# Aligns the export's REP-103 root frame (at shoulder height) to the REP-103
# base_footprint ground frame (+X forward, +Y left, +Z up, z = 0 at fingertip floor).
BASE_FRAME_ALIGNMENT = pin.SE3(np.eye(3), np.array([0.0, 0.0, BASE_HEIGHT_M]))

# Link of the export whose origin is the published base frame origin.
BASE_FRAME_LINK = "root"


class ArmSide(str, Enum):
    """Identifies which of pib's two arms a model or query refers to."""

    RIGHT = "right"
    LEFT = "left"


@dataclass(frozen=True)
class ChainDefinition:
    """Description of one kinematic chain of the robot.

    Attributes
    ----------
    name:
        Human-readable chain name (``"right_arm"``, ``"head"`` ...).
    urdf_joint_names:
        The chain's actuated joints as named in the URDF, ordered base to tip.
    motor_names:
        The pib motor driving each joint, in the same order. These are the
        names understood by :class:`pib_sdk.control.Write`; they differ from
        the URDF names for a few joints (see the mapping in the README).
    tip_frame:
        Name of the URDF link/frame used as the chain's end-effector.
    named_configurations_deg:
        Handy joint configurations in degrees, keyed by name.
    """

    name: str
    urdf_joint_names: tuple[str, ...]
    motor_names: tuple[str, ...]
    tip_frame: str
    named_configurations_deg: Mapping[str, tuple[float, ...]] = field(
        default_factory=dict
    )

    def __post_init__(self) -> None:
        if len(self.motor_names) != len(self.urdf_joint_names):
            raise ValueError(
                f"{self.name}: motor_names ({len(self.motor_names)}) and "
                f"urdf_joint_names ({len(self.urdf_joint_names)}) must have the same length"
            )
        for config_name, angles_deg in self.named_configurations_deg.items():
            if len(angles_deg) != len(self.urdf_joint_names):
                raise ValueError(
                    f"{self.name}: configuration {config_name!r} has {len(angles_deg)} "
                    f"values, expected {len(self.urdf_joint_names)}"
                )


@dataclass(frozen=True)
class ChainModel:
    """A ready-to-use Pinocchio model of one chain, in millimetres."""

    definition: ChainDefinition
    model: pin.Model
    tip_frame_id: int

    @property
    def degrees_of_freedom(self) -> int:
        return self.model.nq

    @property
    def joint_names(self) -> tuple[str, ...]:
        """URDF joint names, base to tip (also the joint-vector order)."""
        return self.definition.urdf_joint_names

    @property
    def motor_names(self) -> tuple[str, ...]:
        """pib motor names in joint-vector order, ready for ``Write.move``."""
        return self.definition.motor_names

    @property
    def joint_lower_limits(self) -> np.ndarray:
        """Lower joint limits in radians, in joint-vector order."""
        return self.model.lowerPositionLimit.copy()

    @property
    def joint_upper_limits(self) -> np.ndarray:
        """Upper joint limits in radians, in joint-vector order."""
        return self.model.upperPositionLimit.copy()

    @property
    def joint_limits_deg(self) -> tuple[np.ndarray, np.ndarray]:
        """Joint limits as a ``(lower_deg, upper_deg)`` pair of arrays."""
        return np.rad2deg(self.joint_lower_limits), np.rad2deg(self.joint_upper_limits)

    def named_configuration_deg(self, name: str) -> np.ndarray:
        """Return the named joint configuration in degrees."""
        try:
            return np.asarray(
                self.definition.named_configurations_deg[name], dtype=float
            )
        except KeyError:
            available = ", ".join(sorted(self.definition.named_configurations_deg))
            raise KeyError(
                f"{self.definition.name} has no configuration {name!r}; "
                f"available: {available or '(none)'}"
            ) from None

    def create_data(self) -> pin.Data:
        """Return a fresh :class:`pinocchio.Data` buffer for this model.

        Each caller should own its own ``Data`` because kinematics routines
        write results into it; the underlying ``Model`` is safe to share.
        """
        return self.model.createData()


# --------------------------------------------------------------------------- #
# Chain definitions                                                            #
# --------------------------------------------------------------------------- #
# The export's zero pose is the robot's native zero: arms down along the body,
# elbows straight, forearms neutral, wrists centred. Shoulder and elbow angles
# therefore grow away from zero only, while the wrist and the head travel to
# both sides. Named postures below stay inside those native limits.
RIGHT_ARM = ChainDefinition(
    name="right_arm",
    urdf_joint_names=(
        "dof_shoulder_vertical_right",
        "dof_shoulder_horizontal_right",
        "dof_upper_arm_right_rotation",
        "dof_elbow_right",
        "dof_lower_arm_right_rotation",
        "dof_wrist_right",
    ),
    motor_names=(
        "shoulder_vertical_right",
        "shoulder_horizontal_right",
        "upper_arm_right_rotation",
        "elbow_right",
        "lower_arm_right_rotation",
        "wrist_right",
    ),
    tip_frame="d01_r_palm_right",
    named_configurations_deg={
        "zero": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        "observe": (70.0, 10.0, 0.0, 60.0, 0.0, 0.0),
        "rest": (8.0, 0.0, 0.0, 12.0, 0.0, 0.0),
    },
)

LEFT_ARM = ChainDefinition(
    name="left_arm",
    urdf_joint_names=(
        "dof_shoulder_vertical_left",
        "dof_shoulder_horizontal_left",
        "dof_upper_arm_left_rotation",
        "dof_elbow_left",
        "dof_lower_arm_left_rotation",
        "dof_wrist_left",
    ),
    motor_names=(
        "shoulder_vertical_left",
        "shoulder_horizontal_left",
        "upper_arm_left_rotation",
        "elbow_left",
        "lower_arm_left_rotation",
        "wrist_left",
    ),
    tip_frame="d01_l_palm_left",
    named_configurations_deg={
        "zero": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        "observe": (70.0, 10.0, 0.0, 60.0, 0.0, 0.0),
        "rest": (8.0, 0.0, 0.0, 12.0, 0.0, 0.0),
    },
)

# The head chain ends at the tilt motor's output shaft. The export has no camera
# link (the camera is not part of the native kinematic tree), so the head pose and
# the legacy camera helpers both report this shaft frame.
HEAD = ChainDefinition(
    name="head",
    urdf_joint_names=("dof_turn_head_motor", "dof_tilt_forward_motor"),
    motor_names=("turn_head_motor", "tilt_forward_motor"),
    tip_frame="a81_motor_shaft",
    named_configurations_deg={"zero": (0.0, 0.0)},
)

_ARM_DEFINITIONS: dict[ArmSide, ChainDefinition] = {
    ArmSide.RIGHT: RIGHT_ARM,
    ArmSide.LEFT: LEFT_ARM,
}

_FULL_MODEL_CACHE: dict[Path, pin.Model] = {}
_CHAIN_MODEL_CACHE: dict[tuple[str, Path], ChainModel] = {}


# --------------------------------------------------------------------------- #
# URDF loading                                                                 #
# --------------------------------------------------------------------------- #
def set_urdf_path(urdf_path: str | Path) -> None:
    """Point the loader at ``urdf_path`` and clear any cached models."""
    os.environ[_URDF_PATH_ENVIRONMENT_VARIABLE] = str(urdf_path)
    _FULL_MODEL_CACHE.clear()
    _CHAIN_MODEL_CACHE.clear()


def _resolve_urdf_path(urdf_path: str | Path | None) -> Path:
    if urdf_path is not None:
        return Path(urdf_path).resolve()
    return Path(
        os.environ.get(_URDF_PATH_ENVIRONMENT_VARIABLE, DEFAULT_URDF_PATH)
    ).resolve()


def _build_model_from_urdf_path(path: Path) -> pin.Model:
    """Load the model from ``path``; the export's joint axes are used unchanged."""
    return pin.buildModelFromUrdf(str(path))


def _apply_base_frame_alignment(model: pin.Model) -> None:
    """Turn the export's REP-103 root frame into the SDK's published base frame once.

    Only the joints and frames attached directly to the universe frame carry the
    root placement, so rotating those is equivalent to prepending
    :data:`BASE_FRAME_ALIGNMENT` to the whole tree. A URDF without the expected
    root link is loaded as-is.
    """
    if not model.existFrame(BASE_FRAME_LINK):
        return
    root_joint_ids = {
        joint_id for joint_id in range(1, model.njoints) if model.parents[joint_id] == 0
    }
    for joint_id in root_joint_ids:
        model.jointPlacements[joint_id] = (
            BASE_FRAME_ALIGNMENT * model.jointPlacements[joint_id]
        )
    for index, frame in enumerate(model.frames):
        if frame.parentJoint == 0:
            model.frames[index] = frame.__class__(
                frame.name,
                frame.parentJoint,
                frame.parentFrame,
                BASE_FRAME_ALIGNMENT * frame.placement,
                frame.type,
                frame.inertia,
            )


def _load_full_model(path: Path) -> pin.Model:
    """Load (and cache) the complete robot model from the URDF at ``path``."""
    if path not in _FULL_MODEL_CACHE:
        if not path.is_file():
            raise FileNotFoundError(
                f"URDF not found at {path}. The package ships pib's URDF at "
                f"{DEFAULT_URDF_PATH}; use set_urdf_path(...) or the "
                f"{_URDF_PATH_ENVIRONMENT_VARIABLE} environment variable to point at another file."
            )
        model = _build_model_from_urdf_path(path)
        _apply_base_frame_alignment(model)
        _FULL_MODEL_CACHE[path] = model
    return _FULL_MODEL_CACHE[path]


def _scale_model_lengths(model: pin.Model, scale: float) -> None:
    """Scale every fixed placement translation in ``model`` (metres -> millimetres).

    All of pib's joints are revolute, so they contribute pure rotations; scaling
    the joint and frame placement translations therefore scales every
    forward-kinematics position by ``scale`` while leaving orientations exact.
    """
    if scale == 1.0:
        return
    for index in range(len(model.jointPlacements)):
        placement = model.jointPlacements[index]
        model.jointPlacements[index] = pin.SE3(
            placement.rotation, placement.translation * scale
        )
    for frame in model.frames:
        frame.placement.translation *= scale


def build_chain_model(
    definition: ChainDefinition, urdf_path: str | Path | None = None
) -> ChainModel:
    """Load ``definition``'s chain from the URDF and reduce it to those joints.

    The returned model exposes exactly the chain's actuated degrees of freedom;
    every other joint of the robot is locked at zero. Raises ``ValueError``
    with the available names when the URDF does not match the definition.
    """
    path = _resolve_urdf_path(urdf_path)
    full_model = _load_full_model(path)

    missing = [
        name
        for name in definition.urdf_joint_names
        if not full_model.existJointName(name)
    ]
    if missing:
        available = sorted(name for name in full_model.names if name != "universe")
        raise ValueError(
            f"URDF at {path} does not define these joints for {definition.name}: {missing}. "
            f"Available joints: {available}"
        )

    chain_joint_ids = {
        full_model.getJointId(name) for name in definition.urdf_joint_names
    }
    joints_to_lock = [
        joint_id
        for joint_id in range(1, full_model.njoints)  # joint 0 is the universe joint
        if joint_id not in chain_joint_ids
    ]
    model = pin.buildReducedModel(full_model, joints_to_lock, pin.neutral(full_model))
    model.name = definition.name

    reduced_joint_names = tuple(model.names[1:])
    if reduced_joint_names != definition.urdf_joint_names:
        raise ValueError(
            f"URDF joint order for {definition.name} is {reduced_joint_names}, but the "
            f"definition expects {definition.urdf_joint_names}. List the joints base to "
            f"tip as they appear in the URDF's kinematic tree."
        )
    if model.nq != len(definition.urdf_joint_names):
        raise ValueError(
            f"{definition.name}: expected {len(definition.urdf_joint_names)} degrees of "
            f"freedom but the reduced model has {model.nq}; every chain joint must be a "
            f"single-axis revolute joint."
        )

    _scale_model_lengths(model, MILLIMETRES_PER_METRE)

    if not model.existFrame(definition.tip_frame):
        available_frames = sorted(frame.name for frame in model.frames)
        raise ValueError(
            f"Tip frame {definition.tip_frame!r} was not found in the URDF for "
            f"{definition.name}. Available frames: {available_frames}"
        )
    tip_frame_id = model.getFrameId(definition.tip_frame)
    return ChainModel(definition=definition, model=model, tip_frame_id=tip_frame_id)


# --------------------------------------------------------------------------- #
# Cached accessors                                                             #
# --------------------------------------------------------------------------- #
def get_chain_model(definition: ChainDefinition) -> ChainModel:
    """Return the (cached) :class:`ChainModel` for ``definition``."""
    cache_key = (definition.name, _resolve_urdf_path(None))
    if cache_key not in _CHAIN_MODEL_CACHE:
        _CHAIN_MODEL_CACHE[cache_key] = build_chain_model(definition)
    return _CHAIN_MODEL_CACHE[cache_key]


def coerce_arm_side(side: ArmSide | str) -> ArmSide:
    """Return an :class:`ArmSide` for ``side`` given as an enum or a string."""
    if isinstance(side, ArmSide):
        return side
    try:
        return ArmSide(str(side).lower())
    except ValueError as error:
        valid = ", ".join(member.value for member in ArmSide)
        raise ValueError(
            f"Unknown arm side {side!r}; expected one of: {valid}"
        ) from error


def get_arm_model(side: ArmSide | str) -> ChainModel:
    """Return the (cached) :class:`ChainModel` for the requested arm."""
    return get_chain_model(_ARM_DEFINITIONS[coerce_arm_side(side)])


def _chain_joint_axes(chain: ChainModel) -> list[tuple[str, np.ndarray, np.ndarray]]:
    """Return ``(joint name, unit axis, origin)`` per joint of ``chain`` at q = 0.

    The axis is the angular part of the joint's own Jacobian column, i.e. the direction the
    joint really rotates about - not the raw ``<axis>`` element, which the export twists
    through the joint's ``origin`` rpy. The origin is one point on that axis; its position
    along the axis is arbitrary in the URDF, so compare axes as lines, never origins.
    """
    model = chain.model
    data = model.createData()
    neutral = pin.neutral(model)
    pin.forwardKinematics(model, data, neutral)
    pin.updateFramePlacements(model, data)
    pin.computeJointJacobians(model, data, neutral)
    result = []
    for name in chain.definition.urdf_joint_names:
        joint_id = model.getJointId(name)
        jacobian = pin.getJointJacobian(
            model, data, joint_id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
        )
        axis = np.asarray(jacobian[3:, int(model.joints[joint_id].idx_v)], dtype=float)
        result.append(
            (
                name,
                axis / np.linalg.norm(axis),
                np.asarray(data.oMi[joint_id].translation),
            )
        )
    return result


def get_head_model() -> ChainModel:
    """Return the (cached) :class:`ChainModel` for the head chain."""
    return get_chain_model(HEAD)


if __name__ == "__main__":
    for chain_definition in (RIGHT_ARM, LEFT_ARM, HEAD):
        chain = get_chain_model(chain_definition)
        lower_deg, upper_deg = chain.joint_limits_deg
        print(
            f"{chain.definition.name}: {chain.degrees_of_freedom} DOF "
            f"(tip {chain.definition.tip_frame})"
        )
        for joint, motor, low, high in zip(
            chain.joint_names, chain.motor_names, lower_deg, upper_deg
        ):
            print(f"  {joint:32s} -> motor {motor:28s} [{low:6.1f}, {high:6.1f}] deg")
