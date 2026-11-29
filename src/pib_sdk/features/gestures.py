"""Social gestures: look at, point to and greet a target; locate what the camera sees.

Every target is a position in **millimetres in pib's base frame** -- the same
frame as :func:`pib_sdk.kinematics.ik` and
:class:`~pib_sdk.features.drawing.DrawingSurface` (``+Z`` up, ``-Y`` forward,
``+X`` the robot's left; convert REP-103 input with
:func:`pib_sdk.kinematics.from_rep103`). Each gesture is solved on the SDK's
Pinocchio model of the bundled URDF (:mod:`pib_sdk.robot_model`), so link
lengths and joint directions come from the URDF, never from a separate
hand-maintained table, and every gesture follows URDF updates automatically.

Pipeline
--------
:func:`look_at`, :func:`point_to` and :func:`greet` return a :class:`Gesture`:
one or more joint-angle waypoints in degrees for named pib motors.
:meth:`Gesture.play` sends them through a :class:`pib_sdk.control.Write`
connection. Nothing moves until you call it, so a gesture can be inspected,
logged or tested offline first. :func:`locate_object` goes the other way: it
turns a point measured in the head camera's optical frame into the base frame,
ready to feed into the other three.

Example
-------
    from pib_sdk.control import Write
    from pib_sdk.features.gestures import greet, locate_object, look_at, point_to

    cup = locate_object([120.0, -40.0, 900.0], head_deg=(0.0, 0.0))  # camera mm -> base mm
    with Write(host="localhost") as writer:
        look_at(cup).play(writer)
        point_to(cup, side="right", style="bent_arm", hand="index_finger").play(writer)
        greet(cup, side="right", style="wave").play(writer)

No extra dependency is needed beyond pib_sdk's core install.
"""

from __future__ import annotations

import logging
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from enum import Enum

import numpy as np
import pinocchio as pin

from pib_sdk.control import Write
from pib_sdk.kinematics import HeadKinematics
from pib_sdk.robot_model import ArmSide, ChainModel, coerce_arm_side, get_arm_model, get_head_model

logger = logging.getLogger("pib.features.gestures")

# Write.move accepts motor angles in [-90, 90] degrees only.
_MOTOR_COMMAND_LIMIT_DEG = 90.0

# Keeps the head from tilting far enough to strain its cabling and electronics.
HEAD_TILT_LIMIT_DEG = 40.0

# Minimum distance (mm) between the gesture's pivot (shoulder for a straight arm or a
# wave, elbow for a bent arm or a handshake) and the target, so the moving arm can't
# touch the object or person it is gesturing at.
MIN_TARGET_DISTANCE_MM: dict[str, float] = {
    "straight_arm": 800.0,
    "bent_arm": 500.0,
    "wave": 500.0,
    "shake_hands": 500.0,
}

# Largest angle (deg) allowed between the aimed axis and the line to the target.
# Looking and pointing must be precise; a greeting only has to face the person.
_AIM_TOLERANCE_DEG = 2.0
_GREETING_TOLERANCE_DEG = 30.0
# Coarse grid step (deg) of the global search before local refinement.
_GRID_STEP_DEG = 10.0
_REFINE_MIN_STEP_DEG = 0.01

# Arm joint-vector indices (base-to-tip order of pib_sdk.robot_model.RIGHT_ARM/LEFT_ARM).
_SHOULDER_VERTICAL = 0
_SHOULDER_HORIZONTAL = 1
_UPPER_ARM_ROTATION = 2
_ELBOW = 3
# A bent arm keeps the upper arm low (preferring the chain's "rest" shoulders) and aims
# the forearm; shoulder_vertical may swing the upper arm forward when that is needed.
_BENT_ARM_JOINTS = (_SHOULDER_VERTICAL, _UPPER_ARM_ROTATION, _ELBOW)


class GestureError(ValueError):
    """The gesture cannot be performed for the requested target."""


class PointingStyle(str, Enum):
    """How :func:`point_to` aims the arm."""

    STRAIGHT_ARM = "straight_arm"  # straight elbow, aimed by the two shoulder joints
    BENT_ARM = "bent_arm"  # upper arm down, forearm aimed by upper-arm rotation and elbow


class GreetingStyle(str, Enum):
    """Which greeting :func:`greet` performs."""

    WAVE = "wave"  # upper arm raised toward the person, hand up, elbow swings
    SHAKE_HANDS = "shake_hands"  # forearm offered toward the person, elbow pumps


class HandShape(str, Enum):
    """Finger posture sent with an arm gesture."""

    INDEX_FINGER = "index_finger"
    OPEN_HAND = "open_hand"


# Finger motor angles (deg) in pib_sdk.control's hand order: index, middle, ring,
# pinky, thumb stretch, thumb opposition. -90 is open/stretched, +90 closed (the same
# convention as the open_*_hand / close_*_hand actions).
HAND_SHAPES_DEG: dict[HandShape, tuple[float, ...]] = {
    HandShape.INDEX_FINGER: (-90.0, 90.0, 90.0, 90.0, 90.0, 90.0),
    HandShape.OPEN_HAND: (-90.0, -90.0, -90.0, -90.0, 0.0, 0.0),
}

_HAND_MOTORS: dict[ArmSide, tuple[str, ...]] = {
    side: (
        f"index_{side.value}_stretch",
        f"middle_{side.value}_stretch",
        f"ring_{side.value}_stretch",
        f"pinky_{side.value}_stretch",
        f"thumb_{side.value}_stretch",
        f"thumb_{side.value}_opposition",
    )
    for side in ArmSide
}


@dataclass(frozen=True)
class Gesture:
    """Joint-angle waypoints (degrees) for named pib motors, ready to play.

    The first waypoint is the aimed pose; greetings append their swing
    waypoints after it.
    """

    name: str
    motor_names: tuple[str, ...]
    waypoints_deg: tuple[tuple[float, ...], ...]
    side: ArmSide | None = None

    def __post_init__(self) -> None:
        if not self.waypoints_deg:
            raise ValueError("A gesture needs at least one waypoint")
        for waypoint in self.waypoints_deg:
            if len(waypoint) != len(self.motor_names):
                raise ValueError(
                    f"Each waypoint needs {len(self.motor_names)} angles, got {len(waypoint)}"
                )

    def __len__(self) -> int:
        return len(self.waypoints_deg)

    @property
    def target_deg(self) -> dict[str, float]:
        """The aimed pose (first waypoint) as ``{motor_name: degrees}``."""
        return dict(zip(self.motor_names, self.waypoints_deg[0]))

    def play(
        self,
        writer: Write,
        *,
        hold_s: float = 0.6,
        stop: Callable[[], bool] | None = None,
    ) -> bool:
        """Send each waypoint to ``writer``, waiting ``hold_s`` seconds between them.

        Returns ``True`` only if every :meth:`~pib_sdk.control.Write.move` call
        reported success. ``stop() -> bool`` may cancel before any waypoint.
        """
        succeeded = True
        for index, angles_deg in enumerate(self.waypoints_deg):
            if stop is not None and stop():
                break
            if index:
                time.sleep(hold_s)
            arguments: list[str | float] = []
            for motor_name, angle_deg in zip(self.motor_names, angles_deg):
                arguments.extend((motor_name, float(angle_deg)))
            succeeded = bool(writer.move(*arguments)) and succeeded
        return succeeded


# --------------------------------------------------------------------------- #
# Head: look at a target, locate what the camera sees
# --------------------------------------------------------------------------- #
def look_at(
    target_mm: Sequence[float],
    *,
    tilt_limit_deg: float = HEAD_TILT_LIMIT_DEG,
) -> Gesture:
    """Pan and tilt the head so the camera's optical axis passes through ``target_mm``.

    Raises :class:`GestureError` when the target can't be centred within the
    head's joint limits (URDF limits, the ``[-90, 90]`` motor range, and
    ``+-tilt_limit_deg`` on the tilt joint).
    """
    target = _as_point(target_mm, "target_mm")
    chain = get_head_model()
    lower, upper = _joint_bounds_rad(chain)
    tilt_limit = np.deg2rad(abs(tilt_limit_deg))
    lower[1] = max(lower[1], -tilt_limit)
    upper[1] = min(upper[1], tilt_limit)
    tip_frame = chain.model.getFrameId(chain.definition.tip_frame)

    def aimed_axis(model: pin.Model, data: pin.Data) -> tuple[np.ndarray, np.ndarray]:
        camera = data.oMf[tip_frame]
        return camera.translation, camera.rotation[:, 2]

    angles_rad = _aim(chain, (0, 1), np.zeros(2), aimed_axis, target, lower, upper, "look_at")
    return Gesture(
        name="look_at",
        motor_names=tuple(chain.motor_names),
        waypoints_deg=(tuple(np.rad2deg(angles_rad)),),
    )


def locate_object(
    camera_xyz_mm: Sequence[float],
    *,
    head_deg: Sequence[float] | None = None,
    telemetry=None,
    telemetry_host: str = "localhost",
    telemetry_port: int = 9090,
) -> np.ndarray:
    """Base-frame position (mm) of a point measured in the head camera's optical frame.

    ``camera_xyz_mm`` uses the optical convention of
    :func:`pib_sdk.kinematics.camera_pose` (``+Z`` along the viewing direction).
    The head posture comes from ``head_deg=(pan, tilt)`` when given; otherwise
    ``turn_head_motor`` and ``tilt_forward_motor`` are read from ``telemetry``
    (or from a :class:`~pib_sdk.telemetry.Telemetry` client opened on
    ``telemetry_host``/``telemetry_port`` for this call). Telemetry reports the
    last *commanded* positions, as in
    :func:`pib_sdk.kinematics.get_hand_position_xyz`.
    """
    point = _as_point(camera_xyz_mm, "camera_xyz_mm")
    if head_deg is None:
        head_deg = _read_head_deg(telemetry, telemetry_host, telemetry_port)
    pan_deg, tilt_deg = (float(value) for value in head_deg)
    camera = HeadKinematics().camera_pose_deg(pan_deg, tilt_deg)
    return np.asarray(camera.act(point), dtype=float)


def _read_head_deg(telemetry, host: str, port: int) -> tuple[float, float]:
    motor_names = get_head_model().motor_names

    def read(source) -> tuple[float, float]:
        positions = source.get_positions_deg(list(motor_names))
        missing = [name for name in motor_names if name not in positions]
        if missing:
            raise KeyError(f"Missing motor position for {missing[0]!r}")
        return float(positions[motor_names[0]]), float(positions[motor_names[1]])

    if telemetry is None:
        from pib_sdk.telemetry import Telemetry

        with Telemetry(host=host, port=port) as owned:
            return read(owned)
    return read(telemetry)


# --------------------------------------------------------------------------- #
# Arms: point and greet
# --------------------------------------------------------------------------- #
def point_to(
    target_mm: Sequence[float],
    side: ArmSide | str = ArmSide.RIGHT,
    *,
    style: PointingStyle | str = PointingStyle.BENT_ARM,
    hand: HandShape | str = HandShape.OPEN_HAND,
    min_distance_mm: float | None = None,
) -> Gesture:
    """Point one arm at ``target_mm`` and shape its hand.

    ``straight_arm`` straightens the elbow and aims the whole arm with the two
    shoulder joints; ``bent_arm`` lowers the upper arm (the chain's ``rest``
    shoulder posture) and aims the forearm with upper-arm rotation and elbow.
    Raises :class:`GestureError` when the target is closer than
    ``min_distance_mm`` (default :data:`MIN_TARGET_DISTANCE_MM`) to the pivot,
    or can't be aimed at within joint limits.
    """
    resolved_side = coerce_arm_side(side)
    resolved_style = _coerce(PointingStyle, style, "style")
    resolved_hand = _coerce(HandShape, hand, "hand")
    target = _as_point(target_mm, "target_mm")
    chain = get_arm_model(resolved_side)

    if resolved_style is PointingStyle.STRAIGHT_ARM:
        fixed = np.zeros(chain.degrees_of_freedom)
        fixed[_ELBOW] = _straight_elbow_rad(chain)
        free, pivot, aimed = (_SHOULDER_VERTICAL, _SHOULDER_HORIZONTAL), _SHOULDER_VERTICAL, None
    else:
        fixed = _rest_shoulders(chain)
        free, pivot, aimed = _BENT_ARM_JOINTS, _ELBOW, None

    angles_rad = _aim_arm(
        chain,
        free,
        fixed,
        pivot,
        aimed,
        target,
        _min_distance(resolved_style.value, min_distance_mm),
        f"point_to ({resolved_style.value})",
        _AIM_TOLERANCE_DEG,
        preferred_rad=fixed,
    )
    return _arm_gesture(
        "point_to", chain, resolved_side, [np.rad2deg(angles_rad)], HAND_SHAPES_DEG[resolved_hand]
    )


def greet(
    target_mm: Sequence[float],
    side: ArmSide | str = ArmSide.RIGHT,
    *,
    style: GreetingStyle | str = GreetingStyle.WAVE,
    repetitions: int = 3,
    amplitude_deg: float = 20.0,
    min_distance_mm: float | None = None,
) -> Gesture:
    """Wave to, or offer a handshake to, a person standing at ``target_mm``.

    ``wave`` raises the upper arm toward the person with the elbow bent and the
    hand up, then swings the elbow ``+-amplitude_deg`` ``repetitions`` times.
    ``shake_hands`` lowers the upper arm and offers the forearm toward the
    person, then pumps the elbow the same way. The hand is always open.
    """
    resolved_side = coerce_arm_side(side)
    resolved_style = _coerce(GreetingStyle, style, "style")
    if repetitions < 0:
        raise ValueError("repetitions must be zero or more")
    target = _as_point(target_mm, "target_mm")
    chain = get_arm_model(resolved_side)
    minimum = _min_distance(resolved_style.value, min_distance_mm)

    if resolved_style is GreetingStyle.WAVE:
        fixed = np.zeros(chain.degrees_of_freedom)
        angles_rad = _aim_arm(
            chain,
            (_SHOULDER_VERTICAL, _SHOULDER_HORIZONTAL),
            fixed,
            _SHOULDER_VERTICAL,
            _ELBOW,
            target,
            minimum,
            "greet (wave)",
            _GREETING_TOLERANCE_DEG,
        )
        angles_rad = _raise_hand(chain, angles_rad)
    else:
        fixed = _rest_shoulders(chain)
        angles_rad = _aim_arm(
            chain,
            _BENT_ARM_JOINTS,
            fixed,
            _ELBOW,
            None,
            target,
            minimum,
            "greet (shake_hands)",
            _GREETING_TOLERANCE_DEG,
            preferred_rad=fixed,
        )

    base_deg = np.rad2deg(angles_rad)
    lower_deg, upper_deg = np.rad2deg(_joint_bounds_rad(chain))
    waypoints = [base_deg]
    for _ in range(repetitions):
        for sign in (1.0, -1.0):
            swing = base_deg.copy()
            swing[_ELBOW] = np.clip(
                base_deg[_ELBOW] + sign * amplitude_deg, lower_deg[_ELBOW], upper_deg[_ELBOW]
            )
            waypoints.append(swing)
    waypoints.append(base_deg)
    return _arm_gesture(
        resolved_style.value, chain, resolved_side, waypoints, HAND_SHAPES_DEG[HandShape.OPEN_HAND]
    )


# --------------------------------------------------------------------------- #
# Solver helpers
# --------------------------------------------------------------------------- #
def _aim_arm(
    chain: ChainModel,
    free: tuple[int, ...],
    fixed_rad: np.ndarray,
    pivot_joint: int,
    aimed_joint: int | None,
    target: np.ndarray,
    min_distance_mm: float,
    label: str,
    tolerance_deg: float,
    preferred_rad: np.ndarray | None = None,
) -> np.ndarray:
    """Aim the axis from ``pivot_joint`` to ``aimed_joint`` (palm when ``None``) at target."""
    model = chain.model
    pivot_id = model.getJointId(chain.joint_names[pivot_joint])
    palm_id = model.getFrameId(chain.definition.tip_frame)
    aimed_id = None if aimed_joint is None else model.getJointId(chain.joint_names[aimed_joint])

    def aimed_axis(model: pin.Model, data: pin.Data) -> tuple[np.ndarray, np.ndarray]:
        origin = data.oMi[pivot_id].translation
        end = data.oMf[palm_id].translation if aimed_id is None else data.oMi[aimed_id].translation
        return origin, end - origin

    data = chain.create_data()
    _place(model, data, fixed_rad)
    distance = float(np.linalg.norm(target - data.oMi[pivot_id].translation))
    if distance < min_distance_mm:
        raise GestureError(
            f"{label}: target is {distance:.0f} mm from the pivot joint, "
            f"closer than the {min_distance_mm:.0f} mm safety distance"
        )
    lower, upper = _joint_bounds_rad(chain)
    return _aim(
        chain,
        free,
        fixed_rad,
        aimed_axis,
        target,
        lower,
        upper,
        label,
        tolerance_deg,
        preferred_rad,
    )


def _aim(
    chain: ChainModel,
    free: tuple[int, ...],
    fixed_rad: np.ndarray,
    aimed_axis: Callable[[pin.Model, pin.Data], tuple[np.ndarray, np.ndarray]],
    target: np.ndarray,
    lower: np.ndarray,
    upper: np.ndarray,
    label: str,
    tolerance_deg: float = _AIM_TOLERANCE_DEG,
    preferred_rad: np.ndarray | None = None,
) -> np.ndarray:
    """Return joint angles (rad) whose aimed axis points at ``target``.

    Only the ``free`` joints move; every other joint stays at ``fixed_rad``. A
    coarse grid over the free joints' limits finds the right basin (the one
    nearest ``preferred_rad`` when given), then a bounded pattern search refines
    it. Raises :class:`GestureError` if the best reachable aim is off by more
    than ``tolerance_deg``.
    """
    model = chain.model
    data = chain.create_data()
    free_index = list(free)
    q = np.array(fixed_rad, dtype=float)
    free_lower, free_upper = lower[free_index], upper[free_index]

    def error(free_values: np.ndarray) -> float:
        q[free_index] = free_values
        _place(model, data, q)
        origin, axis = aimed_axis(model, data)
        to_target = target - origin
        cosine = np.dot(axis, to_target) / (np.linalg.norm(axis) * np.linalg.norm(to_target))
        return float(np.arccos(np.clip(cosine, -1.0, 1.0)))

    step = np.deg2rad(_GRID_STEP_DEG if len(free) <= 2 else 1.5 * _GRID_STEP_DEG)
    axes = [
        np.append(np.arange(low, high, step), high) for low, high in zip(free_lower, free_upper)
    ]
    candidates = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, len(free))
    errors = np.array([error(candidate) for candidate in candidates])
    pick = int(np.argmin(errors))
    if preferred_rad is not None:
        # Among grid points that already aim well enough, start from the one closest to
        # the preferred posture so the refined pose keeps the gesture's character.
        good = np.flatnonzero(errors <= np.deg2rad(tolerance_deg))
        if good.size:
            preferred = np.asarray(preferred_rad, dtype=float)[free_index]
            offsets = np.linalg.norm(candidates[good] - preferred, axis=1)
            pick = int(good[np.argmin(offsets)])
    best = candidates[pick].copy()
    best_error = float(errors[pick])

    min_step = np.deg2rad(_REFINE_MIN_STEP_DEG)
    while step > min_step:
        improved = False
        for axis_index in range(len(free)):
            for sign in (1.0, -1.0):
                trial = best.copy()
                trial[axis_index] = np.clip(
                    trial[axis_index] + sign * step, free_lower[axis_index], free_upper[axis_index]
                )
                trial_error = error(trial)
                if trial_error < best_error:
                    best, best_error, improved = trial, trial_error, True
        if not improved:
            step /= 2.0

    if np.rad2deg(best_error) > tolerance_deg:
        raise GestureError(
            f"{label}: the target is out of reach within joint limits "
            f"(best aim is {np.rad2deg(best_error):.1f} deg off)"
        )
    q[free_index] = best
    logger.debug(
        "%s solved %s deg, aim error %.3f deg", label, np.rad2deg(q), np.rad2deg(best_error)
    )
    return q.copy()


def _straight_elbow_rad(chain: ChainModel) -> float:
    """Elbow angle (within limits) that best aligns forearm and upper arm."""
    model = chain.model
    data = chain.create_data()
    shoulder, elbow = (model.getJointId(chain.joint_names[i]) for i in (_SHOULDER_VERTICAL, _ELBOW))
    palm = model.getFrameId(chain.definition.tip_frame)
    lower, upper = _joint_bounds_rad(chain)
    q = np.zeros(chain.degrees_of_freedom)

    def bend(angle: float) -> float:
        q[_ELBOW] = angle
        _place(model, data, q)
        upper_arm = data.oMi[elbow].translation - data.oMi[shoulder].translation
        forearm = data.oMf[palm].translation - data.oMi[elbow].translation
        cosine = np.dot(upper_arm, forearm) / (np.linalg.norm(upper_arm) * np.linalg.norm(forearm))
        return float(np.arccos(np.clip(cosine, -1.0, 1.0)))

    angles = np.linspace(lower[_ELBOW], upper[_ELBOW], 271)
    return float(angles[int(np.argmin([bend(angle) for angle in angles]))])


def _raise_hand(chain: ChainModel, angles_rad: np.ndarray) -> np.ndarray:
    """Choose the upper-arm rotation that lifts the palm highest (the waving hand)."""
    model = chain.model
    data = chain.create_data()
    palm = model.getFrameId(chain.definition.tip_frame)
    lower, upper = _joint_bounds_rad(chain)
    best, best_height = angles_rad.copy(), -np.inf
    for rotation in np.linspace(lower[_UPPER_ARM_ROTATION], upper[_UPPER_ARM_ROTATION], 37):
        trial = angles_rad.copy()
        trial[_UPPER_ARM_ROTATION] = rotation
        _place(model, data, trial)
        height = float(data.oMf[palm].translation[2])
        if height > best_height:
            best, best_height = trial, height
    return best


def _rest_shoulders(chain: ChainModel) -> np.ndarray:
    """Zero pose with the shoulders of the chain's ``rest`` posture (upper arm down)."""
    fixed = np.zeros(chain.degrees_of_freedom)
    rest = np.deg2rad(chain.named_configuration_deg("rest"))
    fixed[[_SHOULDER_VERTICAL, _SHOULDER_HORIZONTAL]] = rest[
        [_SHOULDER_VERTICAL, _SHOULDER_HORIZONTAL]
    ]
    return fixed


def _arm_gesture(
    name: str,
    chain: ChainModel,
    side: ArmSide,
    arm_waypoints_deg: Sequence[np.ndarray],
    hand_deg: tuple[float, ...],
) -> Gesture:
    return Gesture(
        name=name,
        motor_names=tuple(chain.motor_names) + _HAND_MOTORS[side],
        waypoints_deg=tuple(
            tuple(float(value) for value in arm) + hand_deg for arm in arm_waypoints_deg
        ),
        side=side,
    )


def _place(model: pin.Model, data: pin.Data, q: np.ndarray) -> None:
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)


def _joint_bounds_rad(chain: ChainModel) -> tuple[np.ndarray, np.ndarray]:
    """URDF joint limits intersected with the ``[-90, 90]`` deg motor command range."""
    limit = np.deg2rad(_MOTOR_COMMAND_LIMIT_DEG)
    return (
        np.maximum(chain.joint_lower_limits, -limit),
        np.minimum(chain.joint_upper_limits, limit),
    )


def _min_distance(style: str, override: float | None) -> float:
    return MIN_TARGET_DISTANCE_MM[style] if override is None else float(override)


def _as_point(value: Sequence[float], name: str) -> np.ndarray:
    point = np.asarray(value, dtype=float)
    if point.shape != (3,):
        raise ValueError(f"{name} must have exactly 3 elements")
    return point


def _coerce(enum_type: type[Enum], value, name: str):
    if isinstance(value, enum_type):
        return value
    try:
        return enum_type(str(value).lower())
    except ValueError as error:
        valid = ", ".join(member.value for member in enum_type)
        raise ValueError(f"Unknown {name} {value!r}; expected one of: {valid}") from error
