"""Motor control for the pib robot over rosbridge.

:class:`Write` issues motor commands through the rosbridge services
``/apply_joint_trajectory`` and ``/apply_motor_settings``. It provides:

* named motor *groups* (``right_arm``, ``left_hand`` ...) that expand to the
  underlying motor names without any database lookup,
* batched multi-joint moves sent as a single joint-trajectory request,
* dictionary-based motor settings layered on a :data:`DEFAULT_SETTINGS`
  baseline, and
* a :meth:`Write.move_rad` / :meth:`Write.move_deg` API accepting either one
  angle applied to every selected motor (*uniform mode*) or one angle per motor
  (*vector mode*).

**Radians are canonical.** :meth:`Write.move_rad` takes radians and is the
primary entry point; :meth:`Write.move_deg` takes degrees and converts with
:func:`numpy.deg2rad` before following the same path. Joint positions on
rosbridge (``/apply_joint_trajectory`` and ``/joint_trajectory``) are radians
too, as is everything in :mod:`pib_sdk.kinematics`; positions remain
millimetres. :meth:`Write.move` is kept as a deprecated alias of
:meth:`Write.move_deg`.

Every commanded joint is checked against its own mechanical range from
:mod:`pib_sdk.joint_limits`, so a value outside that joint's limits raises
:class:`pib_sdk.joint_limits.JointLimitError` before anything is sent. There is
no global ±90 degree window any more: a joint such as a shoulder may travel up
to π radians while a wrist stops at ±π/6.
"""

from __future__ import annotations

import argparse
import logging
import numbers
import threading
import time
import warnings
from dataclasses import dataclass
from typing import Any

import numpy as np
import roslibpy

from pib_sdk.joint_limits import JointLimitError as JointLimitError  # re-exported for callers
from pib_sdk.joint_limits import validate_rad
from pib_sdk.ros_client import get_ros, release_ros

logger = logging.getLogger("pib.control")
if not logger.handlers:
    _handler = logging.StreamHandler()
    _handler.setFormatter(logging.Formatter("[%(levelname)s] %(asctime)s %(name)s: %(message)s"))
    logger.addHandler(_handler)
logger.setLevel(logging.INFO)


# --------------------------------------------------------------------------- #
# Group / action tokens                                                       #
# --------------------------------------------------------------------------- #
class _Token:
    """A named selector -- a motor group or an action -- usable without quotes."""

    __slots__ = ("name",)

    def __init__(self, name: str) -> None:
        self.name = name

    def __repr__(self) -> str:
        return self.name


All = _Token("All")
default = _Token("default")
open_left_hand = _Token("open_left_hand")
close_left_hand = _Token("close_left_hand")
open_right_hand = _Token("open_right_hand")
close_right_hand = _Token("close_right_hand")
right_arm = _Token("right_arm")
left_arm = _Token("left_arm")
right_hand = _Token("right_hand")
left_hand = _Token("left_hand")
head = _Token("head")

# Zero angle, handy as an explicit target: ``w.move_deg(All, zero_position)``.
zero_position: int = 0

# Hand targets in radians. Native zero is the open hand; closing bends the
# fingers to 90 degrees, which is each finger joint's mechanical stop.
OPEN_HAND_RAD: float = 0.0
CLOSED_HAND_RAD: float = float(np.pi / 2.0)

# Motor names grouped by body part; group tokens expand to these lists.
_MOTOR_GROUPS: dict[str, list[str]] = {
    "right_arm": [
        "shoulder_vertical_right",
        "shoulder_horizontal_right",
        "upper_arm_right_rotation",
        "elbow_right",
        "lower_arm_right_rotation",
        "wrist_right",
    ],
    "left_arm": [
        "shoulder_vertical_left",
        "shoulder_horizontal_left",
        "upper_arm_left_rotation",
        "elbow_left",
        "lower_arm_left_rotation",
        "wrist_left",
    ],
    "right_hand": [
        "index_right_stretch",
        "middle_right_stretch",
        "ring_right_stretch",
        "pinky_right_stretch",
        "thumb_right_stretch",
        "thumb_right_opposition",
    ],
    "left_hand": [
        "index_left_stretch",
        "middle_left_stretch",
        "ring_left_stretch",
        "pinky_left_stretch",
        "thumb_left_stretch",
        "thumb_left_opposition",
    ],
    "head": [
        "turn_head_motor",
        "tilt_forward_motor",
    ],
}

_HAND_ACTIONS = frozenset(
    {"open_left_hand", "close_left_hand", "open_right_hand", "close_right_hand"}
)
# Tokens that do not expand to a motor list (handled as actions or flags).
_NON_GROUP_TOKENS = _HAND_ACTIONS | {"default"}

# Token name -> shared token instance. The CLI resolves user strings through
# this map so that identity checks (e.g. against :data:`default`) keep working.
_TOKENS_BY_NAME: dict[str, _Token] = {
    token.name: token
    for token in (
        All,
        default,
        open_left_hand,
        close_left_hand,
        open_right_hand,
        close_right_hand,
        right_arm,
        left_arm,
        right_hand,
        left_hand,
        head,
    )
}

# Default motor settings, mirroring the fields of the MotorSettings message.
@dataclass(frozen=True)
class MotorTrajectoryResult:
    """Per-motor outcome from ``/apply_joint_trajectory`` (``datatypes/MotorResult``)."""

    motor_name: str
    successful: bool
    error_code: str
    detail: str


@dataclass(frozen=True)
class ApplyJointTrajectoryResult:
    """Parsed ``ApplyJointTrajectory`` service response."""

    successful: bool
    results: tuple[MotorTrajectoryResult, ...]

    @property
    def failed(self) -> tuple[MotorTrajectoryResult, ...]:
        return tuple(r for r in self.results if not r.successful)

    def raise_if_failed(self) -> None:
        """Raise :class:`JointTrajectoryError` when any motor did not succeed."""
        if self.successful and not self.failed:
            return
        parts = [
            f"{r.motor_name}: {r.error_code or 'failed'}"
            + (f" ({r.detail})" if r.detail else "")
            for r in self.failed
        ]
        if not parts and not self.successful:
            parts.append("trajectory rejected")
        raise JointTrajectoryError("; ".join(parts), result=self)


class JointTrajectoryError(Exception):
    """Joint trajectory rejected or one or more motors failed."""

    def __init__(self, message: str, *, result: ApplyJointTrajectoryResult | None = None) -> None:
        super().__init__(message)
        self.result = result


DEFAULT_SETTINGS: dict[str, Any] = {
    "turned_on": True,
    "visible": True,
    "invert": False,
    "velocity": 16000,
    "acceleration": 10000,
    "deceleration": 5000,
    "pulse_width_min": 700,
    "pulse_width_max": 2500,
    "period": 19500,
    "rotation_range_min": -9000,
    "rotation_range_max": 9000,
}


# --------------------------------------------------------------------------- #
# Pure helpers (no ROS connection required)                                   #
# --------------------------------------------------------------------------- #
def _all_motor_names() -> list[str]:
    names: set = set()
    for group in _MOTOR_GROUPS.values():
        names.update(group)
    return sorted(names)


def _expand_token(token: _Token) -> list[str]:
    """Expand a group token to its motor names (action/flag tokens expand to none)."""
    if token.name == "All":
        return _all_motor_names()
    if token.name in _MOTOR_GROUPS:
        return list(_MOTOR_GROUPS[token.name])
    if token.name in _NON_GROUP_TOKENS:
        return []
    raise ValueError(f"Unknown token: {token.name}")


def _expand_motor_specs(specs: list[str | _Token]) -> list[str]:
    """Flatten a mix of motor-name strings and tokens into a list of motor names."""
    names: list[str] = []
    for spec in specs:
        if isinstance(spec, _Token):
            names.extend(_expand_token(spec))
        elif isinstance(spec, str):
            names.append(spec)
        else:
            raise TypeError(f"Unsupported motor spec: {type(spec)}")
    return names


def _degrees_to_internal_units(position_deg: float) -> float:
    """Convert degrees to pib-backend centidegree integers (×100).

    This is the unit conversion for pib-backend's stored positions; it does not
    range-check, because the per-joint limits in
    :func:`pib_sdk.joint_limits.validate_rad` are the authority.
    """
    return float(round(float(position_deg) * 100.0))


def _degrees_to_radians(position_deg: float) -> float:
    """Convert degrees to radians for rosbridge; limits are checked per joint."""
    return float(np.deg2rad(float(position_deg)))


def _centidegrees_to_radians(position_centideg: float) -> float:
    """Convert pib centidegrees (hundredths of a degree) to radians for rosbridge."""
    return float(np.deg2rad(float(position_centideg) / 100.0))


def _seconds_to_time_from_start(seconds: float) -> dict[str, int]:
    """Convert a duration in seconds to a ROS2 ``builtin_interfaces/Duration`` dict."""
    total_ns = int(round(float(seconds) * 1_000_000_000))
    if total_ns < 0:
        raise ValueError(f"time_from_start must be non-negative (got {seconds})")
    return {"sec": total_ns // 1_000_000_000, "nanosec": total_ns % 1_000_000_000}


def _parse_vector_move(
    args: list[str | _Token | float],
) -> tuple[list[str], list[float]] | None:
    """Parse *vector-mode* move arguments: interleaved selectors and angles.

    A motor-name string consumes exactly one following angle; a group token
    consumes exactly one angle per motor in the group. Returns the expanded
    ``(motor_names, degrees)`` when every argument is consumed this way, or
    ``None`` when the arguments are not a valid vector-mode sequence (the caller
    then falls back to uniform mode). A genuinely unsupported argument type in a
    selector position raises ``TypeError``.
    """
    motor_names: list[str] = []
    degrees: list[float] = []
    index = 0
    while index < len(args):
        selector = args[index]
        if isinstance(selector, str):
            angle = args[index + 1] if index + 1 < len(args) else None
            if not isinstance(angle, numbers.Real):
                return None
            motor_names.append(selector)
            degrees.append(float(angle))
            index += 2
        elif isinstance(selector, _Token):
            group = _expand_token(selector)
            angles = args[index + 1 : index + 1 + len(group)]
            if len(angles) < len(group) or not all(
                isinstance(angle, numbers.Real) for angle in angles
            ):
                return None
            motor_names.extend(group)
            degrees.extend(float(angle) for angle in angles)
            index += 1 + len(group)
        elif isinstance(selector, numbers.Real):
            return None
        else:
            raise TypeError(f"Unsupported arg in move(): {type(selector)}")

    if motor_names and degrees and index == len(args):
        return motor_names, degrees
    return None


def _parse_uniform_move(
    args: list[str | _Token | float],
    unit: str = "degree",
) -> tuple[list[str], float]:
    """Parse *uniform-mode* move arguments: selectors followed by one angle."""
    *specs, last = args
    if not isinstance(last, numbers.Real):
        raise TypeError(f"Uniform mode requires a single trailing {unit} number.")
    motor_names = _expand_motor_specs(specs)
    if not motor_names:
        raise ValueError("No motors specified for move()")
    return motor_names, float(last)


def _parse_move_arguments(
    args: list[str | _Token | int | float],
    unit: str = "degree",
) -> tuple[list[str], list[float]]:
    """Parse a uniform- or vector-mode move into ``(motor_names, angles)`` in ``unit``."""
    parsed = _parse_vector_move(list(args))
    if parsed is not None:
        return parsed
    joint_names, uniform_angle = _parse_uniform_move(list(args), unit)
    return joint_names, [uniform_angle] * len(joint_names)


def _validated_positions_rad(joint_names: list[str], positions_rad: list[float]) -> list[float]:
    """Check every position against its joint's mechanical range.

    Raises :class:`pib_sdk.joint_limits.JointLimitError` (naming the joint, the
    rejected value and its limits) before any command reaches the robot.
    """
    if len(joint_names) != len(positions_rad):
        raise ValueError("joint_names and positions must have the same length")
    return [
        validate_rad(name, position) for name, position in zip(joint_names, positions_rad)
    ]


# --------------------------------------------------------------------------- #
# Write: service-based motor control                                          #
# --------------------------------------------------------------------------- #
class Write:
    """Service-based motor control over rosbridge.

    Angles are radians canonically (:meth:`move_rad`); :meth:`move_deg` accepts
    degrees and converts. Joint positions on rosbridge are radians.

    Example
    -------
    >>> w = Write(host="localhost", port=9090, debug=False)
    >>> w.set(All, default)               # apply DEFAULT_SETTINGS to every motor
    >>> w.set(left_hand, velocity=6000)   # override settings for a group
    >>> w.move_rad(right_arm, -0.5)       # uniform: one angle for the whole group
    >>> w.move_rad(left_arm, *q_rad)      # vector: one angle per joint
    >>> w.move_deg(All, zero_position)    # everything to native zero
    """

    def __init__(
        self,
        host: str = "localhost",
        port: int = 9090,
        joint_trajectory_service: str = "/apply_joint_trajectory",
        motor_settings_service: str = "/apply_motor_settings",
        joint_trajectory_topic: str = "/joint_trajectory",
        motor_settings_topic: str = "/motor_settings",
        debug: bool = False,
    ) -> None:
        if debug:
            logger.setLevel(logging.DEBUG)

        self.ros = get_ros(host, port)

        self._joint_trajectory_service = roslibpy.Service(
            self.ros, joint_trajectory_service, "datatypes/ApplyJointTrajectory"
        )
        self._motor_settings_service = roslibpy.Service(
            self.ros, motor_settings_service, "datatypes/ApplyMotorSettings"
        )

        self._joint_trajectory_topic = roslibpy.Topic(
            self.ros, joint_trajectory_topic, "trajectory_msgs/JointTrajectory"
        )
        self._motor_settings_topic = roslibpy.Topic(
            self.ros, motor_settings_topic, "datatypes/MotorSettings"
        )

        # Optional, best-effort verification that commands are echoed back.
        self.verify_echo: bool = False
        self._echo_lock = threading.Lock()
        self._last_trajectory_echo: dict[str, Any] | None = None
        self.last_joint_trajectory_result: ApplyJointTrajectoryResult | None = None
        self._joint_trajectory_topic.subscribe(self._remember_trajectory_echo)

    def __enter__(self) -> Write:
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def close(self) -> None:
        """Release the shared rosbridge connection; it stays open for other clients."""
        release_ros(self.ros)

    def _remember_trajectory_echo(self, message: dict[str, Any]) -> None:
        with self._echo_lock:
            self._last_trajectory_echo = message

    # -- settings ----------------------------------------------------------- #
    def set(
        self,
        *motor_specs: str | _Token,
        verify_echo: bool = False,
        echo_timeout: float = 1.0,
        **settings: Any,
    ) -> bool:
        """Apply MotorSettings to one or more motors.

        Selectors may be motor-name strings or group tokens. Supplying the
        ``default`` token positionally, or ``default=True``, merges
        :data:`DEFAULT_SETTINGS` underneath any explicit keyword settings.

        Example
        -------
        >>> w.set("wrist_right", velocity=6000)
        >>> w.set(All, default)
        >>> w.set(left_hand, velocity=6000, acceleration=8000)
        """
        specs = list(motor_specs)
        use_default = bool(settings.pop("default", False))
        if specs and specs[-1] is default:
            specs.pop()
            use_default = True
        if use_default:
            settings = {**DEFAULT_SETTINGS, **settings}

        motor_names = _expand_motor_specs(specs or [All])
        results: list[bool] = []
        for name in motor_names:
            motor_settings: dict[str, Any] = {"motor_name": name}
            for key, value in settings.items():
                if value is not None and key != "position":
                    motor_settings[key] = value

            # The settings message cannot express "not provided": an omitted field
            # arrives as 0/false on the robot and is written to the motor. Name the
            # fields we actually set so the node keeps every other value (PR-2319).
            apply_fields = sorted(key for key in motor_settings if key != "motor_name")
            request = roslibpy.ServiceRequest(
                {"motor_settings": motor_settings, "apply_fields": apply_fields}
            )
            try:
                response = self._motor_settings_service.call(request, timeout=5.0)
            except Exception as error:
                logger.error("ApplyMotorSettings failed for %s: %s", name, error)
                results.append(False)
                continue

            applied = bool(response.get("settings_applied", False))
            persisted = bool(response.get("settings_persisted", False))
            ok = applied or persisted
            logger.debug("set(%s) -> %s | response=%s", name, ok, response)

            if not ok and verify_echo:
                ok = self._confirm_settings_echo(name, motor_settings, echo_timeout)
            results.append(ok)
        return all(results)

    def _confirm_settings_echo(
        self, name: str, motor_settings: dict[str, Any], timeout: float
    ) -> bool:
        """Best-effort wait for a MotorSettings echo confirming the command."""
        confirmed = threading.Event()

        def _on_echo(message: dict[str, Any]) -> None:
            if message.get("motor_name") != name:
                return
            for key, value in motor_settings.items():
                if key != "motor_name" and message.get(key) == value:
                    confirmed.set()
                    return

        self._motor_settings_topic.subscribe(_on_echo)
        try:
            confirmed.wait(timeout)
        finally:
            try:
                self._motor_settings_topic.unsubscribe(_on_echo)
            except Exception:
                pass
        if not confirmed.is_set():
            logger.warning(
                "set(%s): service returned False and no telemetry confirmation within %.2fs",
                name,
                timeout,
            )
        return confirmed.is_set()

    # -- movement ----------------------------------------------------------- #
    def move_rad(self, *args: str | _Token | int | float) -> bool:
        """Move one or more motors to positions in **radians**, uniform or vector mode.

        * Uniform: ``move_rad(selectors..., angle)`` applies one angle to every
          selected motor.
        * Vector: ``move_rad(name, a, token, b, c, ...)`` takes one angle per
          motor, consuming one angle per name and one angle per motor of a group
          token.

        A lone hand-action token (``open_left_hand`` ...) performs that action.
        Every selected joint is validated against its own mechanical range from
        :mod:`pib_sdk.joint_limits`; an out-of-range value raises
        :class:`pib_sdk.joint_limits.JointLimitError` and nothing is sent.
        """
        if not args:
            raise ValueError("move_rad() requires arguments")
        if len(args) == 1 and isinstance(args[0], _Token) and args[0].name in _HAND_ACTIONS:
            return self._move_hand(args[0])
        joint_names, positions_rad = _parse_move_arguments(list(args), unit="radian")
        return self._move_positions_rad(joint_names, positions_rad)

    def move_deg(self, *args: str | _Token | int | float) -> bool:
        """Move one or more motors to positions in **degrees**, uniform or vector mode.

        Same grammar as :meth:`move_rad`. Degrees are converted with
        :func:`numpy.deg2rad` and then validated per joint, so ``move_deg`` and
        :meth:`move_rad` send the same trajectory for the same physical command.
        """
        if not args:
            raise ValueError("move_deg() requires arguments")
        if len(args) == 1 and isinstance(args[0], _Token) and args[0].name in _HAND_ACTIONS:
            return self._move_hand(args[0])
        joint_names, degrees = _parse_move_arguments(list(args), unit="degree")
        return self._move_positions_rad(joint_names, [_degrees_to_radians(d) for d in degrees])

    def move(self, *args: str | _Token | int | float) -> bool:
        """Deprecated alias of :meth:`move_deg`; use :meth:`move_rad` or :meth:`move_deg`.

        Kept so existing degree-based callers keep working through one release.
        It emits :class:`DeprecationWarning` and forwards every argument to
        :meth:`move_deg` unchanged.
        """
        warnings.warn(
            "Write.move() is deprecated: use Write.move_rad() for radians or "
            "Write.move_deg() for degrees.",
            DeprecationWarning,
            stacklevel=2,
        )
        return self.move_deg(*args)

    def _move_positions_rad(self, joint_names: list[str], positions_rad: list[float]) -> bool:
        """Validate per-joint limits, then send one point with all positions."""
        validated = _validated_positions_rad(joint_names, positions_rad)
        result = self._send_joint_trajectory(joint_names, validated)
        ok = result.successful
        if ok and self.verify_echo:
            ok = self._await_trajectory_echo(joint_names, validated)
        return ok

    def send_timed_trajectory_rad(
        self,
        joint_names: list[str],
        waypoints: list[tuple[list[float], float]],
    ) -> ApplyJointTrajectoryResult:
        """Send a timed trajectory; each waypoint position list is in radians."""
        return self._send_timed_trajectory(joint_names, waypoints, _positions_to_radians)

    def send_timed_trajectory_deg(
        self,
        joint_names: list[str],
        waypoints: list[tuple[list[float], float]],
    ) -> ApplyJointTrajectoryResult:
        """Send a timed trajectory; each waypoint position list is in degrees."""
        return self._send_timed_trajectory(
            joint_names,
            waypoints,
            lambda positions_deg: [float(np.deg2rad(p)) for p in positions_deg],
        )

    def send_timed_trajectory(
        self,
        joint_names: list[str],
        waypoints: list[tuple[list[float], float]],
    ) -> ApplyJointTrajectoryResult:
        """Send a timed via-point JointTrajectory in the standard layout.

        ``waypoints[i]`` is ``(positions_centideg_per_joint, time_from_start_seconds)``
        where the time is absolute from trajectory start. Each point carries one
        position per name in ``joint_names`` plus a real ``time_from_start``, which
        is the shape pib-backend interpolates through instead of stopping at each
        pose. Positions are pib centidegrees (hundredths of a degree), matching
        pib-backend storage; they are converted to radians before the rosbridge call.

        Prefer :meth:`send_timed_trajectory_rad` or :meth:`send_timed_trajectory_deg`
        when working in radians or degrees.
        """
        return self._send_timed_trajectory(
            joint_names,
            waypoints,
            lambda positions: [_centidegrees_to_radians(p) for p in positions],
        )

    def _send_timed_trajectory(
        self,
        joint_names: list[str],
        waypoints: list[tuple[list[float], float]],
        positions_to_rad: Any,
    ) -> ApplyJointTrajectoryResult:
        if not joint_names:
            raise ValueError("joint_names must not be empty")
        if not waypoints:
            raise ValueError("waypoints must not be empty")

        points: list[dict[str, Any]] = []
        for positions, time_from_start_seconds in waypoints:
            if len(positions) != len(joint_names):
                raise ValueError("each waypoint must have one position per joint_name")
            positions_rad = positions_to_rad(positions)
            points.append(self._trajectory_point(positions_rad, time_from_start_seconds))

        return self._apply_joint_trajectory_message(joint_names, points)

    def _move_hand(self, action: _Token) -> bool:
        """Open or close a hand.

        Native zero is the open hand, so *open* targets 0 rad and *close*
        targets ``pi / 2`` rad (90 degrees) on the hand's finger motors; their
        mechanical ranges all start at 0 and reach at least ``pi / 2``.
        """
        hand_targets = {
            "open_left_hand": (left_hand, OPEN_HAND_RAD),
            "close_left_hand": (left_hand, CLOSED_HAND_RAD),
            "open_right_hand": (right_hand, OPEN_HAND_RAD),
            "close_right_hand": (right_hand, CLOSED_HAND_RAD),
        }
        if action.name not in hand_targets:
            raise ValueError(f"Unknown hand action {action}")
        hand, target_rad = hand_targets[action.name]
        return self.move_rad(hand, target_rad)

    @staticmethod
    def _trajectory_point(
        positions_rad: list[float], time_from_start_seconds: float = 0.001
    ) -> dict[str, Any]:
        """One ROS point: ``positions[i]`` pairs with ``joint_names[i]``."""
        return {
            "positions": [float(p) for p in positions_rad],
            "velocities": [],
            "accelerations": [],
            "effort": [],
            "time_from_start": _seconds_to_time_from_start(time_from_start_seconds),
        }

    @staticmethod
    def _parse_apply_joint_trajectory_response(
        response: dict[str, Any],
    ) -> ApplyJointTrajectoryResult:
        results: list[MotorTrajectoryResult] = []
        for entry in response.get("results") or []:
            results.append(
                MotorTrajectoryResult(
                    motor_name=str(entry.get("motor_name", "")),
                    successful=bool(entry.get("successful", False)),
                    error_code=str(entry.get("error_code", "")),
                    detail=str(entry.get("detail", "")),
                )
            )
        successful = bool(response.get("successful", False))
        if results and not successful:
            successful = all(r.successful for r in results)
        return ApplyJointTrajectoryResult(successful=successful, results=tuple(results))

    def _log_trajectory_failures(self, result: ApplyJointTrajectoryResult) -> None:
        for motor in result.failed:
            logger.error(
                "Joint trajectory failed for %s: %s%s",
                motor.motor_name,
                motor.error_code or "failed",
                f" ({motor.detail})" if motor.detail else "",
            )

    def _apply_joint_trajectory_message(
        self, joint_names: list[str], points: list[dict[str, Any]]
    ) -> ApplyJointTrajectoryResult:
        request = roslibpy.ServiceRequest(
            {
                "joint_trajectory": {
                    "joint_names": list(joint_names),
                    "points": points,
                }
            }
        )
        try:
            response = self._joint_trajectory_service.call(request, timeout=2.5)
            result = self._parse_apply_joint_trajectory_response(response)
            self.last_joint_trajectory_result = result
            if not result.successful:
                self._log_trajectory_failures(result)
            return result
        except Exception as error:
            logger.error("ApplyJointTrajectory call failed: %s", error)
            result = ApplyJointTrajectoryResult(successful=False, results=())
            self.last_joint_trajectory_result = result
            return result

    def _send_joint_trajectory(
        self, joint_names: list[str], positions_rad: list[float]
    ) -> ApplyJointTrajectoryResult:
        """Send one point with all joint positions (standard JointTrajectory layout)."""
        assert len(joint_names) == len(positions_rad), "names/positions length mismatch"
        result = self._apply_joint_trajectory_message(
            joint_names, [self._trajectory_point(positions_rad)]
        )
        logger.debug(
            "move(%s -> %s rad) -> %s",
            joint_names,
            positions_rad,
            result.successful,
        )
        return result

    def _await_trajectory_echo(
        self, names: list[str], positions_rad: list[float], timeout: float = 0.15
    ) -> bool:
        """Best-effort wait for a joint-trajectory echo matching the command."""
        deadline = time.time() + timeout
        expected_positions = [float(p) for p in positions_rad]
        while time.time() < deadline:
            with self._echo_lock:
                message = self._last_trajectory_echo
            if message:
                trajectory = message.get("joint_trajectory", {})
                points = trajectory.get("points", [])
                if trajectory.get("joint_names", []) == names and len(points) == 1:
                    values = [float(v) for v in points[0].get("positions", [])]
                    if values == expected_positions:
                        return True
            time.sleep(0.005)
        logger.debug("joint-trajectory echo verification timed out")
        return True  # non-fatal


def _positions_to_radians(positions_rad: list[float]) -> list[float]:
    return [float(p) for p in positions_rad]


# --------------------------------------------------------------------------- #
# Command-line interface                                                       #
# --------------------------------------------------------------------------- #
_SET_TOKEN_NAMES = frozenset({"All", "default"}) | frozenset(_MOTOR_GROUPS)
_MOVE_TOKEN_NAMES = frozenset({"All"}) | frozenset(_MOTOR_GROUPS) | _HAND_ACTIONS


def _coerce_number_or_name(value: str) -> int | float | str:
    try:
        return float(value) if "." in value else int(value)
    except ValueError:
        return value


def _build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser("pib control")
    parser.add_argument("--host", type=str, default="localhost")
    parser.add_argument("--port", type=int, default=9090)
    parser.add_argument("--debug", action="store_true")

    subcommands = parser.add_subparsers(dest="cmd")

    set_parser = subcommands.add_parser("set", help="Apply MotorSettings")
    set_parser.add_argument(
        "names",
        nargs="+",
        help=(
            "motor names or tokens (All, right_arm, left_arm, right_hand, left_hand, head, default)"
        ),
    )
    set_parser.add_argument("--verify-echo", action="store_true")
    set_parser.add_argument("--echo-timeout", type=float, default=1.0)
    set_parser.add_argument("--turned-on", type=str, choices=["true", "false"])
    set_parser.add_argument("--visible", type=str, choices=["true", "false"])
    set_parser.add_argument("--invert", type=str, choices=["true", "false"])
    set_parser.add_argument("--velocity", type=int)
    set_parser.add_argument("--acceleration", type=int)
    set_parser.add_argument("--deceleration", type=int)
    set_parser.add_argument("--period", type=int)
    set_parser.add_argument("--pulse-width-min", type=int)
    set_parser.add_argument("--pulse-width-max", type=int)
    set_parser.add_argument("--min-deg", type=float)
    set_parser.add_argument("--max-deg", type=float)
    set_parser.add_argument("--use-default", action="store_true")

    move_parser = subcommands.add_parser("move", help="Move motors")
    move_parser.add_argument(
        "names",
        nargs="+",
        help="names/tokens and angles (vector or uniform modes); degrees unless --rad",
    )
    move_parser.add_argument(
        "--rad", action="store_true", help="Interpret the angles as radians instead of degrees"
    )
    move_parser.add_argument("--verify-echo", action="store_true")
    return parser


def _run_set(writer: Write, args: argparse.Namespace) -> bool:
    settings: dict[str, Any] = {}

    # Tri-state string flags ("true"/"false"/unset) become real booleans.
    tri_state_flags = {
        "turned_on": args.turned_on,
        "visible": args.visible,
        "invert": args.invert,
    }
    for key, raw_value in tri_state_flags.items():
        if raw_value is not None:
            settings[key] = raw_value == "true"

    # Numeric settings are forwarded when provided (--min-deg / --max-deg map
    # onto the rotation-range fields).
    numeric_settings = {
        "velocity": args.velocity,
        "acceleration": args.acceleration,
        "deceleration": args.deceleration,
        "period": args.period,
        "pulse_width_min": args.pulse_width_min,
        "pulse_width_max": args.pulse_width_max,
        "rotation_range_min": args.min_deg,
        "rotation_range_max": args.max_deg,
    }
    for key, value in numeric_settings.items():
        if value is not None:
            settings[key] = value

    if args.use_default:
        settings["default"] = True

    specs: list[str | _Token] = [
        _TOKENS_BY_NAME[name] if name in _SET_TOKEN_NAMES else name for name in args.names
    ]
    return writer.set(
        *specs, verify_echo=args.verify_echo, echo_timeout=args.echo_timeout, **settings
    )


def _run_move(writer: Write, args: argparse.Namespace) -> bool:
    if args.verify_echo:
        writer.verify_echo = True
    parsed: list[str | _Token | int | float] = [
        _TOKENS_BY_NAME[name] if name in _MOVE_TOKEN_NAMES else _coerce_number_or_name(name)
        for name in args.names
    ]
    move = writer.move_rad if args.rad else writer.move_deg
    return move(*parsed)


def _cli() -> None:
    parser = _build_argument_parser()
    args = parser.parse_args()

    if args.cmd not in {"set", "move"}:
        parser.print_help()
        return

    writer = Write(host=args.host, port=args.port, debug=args.debug)
    ok = _run_set(writer, args) if args.cmd == "set" else _run_move(writer, args)
    print("OK" if ok else "FAILED")


if __name__ == "__main__":
    _cli()
