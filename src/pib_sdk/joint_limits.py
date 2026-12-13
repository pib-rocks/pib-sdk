"""Per-joint mechanical limits, in radians, from the release joint table.

``pib_sdk/data/joints.json`` is the release joint table for the 26 driven
joints. Each entry carries the motor ``key`` used by :mod:`pib_sdk.control`,
the matching URDF joint name, the mechanical ``limitsRad`` interval, the
``zeroRad`` offset of the native zero pose and the motor-to-joint ``ratio``.

Radians are canonical in the public API of this SDK, so this table -- not a
hardcoded range -- is the authority for what a joint may be commanded to.
Native zero is arms down, elbows straight, palms inward and fingers open, so
most joints' usable range starts at 0 rad and extends towards their mechanical
stop; the wrists and the head pan/tilt reach below 0 as well.

Example
-------
    >>> from pib_sdk.joint_limits import limits_rad, validate_rad
    >>> limits_rad("wrist_left")
    (-0.523599, 0.523599)
    >>> validate_rad("wrist_left", 0.1)     # fine, returns the value
    0.1
    >>> validate_rad("wrist_left", 1.0)     # doctest: +SKIP
    ... # raises JointLimitError naming wrist_left, 1 rad and the allowed interval
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from importlib import resources

#: Resource path of the release joint table, relative to the ``pib_sdk`` package.
JOINT_TABLE_FILENAME = "data/joints.json"

#: Number of driven joints the table must describe.
EXPECTED_JOINT_COUNT = 26

#: Absorbs the five-decimal rounding of the release table (well below 0.001 deg),
#: so a nominal limit such as 135 deg still passes as ``3 * pi / 4``.
LIMIT_TOLERANCE_RAD = 1e-5


class JointLimitError(ValueError):
    """A commanded joint position lies outside the joint's mechanical range."""


@dataclass(frozen=True)
class JointDefinition:
    """One driven joint as described by the release table."""

    key: str
    urdf_joint: str
    lower_rad: float
    upper_rad: float
    zero_rad: float = 0.0
    ratio: float = 1.0

    @property
    def limits_rad(self) -> tuple[float, float]:
        """The joint's ``(lower, upper)`` mechanical range in radians."""
        return (self.lower_rad, self.upper_rad)

    def contains(self, value: float) -> bool:
        """Return whether ``value`` (radians) is within the joint's range."""
        return (
            self.lower_rad - LIMIT_TOLERANCE_RAD
            <= value
            <= self.upper_rad + LIMIT_TOLERANCE_RAD
        )


def _read_table() -> dict[str, JointDefinition]:
    """Load and validate the bundled joint table."""
    raw = resources.files("pib_sdk").joinpath(JOINT_TABLE_FILENAME).read_text(encoding="utf-8")
    payload = json.loads(raw)
    entries = payload.get("joints")
    if not isinstance(entries, list):
        raise ValueError(f"{JOINT_TABLE_FILENAME}: expected a 'joints' list")

    table: dict[str, JointDefinition] = {}
    for entry in entries:
        definition = JointDefinition(
            key=str(entry["key"]),
            urdf_joint=str(entry["urdfJoint"]),
            lower_rad=float(entry["limitsRad"][0]),
            upper_rad=float(entry["limitsRad"][1]),
            zero_rad=float(entry.get("zeroRad", 0.0)),
            ratio=float(entry.get("ratio", 1.0)),
        )
        if definition.key in table:
            raise ValueError(f"{JOINT_TABLE_FILENAME}: duplicate joint key {definition.key!r}")
        if not definition.urdf_joint.startswith("dof_"):
            raise ValueError(
                f"{JOINT_TABLE_FILENAME}: joint {definition.key!r} has URDF name "
                f"{definition.urdf_joint!r}, expected a 'dof_' name"
            )
        if definition.lower_rad > definition.upper_rad:
            raise ValueError(
                f"{JOINT_TABLE_FILENAME}: joint {definition.key!r} has inverted limits "
                f"{definition.limits_rad}"
            )
        table[definition.key] = definition

    if len(table) != EXPECTED_JOINT_COUNT:
        raise ValueError(
            f"{JOINT_TABLE_FILENAME}: expected {EXPECTED_JOINT_COUNT} driven joints, "
            f"found {len(table)}"
        )
    return table


_JOINTS: dict[str, JointDefinition] = _read_table()

#: Every driven joint key, sorted.
JOINT_KEYS: tuple[str, ...] = tuple(sorted(_JOINTS))


def joint_definition(key: str) -> JointDefinition:
    """Return the :class:`JointDefinition` for ``key``; unknown keys raise ``KeyError``."""
    try:
        return _JOINTS[key]
    except KeyError:
        raise KeyError(f"Unknown joint {key!r}; known joints: {', '.join(JOINT_KEYS)}") from None


def limits_rad(key: str) -> tuple[float, float]:
    """Return ``(lower, upper)`` in radians for ``key``; unknown keys raise ``KeyError``."""
    return joint_definition(key).limits_rad


def urdf_joint(key: str) -> str:
    """Return the URDF joint name driving ``key``; unknown keys raise ``KeyError``."""
    return joint_definition(key).urdf_joint


def validate_rad(key: str, value: float) -> float:
    """Return ``value`` unchanged, or raise :class:`JointLimitError` when out of range.

    The error names the joint, the rejected value and the joint's allowed
    interval, which is the range the robot's mechanics permit.
    """
    definition = joint_definition(key)
    angle = float(value)
    if not math.isfinite(angle) or not definition.contains(angle):
        lower, upper = definition.limits_rad
        raise JointLimitError(
            f"{key}={angle:.6g} rad is outside the joint limits "
            f"[{lower:.6g}, {upper:.6g}] rad"
        )
    return angle
