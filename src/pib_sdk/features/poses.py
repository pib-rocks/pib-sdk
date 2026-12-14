"""Named robot poses and pose sequences, sourced from pib-backend/Cerebra.

In Cerebra, a user poses the robot by hand and saves it under a name;
pib-backend stores the resulting joint values and hands them back over its
REST API (see :class:`pib_sdk.backend.BackendClient`). There's no single
"move to pose" call on the robot -- Cerebra itself assembles one by fetching
a pose's stored joint values and then issuing one batched joint-trajectory
command. This module does the same, driving the robot via
:class:`pib_sdk.control.Write`.

Poses live in joint space: every angle in this module is in **radians**,
keyed by the stable joint key (``elbow_right``), and sent to
:meth:`pib_sdk.control.Write.move_rad`.

Example
-------
    from pib_sdk.backend import BackendClient
    from pib_sdk.control import Write
    from pib_sdk.features.poses import set_pose, play_pose_sequence

    backend = BackendClient(host="localhost")
    writer = Write(host="localhost")

    set_pose(writer, backend, name="wave_hello")

    play_pose_sequence(writer, backend, [("wave_hello", 1.5), ("rest", 0.0)])

:func:`save_current_pose` runs the other direction -- reading the robot's
current joint angles via :class:`pib_sdk.telemetry.Telemetry` and saving them
to Cerebra as a new named pose.
"""

from __future__ import annotations

import time
from collections.abc import Iterable, Sequence
from dataclasses import dataclass

from pib_sdk.backend import BackendClient
from pib_sdk.control import Write
from pib_sdk.telemetry import Telemetry, stable_joint_key


@dataclass(frozen=True)
class PoseSummary:
    """A saved pose's identity, without its joint values."""

    pose_id: str
    name: str
    deletable: bool


@dataclass(frozen=True)
class Pose:
    """A saved pose's joint angles, in radians, keyed by stable joint key."""

    pose_id: str
    name: str
    deletable: bool
    joint_angles_rad: dict[str, float]


def list_poses(backend: BackendClient) -> list[PoseSummary]:
    """List every pose saved in Cerebra, without fetching joint values."""
    return [
        PoseSummary(pose_id=item["poseId"], name=item["name"], deletable=item["deletable"])
        for item in backend.list_poses()
    ]


def get_pose(
    backend: BackendClient, *, name: str | None = None, pose_id: str | None = None
) -> Pose:
    """Fetch a saved pose's joint angles, identified by ``name`` or ``pose_id``.

    Angles are radians keyed by the stable joint key, read from
    ``GET /pose/<pose_id>/joints``.
    """
    if (name is None) == (pose_id is None):
        raise ValueError("Provide exactly one of `name` or `pose_id`")

    if name is not None:
        data = backend.get_pose_by_name(name)
        pose_id = data["poseId"]
        deletable = data["deletable"]
    else:
        summary = next(
            (item for item in backend.list_poses() if item["poseId"] == pose_id), None
        )
        if summary is None:
            raise ValueError(f"No pose with id {pose_id!r}")
        name = summary["name"]
        deletable = summary["deletable"]

    joint_angles_rad = {
        stable_joint_key(item["key"]): float(item["rad"])
        for item in backend.get_pose_joints(pose_id)
    }
    return Pose(
        pose_id=pose_id, name=name, deletable=deletable, joint_angles_rad=joint_angles_rad
    )


def apply_pose(writer: Write, pose: Pose) -> bool:
    """Move every joint in ``pose`` to its saved angle, in one batched command."""
    args: list[str | float] = []
    for joint_key, angle_rad in pose.joint_angles_rad.items():
        args.extend((joint_key, angle_rad))
    return writer.move_rad(*args)


def set_pose(
    writer: Write, backend: BackendClient, *, name: str | None = None, pose_id: str | None = None
) -> Pose:
    """Fetch a saved pose by ``name`` or ``pose_id`` and move the robot to it."""
    pose = get_pose(backend, name=name, pose_id=pose_id)
    apply_pose(writer, pose)
    return pose


def play_pose_sequence(
    writer: Write,
    backend: BackendClient,
    sequence: Sequence[tuple[str, float]],
    *,
    by: str = "name",
) -> None:
    """Move through a sequence of saved poses, stopping and holding at each one.

    ``sequence`` is ``[(pose_identifier, hold_seconds), ...]``; ``by`` selects
    whether ``pose_identifier`` is a pose name (default) or a ``pose_id``.
    Each pose is sent as a single-point (legacy) move, so the robot stops
    before the hold. For motion that blends through the poses, use
    :func:`play_pose_sequence_timed`.
    """
    if by not in ("name", "pose_id"):
        raise ValueError("`by` must be 'name' or 'pose_id'")
    for identifier, hold_seconds in sequence:
        kwargs = {"name": identifier} if by == "name" else {"pose_id": identifier}
        set_pose(writer, backend, **kwargs)
        if hold_seconds > 0:
            time.sleep(hold_seconds)


def play_pose_sequence_timed(
    writer: Write,
    backend: BackendClient,
    schedule: Sequence[tuple[str, float]],
    *,
    by: str = "name",
) -> None:
    """Play saved poses as one timed via-point trajectory that blends through them.

    ``schedule`` is ``[(pose_identifier, seconds_for_this_leg), ...]``. Each
    duration is the time to reach that pose from the previous waypoint (or
    from trajectory start, for the first pose). Those per-leg seconds are
    summed into absolute ``time_from_start`` values. ``by`` selects whether
    identifiers are pose names (default) or ``pose_id`` values.

    ``joint_names`` is the first-seen union of joints across all poses. A
    joint missing from a later pose keeps its previous waypoint value; a
    joint that first appears later is backfilled into earlier waypoints with
    its first known value, so every point carries a position for every joint.
    Positions are radians and are sent via
    :meth:`pib_sdk.control.Write.send_timed_trajectory_rad`.
    """
    if by not in ("name", "pose_id"):
        raise ValueError("`by` must be 'name' or 'pose_id'")
    if not schedule:
        return

    poses = []
    for identifier, _leg_seconds in schedule:
        kwargs = {"name": identifier} if by == "name" else {"pose_id": identifier}
        poses.append(get_pose(backend, **kwargs))

    joint_names: list[str] = []
    seen: set[str] = set()
    for pose in poses:
        for joint_key in pose.joint_angles_rad:
            if joint_key not in seen:
                seen.add(joint_key)
                joint_names.append(joint_key)
    if not joint_names:
        raise ValueError("schedule poses have no joint angles")

    filled: list[dict[str, float]] = []
    previous: dict[str, float] = {}
    for pose in poses:
        current = dict(previous)
        current.update(pose.joint_angles_rad)
        filled.append(current)
        previous = current

    first_known: dict[str, float] = {}
    for angle_map in filled:
        for joint_key, angle_rad in angle_map.items():
            first_known.setdefault(joint_key, angle_rad)
    for angle_map in filled:
        for joint_key in joint_names:
            angle_map.setdefault(joint_key, first_known[joint_key])

    time_from_start = 0.0
    waypoints: list[tuple[list[float], float]] = []
    for (_identifier, leg_seconds), angle_map in zip(schedule, filled):
        time_from_start += float(leg_seconds)
        positions_rad = [float(angle_map[joint_key]) for joint_key in joint_names]
        waypoints.append((positions_rad, time_from_start))

    writer.send_timed_trajectory_rad(joint_names, waypoints)


def save_current_pose(
    telemetry: Telemetry, backend: BackendClient, name: str, motor_names: Iterable[str]
) -> Pose:
    """Read ``motor_names``' current angles and save them to Cerebra as ``name``.

    Angles come from the robot's last ``/joint_states`` message (see
    :class:`pib_sdk.telemetry.Telemetry`), in radians, and are posted as
    ``{joint_key: radians}``. ``motor_names`` is any iterable of joint names,
    e.g. a chain's ``.motor_names`` from :mod:`pib_sdk.robot_model`; both
    ``dof_<key>`` and ``<key>`` spellings are accepted, and the saved pose is
    keyed by the stable key.
    """
    angles_rad = {
        stable_joint_key(joint_name): angle_rad
        for joint_name, angle_rad in telemetry.get_positions_rad(motor_names).items()
    }
    created = backend.create_pose_from_joints(name, angles_rad)
    return Pose(
        pose_id=created["poseId"],
        name=created["name"],
        deletable=created["deletable"],
        joint_angles_rad=angles_rad,
    )
