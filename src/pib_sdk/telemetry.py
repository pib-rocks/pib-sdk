"""Live-ish motor telemetry over rosbridge: joint positions and current draw.

:class:`Telemetry` mirrors :class:`pib_sdk.control.Write`'s connection
pattern, but for *reading* rather than commanding. It wraps the two values the
robot publishes:

* **Joint position** -- the last ``sensor_msgs/JointState`` message on the
  ``/joint_states`` topic. The driver publishes every driven joint as a URDF
  name (``dof_<key>``) with its angle in **radians**, so this module caches
  that message and answers from the cache. Radians are canonical; the
  ``*_deg`` methods are explicit conversions for callers that think in
  degrees.
* **Current** -- electrical current draw in milliamps (Tinkerforge Servo
  Bricklet units), pushed continuously (~4 Hz by default) on the
  ``motor_current`` topic for every *connected* motor. A motor with no
  bricklet wired up never appears on this topic at all -- that's the
  steady state for it, not a timeout bug.

Every position lookup accepts both the URDF name (``dof_elbow_right``) and the
stable joint key (``elbow_right``); results are keyed by the stable key.

Example
-------
    from pib_sdk.telemetry import Telemetry

    telemetry = Telemetry(host="localhost")
    print(telemetry.get_position_rad("elbow_right"))    # radians
    print(telemetry.get_position_deg("dof_elbow_right"))  # same joint, degrees
    print(telemetry.get_current_ma("elbow_right"))      # latest current draw
    telemetry.close()
"""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Callable, Iterable
from typing import Any

import roslibpy

from pib_sdk.joint_limits import JOINT_KEYS
from pib_sdk.ros_client import get_ros, release_ros

#: Prefix of every URDF joint name in the release model (``dof_<key>``).
URDF_JOINT_PREFIX = "dof_"


def stable_joint_key(name: str) -> str:
    """Return the stable joint key for ``name``, accepting ``dof_<key>`` and ``<key>``.

    The mapping is textual, so it does not check that the key exists; pass the
    result to :func:`known_joint_key` for a validated key, or to
    :meth:`Telemetry.get_position_rad` for a cached one.
    """
    if name.startswith(URDF_JOINT_PREFIX):
        return name[len(URDF_JOINT_PREFIX) :]
    return name


def known_joint_key(name: str) -> str:
    """Return the stable joint key for a known joint; raise ``ValueError`` naming it otherwise."""
    key = stable_joint_key(name)
    if key not in JOINT_KEYS:
        raise ValueError(
            f"Unknown joint {name!r}: expected one of the driven joints "
            f"({', '.join(JOINT_KEYS)})"
        )
    return key


class Telemetry:
    """Reads the last published joint positions and a motor's live current draw.

    Position comes from the cached ``/joint_states`` message in radians;
    current from the pushed ``motor_current`` topic. See the module docstring
    for exactly what each value means.
    """

    def __init__(
        self,
        host: str = "localhost",
        port: int = 9090,
        joint_states_topic: str = "joint_states",
        motor_current_topic: str = "motor_current",
    ) -> None:
        self.ros = get_ros(host, port)

        self._joint_states_topic = roslibpy.Topic(
            self.ros, joint_states_topic, "sensor_msgs/JointState"
        )
        self._motor_current_topic = roslibpy.Topic(
            self.ros, motor_current_topic, "diagnostic_msgs/DiagnosticStatus"
        )

        self._position_lock = threading.Lock()
        self._joint_positions_rad: dict[str, float] = {}

        self._current_lock = threading.Lock()
        self._latest_current_ma: dict[str, int] = {}
        self._current_subscribers: list[Callable[[str, int], None]] = []

        self._joint_states_topic.subscribe(self._on_joint_states)
        self._motor_current_topic.subscribe(self._on_motor_current)

    def __enter__(self) -> Telemetry:
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def close(self) -> None:
        """Release the shared rosbridge connection; it stays open for other clients."""
        release_ros(self.ros)

    # -- position (last /joint_states message, radians) -------------------- #
    def get_position_rad(self, joint_name: str, timeout: float = 5.0) -> float:
        """Return ``joint_name``'s last published position, in **radians**.

        Blocks until the joint has appeared in a ``/joint_states`` message or
        ``timeout`` elapses. ``joint_name`` may be a URDF name
        (``dof_elbow_right``) or a stable joint key (``elbow_right``).

        Raises :class:`ValueError` naming the joint when it is not one of the
        driven joints, and :class:`TimeoutError` when a driven joint has not
        been published within ``timeout``.
        """
        key = known_joint_key(joint_name)
        deadline = time.monotonic() + timeout
        while True:
            with self._position_lock:
                position = self._joint_positions_rad.get(key)
            if position is not None:
                return position
            if time.monotonic() >= deadline:
                break
            time.sleep(0.02)
        raise TimeoutError(
            f"No /joint_states position for {joint_name!r} within {timeout:.1f}s"
        )

    def get_positions_rad(
        self, joint_names: Iterable[str], timeout: float = 5.0
    ) -> dict[str, float]:
        """Convenience: :meth:`get_position_rad` for several joints at once.

        ``joint_names`` is any iterable of joint names (URDF or stable key) --
        e.g. a chain's ``.motor_names`` from :mod:`pib_sdk.robot_model`. The
        result is keyed by each name as given.
        """
        return {
            name: self.get_position_rad(name, timeout=timeout) for name in joint_names
        }

    def get_position_deg(self, joint_name: str, timeout: float = 5.0) -> float:
        """Return ``joint_name``'s last published position, in degrees."""
        return math.degrees(self.get_position_rad(joint_name, timeout=timeout))

    def get_positions_deg(
        self, joint_names: Iterable[str], timeout: float = 5.0
    ) -> dict[str, float]:
        """Convenience: :meth:`get_position_deg` for several joints at once."""
        return {
            name: self.get_position_deg(name, timeout=timeout) for name in joint_names
        }

    def _on_joint_states(self, message: dict[str, Any]) -> None:
        names = message.get("name") or []
        positions = message.get("position") or []
        if not names or not positions:
            return
        update: dict[str, float] = {}
        for joint_name, raw_position in zip(names, positions):
            try:
                update[stable_joint_key(str(joint_name))] = float(raw_position)
            except (TypeError, ValueError):
                continue
        if not update:
            return
        with self._position_lock:
            self._joint_positions_rad.update(update)

    # -- current (electrical, milliamps) ---------------------------------- #
    def get_current_ma(self, motor_name: str, timeout: float = 2.0) -> int:
        """Return ``motor_name``'s most recently observed current, in milliamps.

        Blocks until a reading for ``motor_name`` has been seen on the
        ``motor_current`` topic (it publishes ~4 times/second for every
        connected motor) or ``timeout`` elapses. Raises :class:`TimeoutError`
        if none arrives -- the steady state for a motor with no bricklet
        connected, not necessarily a transient glitch.
        """
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._current_lock:
                if motor_name in self._latest_current_ma:
                    return self._latest_current_ma[motor_name]
            time.sleep(0.02)
        raise TimeoutError(
            f"No current reading for {motor_name!r} within {timeout:.1f}s "
            "(it may not have a bricklet connected)"
        )

    def subscribe_current(self, callback: Callable[[str, int], None]) -> None:
        """Call ``callback(motor_name, current_ma)`` for every future reading."""
        with self._current_lock:
            self._current_subscribers.append(callback)

    def unsubscribe_current(self, callback: Callable[[str, int], None]) -> None:
        with self._current_lock:
            if callback in self._current_subscribers:
                self._current_subscribers.remove(callback)

    def _on_motor_current(self, message: dict[str, Any]) -> None:
        motor_name = message.get("name")
        values = message.get("values") or []
        if not motor_name or not values:
            return
        try:
            current_ma = int(values[0]["value"])
        except (KeyError, ValueError, TypeError):
            return
        with self._current_lock:
            self._latest_current_ma[motor_name] = current_ma
            subscribers = list(self._current_subscribers)
        for subscriber in subscribers:
            subscriber(motor_name, current_ma)
