"""Offline tests for pib_sdk.telemetry (roslibpy is faked; no rosbridge)."""

from __future__ import annotations

import math

import pytest

import pib_sdk.telemetry as telemetry_module
from conftest import patch_roslibpy
from pib_sdk.telemetry import Telemetry, stable_joint_key


@pytest.fixture
def fake_roslibpy(monkeypatch):
    return patch_roslibpy(monkeypatch, telemetry_module)


def _diagnostic_status(motor_name: str, current_ma: int) -> dict:
    return {
        "level": 0,
        "name": motor_name,
        "message": "",
        "values": [{"key": motor_name, "value": str(current_ma)}],
    }


def _joint_state(positions: dict[str, float], **extra) -> dict:
    message = {"name": list(positions), "position": list(positions.values())}
    message.update(extra)
    return message


def test_subscribes_to_joint_states_instead_of_the_position_service(fake_roslibpy):
    topics, services = fake_roslibpy
    Telemetry(host="localhost")

    assert "joint_states" in topics
    assert "get_joint_position" not in services


def test_get_position_rad_reads_the_cached_radians(fake_roslibpy):
    topics, _services = fake_roslibpy
    telemetry = Telemetry(host="localhost")

    topics["joint_states"].publish_fake(_joint_state({"dof_elbow_right": 0.7853981633974483}))

    assert telemetry.get_position_rad("elbow_right") == pytest.approx(math.pi / 4)


def test_get_position_rad_accepts_dof_and_stable_names(fake_roslibpy):
    topics, _services = fake_roslibpy
    telemetry = Telemetry(host="localhost")
    topics["joint_states"].publish_fake(_joint_state({"dof_wrist_right": -0.2}))

    assert telemetry.get_position_rad("wrist_right") == -0.2
    assert telemetry.get_position_rad("dof_wrist_right") == -0.2


def test_get_position_rad_raises_on_unknown_joint(fake_roslibpy):
    telemetry = Telemetry(host="localhost")

    with pytest.raises(ValueError, match="bogus"):
        telemetry.get_position_rad("bogus")


def test_get_position_rad_raises_on_unknown_dof_joint(fake_roslibpy):
    telemetry = Telemetry(host="localhost")

    with pytest.raises(ValueError, match="dof_not_a_joint"):
        telemetry.get_position_rad("dof_not_a_joint")


def test_get_position_rad_times_out_before_the_first_message(fake_roslibpy):
    telemetry = Telemetry(host="localhost")

    with pytest.raises(TimeoutError, match="elbow_right"):
        telemetry.get_position_rad("elbow_right", timeout=0.05)


def test_get_position_rad_waits_for_a_joint_that_appears_later(fake_roslibpy):
    topics, _services = fake_roslibpy
    telemetry = Telemetry(host="localhost")

    topics["joint_states"].publish_fake(_joint_state({"dof_elbow_right": 0.1}))
    topics["joint_states"].publish_fake(_joint_state({"dof_elbow_right": 0.2}))

    assert telemetry.get_position_rad("elbow_right") == 0.2


def test_get_position_deg_converts_the_radian_cache(fake_roslibpy):
    topics, _services = fake_roslibpy
    telemetry = Telemetry(host="localhost")
    topics["joint_states"].publish_fake(_joint_state({"dof_elbow_right": math.pi / 4}))

    assert telemetry.get_position_deg("elbow_right") == pytest.approx(45.0)
    assert telemetry.get_position_deg("dof_elbow_right") == pytest.approx(45.0)


def test_get_positions_rad_batches_several_joints(fake_roslibpy):
    topics, _services = fake_roslibpy
    telemetry = Telemetry(host="localhost")
    topics["joint_states"].publish_fake(
        _joint_state({"dof_elbow_right": 0.5, "dof_wrist_right": -0.25})
    )

    result = telemetry.get_positions_rad(["elbow_right", "dof_wrist_right"])

    assert result == {"elbow_right": 0.5, "dof_wrist_right": -0.25}


def test_get_positions_deg_batches_several_joints(fake_roslibpy):
    topics, _services = fake_roslibpy
    telemetry = Telemetry(host="localhost")
    topics["joint_states"].publish_fake(
        _joint_state({"dof_elbow_right": math.pi / 2, "dof_wrist_right": -math.pi / 2})
    )

    result = telemetry.get_positions_deg(["elbow_right", "wrist_right"])

    assert result == pytest.approx({"elbow_right": 90.0, "wrist_right": -90.0})


def test_get_positions_deg_propagates_the_first_unknown_joint(fake_roslibpy):
    topics, _services = fake_roslibpy
    telemetry = Telemetry(host="localhost")
    topics["joint_states"].publish_fake(_joint_state({"dof_elbow_right": 0.0}))

    with pytest.raises(ValueError, match="bogus"):
        telemetry.get_positions_deg(["elbow_right", "bogus"])


def test_joint_states_message_ignores_unparseable_positions(fake_roslibpy):
    topics, _services = fake_roslibpy
    telemetry = Telemetry(host="localhost")

    topics["joint_states"].publish_fake(
        {"name": ["dof_elbow_right", "dof_wrist_right"], "position": ["nonsense", 0.3]}
    )

    assert telemetry.get_position_rad("wrist_right") == 0.3
    with pytest.raises(TimeoutError):
        telemetry.get_position_rad("elbow_right", timeout=0.05)


def test_joint_states_message_without_names_is_ignored(fake_roslibpy):
    topics, _services = fake_roslibpy
    telemetry = Telemetry(host="localhost")

    topics["joint_states"].publish_fake({"name": [], "position": []})
    topics["joint_states"].publish_fake({"position": [0.1]})

    with pytest.raises(TimeoutError):
        telemetry.get_position_rad("elbow_right", timeout=0.05)


def test_stable_joint_key_strips_only_the_urdf_prefix():
    assert stable_joint_key("dof_elbow_right") == "elbow_right"
    assert stable_joint_key("elbow_right") == "elbow_right"


def test_position_and_current_caches_are_independent(fake_roslibpy):
    topics, _services = fake_roslibpy
    telemetry = Telemetry(host="localhost")

    topics["motor_current"].publish_fake(_diagnostic_status("elbow_right", 1234))
    topics["joint_states"].publish_fake(_joint_state({"dof_elbow_right": 0.4}))

    assert telemetry.get_position_rad("elbow_right") == 0.4
    assert telemetry.get_current_ma("elbow_right") == 1234


def test_get_current_ma_reads_from_the_cache_after_a_publish(fake_roslibpy):
    topics, _services = fake_roslibpy
    telemetry = Telemetry(host="localhost")

    topics["motor_current"].publish_fake(_diagnostic_status("elbow_right", 1234))

    assert telemetry.get_current_ma("elbow_right") == 1234


def test_get_current_ma_times_out_for_a_motor_never_seen(fake_roslibpy):
    telemetry = Telemetry(host="localhost")

    with pytest.raises(TimeoutError, match="elbow_right"):
        telemetry.get_current_ma("elbow_right", timeout=0.05)


def test_subscribe_current_streams_readings_until_unsubscribed(fake_roslibpy):
    topics, _services = fake_roslibpy
    telemetry = Telemetry(host="localhost")
    received: list[tuple[str, int]] = []

    def _on_current(motor_name, current_ma):
        received.append((motor_name, current_ma))

    telemetry.subscribe_current(_on_current)
    topics["motor_current"].publish_fake(_diagnostic_status("wrist_left", 42))
    topics["motor_current"].publish_fake(_diagnostic_status("wrist_left", 43))

    telemetry.unsubscribe_current(_on_current)
    topics["motor_current"].publish_fake(_diagnostic_status("wrist_left", 44))

    assert received == [("wrist_left", 42), ("wrist_left", 43)]
    assert telemetry.get_current_ma("wrist_left") == 44  # cache still updates either way


def test_on_motor_current_ignores_malformed_messages(fake_roslibpy):
    topics, _services = fake_roslibpy
    telemetry = Telemetry(host="localhost")

    topics["motor_current"].publish_fake({"name": "x", "values": []})
    topics["motor_current"].publish_fake({"values": [{"key": "x", "value": "1"}]})

    with pytest.raises(TimeoutError):
        telemetry.get_current_ma("x", timeout=0.05)
