"""Boundary checks for the control owner, sensor cache and independent rest evidence."""
from dataclasses import replace
from types import SimpleNamespace

import pytest

from so101_arm_bridge import policy_io, robot_runtime, sil_protocol, whole_body_sil
from so101_arm_bridge.observation_state import RestMonitor, SensorBuffer, motor_timestamp
from so101_arm_bridge.policy_io import Action, PolicyMailbox, Ticket
from so101_arm_bridge.wire import ProtocolError
from tools.lib.sil_build import ControllerMode


def test_legacy_import_paths_refer_to_identical_classes():
    for name in ("Action", "Observation", "SensorFrame", "Ticket"):
        assert getattr(robot_runtime, name) is getattr(policy_io, name)
    assert whole_body_sil.Status is sil_protocol.Status
    assert whole_body_sil.encode is sil_protocol.encode


def test_mailbox_does_not_discard_newer_inference_during_admission():
    mailbox = PolicyMailbox()
    ticket = Ticket("session", 1, 2, 0, 1, 100, 400)
    newer = replace(ticket, sample=2)
    for t in (ticket, newer):
        mailbox.publish(SimpleNamespace(ticket=t))

    def hold(t):
        return Action(t, "lift", [[.2]])

    accepted = mailbox.check(hold(ticket))
    assert mailbox.post(hold(newer))
    mailbox.accept(accepted)
    assert not mailbox.post(hold(ticket))
    assert mailbox.take() == hold(newer)
    assert mailbox.take() is None
    mailbox.invalidate()
    assert not mailbox.post(hold(newer))
    with pytest.raises(ProtocolError):
        mailbox.latest()


def test_snapshot_and_time_watermark_outlive_cache_expiry():
    frames = SensorBuffer({"lidar": 300})
    frames.receive(100, {"lidar": (80, "scan"), "rgbd": (100, "image")})
    frozen = frames.snapshot()
    assert frames.deadline(100) == 380
    assert frames.expire(299) == []
    assert frames.expire(300) == ["rgbd"]
    assert frames.expired_by(380) == ["lidar"]
    assert frames.expire(380) == ["lidar"]
    assert frames.missing() == ["lidar"] and not frames.snapshot()
    assert frozen["rgbd"].payload == "image"
    with pytest.raises(ProtocolError, match="reordered"):
        frames.receive(400, {"lidar": (80, "old")})


def test_motor_times_round_toward_oldest_possible_measurement():
    sample = SimpleNamespace(status=SimpleNamespace(now=100),
                             axes=[SimpleNamespace(age_us=1), SimpleNamespace(age_us=19001)])
    assert motor_timestamp(sample, 120) == 80
    with pytest.raises(ProtocolError, match="stale"):
        motor_timestamp(sample, 121)


def test_repeat_and_skipped_sweeps_cannot_accumulate_rest_evidence():
    tracker = RestMonitor()
    target = whole_body_sil.START
    axes = [SimpleNamespace(moving=0, speed=0, position=2048) for _ in target]

    def observe(index, measured=target):
        snap = SimpleNamespace(sweep=index, axes=axes, status=SimpleNamespace(applied=20))
        return tracker.update(snap, measured, target, target)

    for sweep in (1, 2, 3, 4, 5, 5, 7, 8, 9, 10, 11):
        assert observe(sweep) == (False, False)
    assert observe(12) == (True, True)
    assert observe(13, (.06, *target[1:])) == (False, True)
    axes[14].position += 1
    assert observe(14) == (False, False)


@pytest.mark.parametrize("name,suffix", [("standard", ""), ("parity", "_parity"), ("damped", "_damped")])
def test_native_and_arm_locations_use_the_same_variant(name, suffix):
    mode = ControllerMode(name)
    assert mode.library.parent.name == "sil" + suffix
    assert mode.image.parent.name == "sil_arm" + suffix
    assert mode.parity == (name == "parity")
    assert mode.damped == (name == "damped")
