"""Regression cases for the native G474 register path. No serial devices."""
from pathlib import Path
import struct
import subprocess

import pytest

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.whole_body_sil import ARM, FULL, START, WholeBodyLab
from so101_arm_bridge.wire import ProtocolError
from tools.lib.feedback_bus import RegisterBus, signed


ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="session")
def register_library(tmp_path_factory):
    build = tmp_path_factory.mktemp("register_safety")
    subprocess.run(["cmake", "-S", str(ROOT/"firmware/whole_body_sil"), "-B", str(build)],
                   check=True)
    subprocess.run(["cmake", "--build", str(build), "--parallel", "2"], check=True)
    return build/"libwhole_body_sil.so"


@pytest.fixture
def lab(register_library):
    return WholeBodyLab(load_profile(ROOT/"config/robot/g474_orin.json"), register_library,
                        ROOT/"config/home_assistant/s4_base.nominal.json",
                        motor_bus=RegisterBus(), events=[])


def last_write(lab):
    return next(e[2] for e in reversed(lab.events) if e[0] == "sts")


def drive_stop_only(lab):
    packet = last_write(lab)
    assert len(packet) == 20
    assert lab.plant.decode_goals(packet) == dict.fromkeys(range(14, 18), 0)


def test_mid_sweep_stop_never_replays_earlier_positions(lab):
    lab.arm()
    target = list(START)
    target[0] = .030
    lab.batch([(40, target)], 100).checked()
    lab.advance(10)
    stopped_at = lab.plant.values[0]
    assert 0 < stopped_at < 30000 and lab.read().measured[0] == 0
    ack = lab.stop().checked()
    assert ack.state == "STOP_LATCHED" and not ack.stop_confirmed and not ack.queued

    # The sweep ending at 40 ms includes pre-STOP samples. The first entirely
    # post-STOP sweep ends at 60 ms, after the corresponding write window.
    for _ in range(6):
        lab.advance(5)
        drive_stop_only(lab)
        assert lab.plant.values[0] == stopped_at
        assert not lab.read().stop_confirmed
    lab.advance(5)
    assert lab.plant.decode_goals(last_write(lab))[0] == stopped_at

    # Later external deflection must not move the previously latched target.
    lab.plant.stuck.add(0)
    lab.plant.values[0] += 35000
    lab.advance(20)
    assert lab.read().measured[0] != stopped_at
    assert lab.plant.decode_goals(last_write(lab))[0] == stopped_at
    lab.plant.stuck.clear()
    lab.advance(80)
    assert lab.plant.values[0] == stopped_at and lab.read().stop_confirmed


@pytest.mark.parametrize("address,change", [
    ((0, 10), (10, 1)),   # lift moving, even with zero speed
    ((0, 10), (2, 1)),    # lift speed, even with moving flag clear
    ((1, 11), (3, 129)),  # negative roll speed, second bus
    ((0, 6), (10, 1)),    # moving gripper
])
def test_arm_requires_stationary_motors(lab, address, change):
    lab.motor_bus.inject[address] = change
    lab.advance(20)
    assert lab.snapshot().checked().mask == FULL
    assert lab.request(ARM, lab.identity()).result == "FEEDBACK"
    assert lab.read().state == "READY" and lab.plant.writes == 0
    lab.advance(20)
    assert lab.arm().state == "ACTIVE"


def test_motion_in_unpublished_sweep_already_blocks_arm(lab):
    lab.motor_bus.inject[(0, 10)] = (10, 1)
    before = lab.snapshot()
    lab.advance(15)
    assert lab.snapshot().sweep == before.sweep
    assert lab.request(ARM, lab.identity()).result == "FEEDBACK"


def test_feedback_loss_after_confirmed_stop_revokes_confirmation_and_latches(lab):
    lab.arm()
    lab.stop().checked()
    lab.advance(40)
    assert lab.read().stop_confirmed
    lab.motor_bus.inject[(0, 7)] = "drop"
    lab.advance(5)
    failure = lab.read()
    assert (failure.state, failure.fault, failure.present) == ("FAULT", "FEEDBACK", 0)
    assert not failure.stop_confirmed
    lab.advance(5)
    drive_stop_only(lab)
    lab.advance(70)
    assert lab.snapshot().mask == FULL  # physical reads recovered
    assert lab.stop().fault == "FEEDBACK" and lab.read().state == "FAULT"
    assert lab.request(ARM, lab.identity()).result == "WRONG_STATE"


def pending_completion(lab):
    lab.advance(5, feedback=False)
    plan = lab.controller.plan()
    assert plan and not lab.controller.plan()
    return lab.motor_bus.exchange(plan, lab.plant, lab.now)


def test_foreign_token_leaves_pending_read_intact_and_valid_completion_is_single_use(lab):
    raw = pending_completion(lab)
    assert not lab.controller.complete(struct.pack("<I", lab.now-5) + raw[4:])
    assert lab.request(ARM, lab.identity()).result == "FEEDBACK"
    assert lab.controller.complete(raw)
    assert not lab.controller.complete(raw)
    lab.advance(15)
    assert lab.snapshot().checked().sweep == 2


@pytest.mark.parametrize("damage", ["truncate", "trailing", "wrong_slot"])
def test_malformed_matching_callback_consumes_token_and_cancels_motion(lab, damage):
    lab.arm()
    lab.batch([(60, START)], 100).checked()
    raw = pending_completion(lab)
    damaged = {"truncate": raw[:-1], "trailing": raw+b"\0",
               "wrong_slot": raw[:5]+b"\x03"+raw[6:]}[damage]
    assert not lab.controller.complete(damaged)
    assert not lab.controller.complete(raw)
    ack = lab.read()
    assert (ack.state, ack.fault, ack.queued) == ("FAULT", "FEEDBACK", 0)
    lab.advance(5)
    drive_stop_only(lab)


def test_missing_collection_cancels_queue_and_rejects_late_callback(lab):
    lab.arm()
    target = list(START)
    target[17] += .002
    lab.batch([(60, target)], 100).checked()
    old = pending_completion(lab)
    assert lab.read().queued == 1 and lab.plant.last_speeds[-1] > 0
    current = pending_completion(lab)  # next tick retires the missing callback
    drive_stop_only(lab)
    status = lab.read()
    assert (status.state, status.fault, status.queued) == ("FAULT", "FEEDBACK", 0)
    assert not status.stop_confirmed and not lab.controller.complete(old)
    assert lab.controller.complete(current)
    lab.advance(20)
    assert lab.read().fault == "FEEDBACK"


def test_direct_feedback_cannot_impersonate_registers_or_confirm_stop(lab):
    lab.arm()
    lab.stop()
    before = lab.snapshot()
    fake = list(before.status.measured)
    fake[0] += 10000
    for _ in range(2):
        lab.advance(5)
        lab.controller.feedback(fake, FULL)
        lab.controller.feedback(fake, 0)
    after = lab.snapshot()
    assert after.sweep == before.sweep and after.status.age == 10
    assert after.status.measured == before.status.measured and after.status.present == FULL
    assert after.status.state == "STOP_LATCHED" and not after.status.stop_confirmed


@pytest.mark.parametrize("current", [511, -511, 512, -512, 32767])
def test_phase_current_boundary_both_signs(lab, current):
    def source(plant, i, now):
        raw = lab.motor_bus.raw(plant, i, now)
        return raw[:13] + struct.pack("<H", signed(current)) if i == 0 else raw

    lab.motor_bus.source = source
    lab.advance(20)
    snapshot = lab.snapshot()
    axis = snapshot.axes[0]
    assert axis.current == current and axis.current_ma == current*6.5
    if abs(current) <= 511:
        assert snapshot.checked().mask == FULL and axis.code == 0
        assert lab.arm().state == "ACTIVE"
    else:
        assert axis.code == 5 and not (snapshot.mask & 1)
        assert snapshot.status.fault == "FEEDBACK"
        with pytest.raises(ProtocolError):
            snapshot.checked()
        assert lab.request(ARM, lab.identity()).result == "WRONG_STATE"


def test_new_motion_revokes_confirmation_before_sweep_publication(lab):
    lab.arm()
    lab.stop()
    lab.advance(60)
    assert lab.read().stop_confirmed
    lab.motor_bus.inject[0,7] = (10,1)
    lab.advance(5)
    assert not lab.read().stop_confirmed


def test_guard_requires_same_wheel_on_consecutive_reads(lab):
    lab.arm()
    lab.motor_bus.inject[0,7] = (2,35)
    lab.advance(20)
    lab.motor_bus.inject[0,8] = (2,35)
    lab.advance(20)
    assert lab.read().state == "ACTIVE"
    lab.motor_bus.inject[0,8] = (2,35)
    lab.advance(5)
    assert lab.read().fault == "TRACKING"
    lab.advance(5)
    drive_stop_only(lab)
