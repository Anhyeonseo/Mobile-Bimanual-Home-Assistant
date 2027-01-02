"""Exercise the Jetson codec, native C core and virtual STS buses together."""

from pathlib import Path
import struct
import subprocess

import pytest

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.whole_body_sil import (
    ARM, BATCH, FULL, GET_STATE, HEARTBEAT, IDENTITY, SAMPLE, START, STOP,
    Status, WholeBodyLab, encode, inventory,
)
from so101_arm_bridge.wire import CRC, ProtocolError, cobs_decode, cobs_encode, crc32c


ROOT = Path(__file__).resolve().parents[1]
GEOMETRY = ROOT / "config/home_assistant/s4_base.nominal.json"


@pytest.fixture(scope="session")
def library(tmp_path_factory):
    build = tmp_path_factory.mktemp("whole_body_sil")
    subprocess.run(["cmake", "-S", str(ROOT / "firmware/whole_body_sil"), "-B", str(build)],
                   check=True)
    subprocess.run(["cmake", "--build", str(build), "--parallel", "2"], check=True)
    subprocess.run(["ctest", "--output-on-failure"], cwd=build, check=True)
    return build / "libwhole_body_sil.so"


@pytest.fixture(scope="session")
def profile():
    return load_profile(ROOT / "config/robot/g474_orin.json")


@pytest.fixture
def lab(profile, library):
    return WholeBodyLab(profile, library, GEOMETRY)


def point(index, value):
    row = list(START)
    row[index] = value
    return row


def raw_batch(lab, axis, value, at=20, deadline=90):
    row = list(lab.plant.to_wire(START))
    row[axis] = value
    return lab.identity() + struct.pack("<4I", deadline, 1, 0, 0) + SAMPLE.pack(at, *row)


@pytest.mark.parametrize("issue", ["missing", "duplicate", "bus", "mode", "model", "boot"])
def test_wrong_inventory_never_generates_packets(profile, library, issue):
    slots = inventory(profile)
    if issue == "missing":
        slots.pop()
    elif issue == "duplicate":
        slots[4] = slots[14]
    elif issue != "boot":
        i = {"bus": 0, "mode": 2, "model": 3}[issue]
        bad = list(slots[4])
        bad[i] ^= 1
        slots[4] = tuple(bad)
    lab = WholeBodyLab(profile, library, GEOMETRY, slots=slots, boot=0 if issue == "boot" else 1)
    assert lab.read().fault == "INVENTORY"
    with pytest.raises(ProtocolError):
        lab.arm()
    lab.advance(20)
    assert lab.plant.writes == 0


def test_physical_scan_order_is_independent_of_command_order(profile, library):
    lab = WholeBodyLab(profile, library, GEOMETRY, slots=reversed(inventory(profile)))
    assert lab.read().state == "READY"
    lab.advance(5)
    assert not lab.plant.writes
    lab.arm()
    row = list(START)
    row[3], row[10], row[6], row[13] = .028, -.027, .023, .027
    row[14:18] = [.01, -.006, .015, .201]
    assert lab.batch([(25, row)], 90).checked().queued == 1
    lab.advance(20)
    status = lab.read().checked()
    assert status.applied == 25 and status.queued == 0 and status.present == FULL
    expected = lab.plant.to_wire(row)
    assert status.measured[:14] == pytest.approx(expected[:14], abs=770)
    assert status.measured[14:17] == expected[14:17]
    assert 200000 < status.measured[17] <= 201000
    assert lab.plant.pose != (0., 0., 0.)


def test_stale_and_nonstationary_initial_feedback_refuses_arm(lab):
    lab.advance(65, feedback=False)
    assert lab.request(ARM, lab.identity()).result == "FEEDBACK"
    lab.plant.values[15] = 1
    lab.feedback()
    assert lab.request(ARM, lab.identity()).result == "FEEDBACK"
    assert lab.read().state == "READY" and lab.plant.writes == 0


@pytest.mark.parametrize("loss", ["partial", "invalid", "stale"])
def test_missing_feedback_latches_and_cancels_future_motion(lab, loss):
    lab.arm()
    lab.batch([(80, point(4, .08))], 150).checked()
    if loss == "stale":
        lab.advance(60, feedback=False)
        assert lab.read().state == "ACTIVE"
        lab.advance(5, feedback=False)
    elif loss == "invalid":
        lab.plant.values[17] = -1
        lab.feedback()
    else:
        lab.feedback(FULL ^ (1 << 11))
    status = lab.read()
    assert (status.state, status.fault, status.queued) == ("FAULT", "FEEDBACK", 0)
    assert not status.stop_confirmed
    assert lab.stop().fault == "FEEDBACK"
    assert lab.request(ARM, lab.identity()).result == "WRONG_STATE"


def test_stuck_joint_freezes_measured_position_once_released(lab):
    lab.arm()
    lab.plant.stuck.add(4)
    lab.batch([(95, point(4, .14))], 150).checked()
    lab.advance(90)
    assert lab.read().fault == "TRACKING"
    lab.plant.stuck.clear()
    lab.advance(20)
    assert lab.read().measured[4] == 0
    assert lab.read().stop_confirmed


def test_stuck_wheel_tracking_grace_and_fault(lab):
    lab.arm()
    lab.plant.stuck.add(14)
    lab.request(BATCH, raw_batch(lab, 14, -200)).checked()
    lab.advance(15)
    for _ in range(5):
        lab.feedback()  # Duplicate samples within a tick must not exhaust the grace period.
    assert lab.read().state == "ACTIVE"
    lab.advance(5)
    assert lab.read().fault == "TRACKING"
    lab.advance(5)
    assert lab.plant.last_speeds == (0, 0, 0, 0)


def test_stop_needs_new_stable_samples_and_expires(lab):
    lab.arm()
    lab.request(BATCH, raw_batch(lab, 15, 200)).checked()
    lab.advance(20)
    assert lab.read().measured[15] == 200
    stopped = lab.stop()
    assert stopped.state == "STOP_LATCHED" and not stopped.stop_confirmed
    lab.plant.stuck.add(15)
    lab.advance(30)
    assert not lab.read().stop_confirmed
    assert lab.plant.last_speeds == (0, 0, 0, 0)
    lab.plant.stuck.clear()
    lab.advance(25)
    lab.feedback()
    assert not lab.read().stop_confirmed
    lab.advance(5)
    assert lab.read().stop_confirmed
    lab.advance(65, feedback=False)
    assert not lab.read().stop_confirmed
    assert lab.request(ARM, lab.identity()).result == "WRONG_STATE"


def test_motion_invalidates_stop_confirmation_even_within_same_tick(lab):
    lab.arm()
    lab.stop()
    lab.advance(20)
    assert lab.read().stop_confirmed
    lab.plant.values[14] = 5
    lab.feedback()
    assert not lab.read().stop_confirmed


def test_fragmented_and_coalesced_frames_never_drop_stop_or_next_prefix(lab):
    lab.arm()
    query = encode(GET_STATE, 51, lab.now)
    stop = encode(STOP, 52, lab.now)
    following = encode(GET_STATE, 53, lab.now)
    assert not lab.exchange(query[:4])
    assert not lab.exchange(query[4:-1])
    reply = lab.exchange(query[-1:] + stop + following[:7])
    assert Status.parse(reply, 52).state == "STOP_LATCHED"
    assert Status.parse(lab.exchange(following[7:]), 53).state == "STOP_LATCHED"


def test_bad_crc_cannot_arm_and_parser_resynchronizes(lab):
    frame = encode(ARM, 2, 0, lab.identity())
    decoded = bytearray(cobs_decode(frame[:-1]))
    decoded[-1] ^= 1
    assert not lab.exchange(cobs_encode(decoded) + b"\0")
    assert lab.read().state == "READY"
    assert not lab.exchange(b"X" * 600 + b"\0")
    assert lab.arm().state == "ACTIVE"


def test_legacy_version_is_rejected_even_with_valid_crc(lab):
    frame = encode(ARM, 2, 0, lab.identity())
    body = bytearray(cobs_decode(frame[:-1])[:-CRC.size])
    body[2] = 2
    assert not lab.exchange(cobs_encode(body + CRC.pack(crc32c(body))) + b"\0")
    assert lab.read().state == "READY"


@pytest.mark.parametrize("offset,value", [(20, 0), (20, 2), (20, 7), (24, 1), (28, 1)])
def test_malformed_batch_count_or_reserved_word_has_no_effect(lab, offset, value):
    lab.arm()
    payload = bytearray(raw_batch(lab, 4, 20000))
    struct.pack_into("<I", payload, offset, value)
    rejected = lab.request(BATCH, bytes(payload))
    assert (rejected.result, rejected.queued, rejected.state) == ("FORMAT", 0, "ACTIVE")


def test_idle_reads_do_not_reset_command_watchdog(lab):
    lab.arm()
    lab.request(BATCH, raw_batch(lab, 14, 100, deadline=400)).checked()
    lab.advance(95)
    assert lab.read().state == "ACTIVE" and lab.plant.last_speeds[0] == 100
    lab.advance(5)
    assert lab.read().fault == "WATCHDOG"
    assert lab.plant.last_speeds == (0, 0, 0, 0)


@pytest.mark.parametrize("field,reason", [(0, "IDENTITY"), (1, "IDENTITY"),
                                           (2, "IDENTITY"), (3, "PROFILE")])
def test_wrong_owner_or_profile_never_renews_watchdog(lab, field, reason):
    lab.arm()
    lab.batch([(20, START)], 200).checked()
    lab.advance(80)
    fields = list(IDENTITY.unpack(lab.identity()))
    fields[field] += 1
    assert lab.request(HEARTBEAT, IDENTITY.pack(*fields)).result == reason
    lab.advance(20)
    assert lab.read().fault == "WATCHDOG"


def test_replayed_and_future_commands_do_not_consume_a_valid_sequence(lab):
    lab.arm()
    data = raw_batch(lab, 0, 10000)
    for seq, sent, result in ((2, 0, "ORDER"), (3, 5, "TIME"), (3, 0, "OK"), (3, 0, "ORDER")):
        assert Status.parse(lab.exchange(encode(BATCH, seq, sent, data)), seq).result == result
    assert lab.read().queued == 1


def test_max_batch_needs_heartbeat_but_heartbeat_cannot_extend_deadline(lab):
    lab.arm()
    points = [(20*i, point(4, .01*i)) for i in range(1, 7)]
    assert lab.batch(points, 145).checked().queued == 6
    lab.advance(90)
    assert lab.request(HEARTBEAT, lab.identity()).checked().queued == 2
    lab.advance(50)
    status = lab.read().checked()
    assert status.applied == 120 and status.queued == 0
    assert status.measured[4] == pytest.approx(60000, abs=770)
    lab.advance(5)
    assert lab.read().fault == "WATCHDOG"


@pytest.mark.parametrize("at,deadline", [(15, 90), (21, 90), (20, 20), (30, 30),
                                        (30, 25), (20, 401), (100, 150)])
def test_invalid_lead_alignment_and_deadline(lab, at, deadline):
    lab.arm()
    assert lab.batch([(at, START)], deadline).result == "TIME"
    assert lab.read().queued == 0


@pytest.mark.parametrize("axis,value,reason", [
    (0, 30001, "RATE"), (6, 544001, "RATE"), (14, -201, "RATE"), (17, 201601, "RATE"),
    (11, -1500001, "RANGE"), (13, 1000001, "RANGE"), (16, -401, "RANGE"), (17, -1, "RANGE"),
])
def test_wire_bounds_are_enforced_independently_of_python(lab, axis, value, reason):
    lab.arm()
    assert lab.request(BATCH, raw_batch(lab, axis, value)).result == reason
    assert lab.read().queued == 0


def test_bad_second_sample_does_not_mutate_queue_or_deadline(lab):
    lab.arm()
    lab.batch([(20, point(0, .03))], 65).checked()
    bad = lab.batch([(40, point(0, .06)), (60, point(0, .091))], 200)
    assert (bad.result, bad.queued) == ("RATE", 1)
    lab.advance(60)
    status = lab.read().checked()
    assert status.applied == 20 and status.measured[0] == pytest.approx(30000, abs=770)
    lab.advance(5)
    assert lab.read().fault == "WATCHDOG"


def test_queue_full_preserves_previously_accepted_samples(lab):
    lab.arm()
    points = [(20+i*5, START) for i in range(17)]
    for start in (0, 6, 12):
        lab.batch(points[start:min(start+6, 16)], 180).checked()
    rejected = lab.batch(points[16:], 180)
    assert (rejected.result, rejected.queued) == ("QUEUE", 16)
    lab.advance(95)
    assert (lab.read().applied, lab.read().queued) == (95, 0)


def test_encoder_quantization_stays_inside_valid_endpoints(lab):
    lab.arm()
    for step in range(1, 61):
        target = list(START)
        target[0], target[7] = step / 40, -step / 40
        target[6] = target[13] = .025 + .025 * (step / 60)
        lab.batch([(lab.now + 20, target)], lab.now + 80).checked()
        lab.advance(20)
        state = lab.read().checked()
    measured = lab.plant.to_si(state.measured)
    assert 1.498 < measured[0] <= 1.5
    assert -1.5 <= measured[7] < -1.498
    for jaw in (6, 13):
        assert .0499 < measured[jaw] <= .05


def test_full_policy_switch_and_fault_suite(profile, library):
    from collections import Counter
    from tools.lib.whole_body_validation import validate

    report = validate(profile, library, GEOMETRY)
    assert len(report["checks"]) == 5
    assert all(c["passed"] for c in report["checks"]), report["checks"]
    assert report["axis_names"][14:17] == ["base_vx", "base_vy", "base_yaw_rate"]
    trace = report["trace"]
    assert [f["t_ms"] for f in trace] == list(range(0, 8021, 20))
    assert Counter(f["kind"] for f in trace[1:-1]) == dict(whole_body=140, aloha=100, velocity=160)
    assert all(len(f["observation49"]) == 49 for f in trace[1:])
    assert all(f["state"] == "ACTIVE" and f["apply_ms"] == f["t_ms"] for f in trace[1:-1])
    assert trace[-1]["stop_confirmed"] and trace[-1]["state"] == "STOP_LATCHED"
    assert trace[-1]["measured"] == pytest.approx(START, abs=.001)


@pytest.mark.parametrize("start,goal", [(599700, .6), (300, 0.)])
def test_lift_never_reuses_stale_height_error(lab, start, goal):
    lab.plant.values[17] = start
    lab.feedback()
    lab.arm()
    lab.batch([(20, point(17, goal))], 90).checked()
    lab.advance(5, feedback=False)
    height = lab.plant.values[17]
    lab.advance(55, feedback=False)
    assert 0 <= height == lab.plant.values[17] <= 600000
    assert lab.plant.last_speeds[3] == 0
    lab.advance(5, feedback=False)
    assert lab.read().fault == "FEEDBACK"


@pytest.mark.parametrize("loss", ["partial", "stale", "stop"])
def test_releasing_stuck_arm_cannot_resume_old_goal(lab, loss):
    lab.arm()
    lab.plant.stuck.add(4)
    lab.batch([(60, point(4, .08))], 160).checked()
    if loss == "stale":
        lab.advance(65, feedback=False)
    else:
        lab.advance(60)
        if loss == "partial":
            lab.feedback(FULL ^ 1)
        else:
            lab.stop()
    assert lab.read().state == ("STOP_LATCHED" if loss == "stop" else "FAULT")
    lab.plant.stuck.clear()
    lab.advance(5, feedback=False)
    assert lab.plant.values[4] == 0 and lab.plant.last_speeds == (0, 0, 0, 0)
    lab.advance(30)
    assert lab.read().stop_confirmed and lab.plant.values[4] == 0


def test_inconsistent_wheel_geometry_order_fails_closed(tmp_path, profile, library):
    import json

    document = json.loads(GEOMETRY.read_text())
    document["wheels"].reverse()
    path = tmp_path / "geometry.json"
    path.write_text(json.dumps(document))
    with pytest.raises(ValueError, match="wheel IDs"):
        WholeBodyLab(profile, library, path)


@pytest.mark.parametrize("bad", ["expired", "jump"])
def test_policy_failure_stops_drive_before_mcu_deadline(lab, bad):
    from so101_arm_bridge.policy_runtime import PolicyRuntime

    lab.arm()
    policy = PolicyRuntime()
    policy.submit("whole_body", [point(14, .06)], dt_ms=20, observed_ms=0, start_ms=0,
                  now_ms=0, sequence=1, valid_until_ms=20)
    lab.step_policy(policy)
    assert any(lab.plant.last_speeds)
    if bad == "jump":
        policy.submit("whole_body", [point(0, 1.)], dt_ms=20, observed_ms=20, start_ms=20,
                      now_ms=20, sequence=2, valid_until_ms=40)
    with pytest.raises(ProtocolError):
        lab.step_policy(policy)
    assert lab.read().state == "STOP_LATCHED" and lab.now == 20
    lab.advance(30)
    assert lab.read().stop_confirmed and not any(lab.plant.last_speeds)
