"""Host-side TLM1 contract, including well-framed faults and damaged packets."""
from dataclasses import replace
from pathlib import Path
import struct

import pytest

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.motor_feedback import REQUEST, parse_snapshot
from so101_arm_bridge.whole_body_sil import FULL, RESPONSE, Status, encode
from so101_arm_bridge.wire import ProtocolError, cobs_decode, cobs_encode


PROFILE = load_profile(Path(__file__).resolve().parents[1] / "config/robot/g474_orin.json")
SEQUENCE = 510
BOOT, SESSION, EPOCH = 40, 12, 4


def registers(i):
    # 56 position, 58 speed, 60 load, 62 voltage, 63 temperature, 64 reserved,
    # 65 error, 66 moving, 67 goal, 69 current. Differentiate both buses.
    return struct.pack("<HHHBBBBBHH", 2048+i, 0x8007, 0x400+1000, 119, 51,
                       0xaa, 0, 1, 0x1234, 0x8000+1+i)


def make(*, sent=100, sweep=9, mask=FULL, present=FULL, status_age=1,
         state=2, fault=0, seq=SEQUENCE, tag=b"TLM1", changes=None, profile=PROFILE):
    compact = struct.pack("<4B7I18iI", 0, state, fault, 0, profile.crc32, BOOT, SESSION,
                          EPOCH, 40, present, status_age, *range(18), 0)
    payload = compact + struct.pack("<4sII", tag, sweep, mask)
    for i, axis in enumerate(profile.axes):
        fields = dict(bus=axis.bus, motor_id=axis.motor_id, code=0, packet_error=0,
                      age_us=2000+i*100, raw=registers(i))
        fields.update((changes or {}).get(i, {}))
        payload += struct.pack("<BBBBH15s", *fields.values())
    assert len(payload) == 498
    return encode(RESPONSE, seq, sent, payload)


def parse(packet, *, profile=PROFILE, now=105, **overrides):
    expected = dict(boot=BOOT, session=SESSION, epoch=EPOCH)
    expected.update(overrides)
    return parse_snapshot(packet, SEQUENCE, profile, now=now, **expected)


def test_registers_and_timestamps_are_distinct_from_logical_state():
    assert REQUEST == b"TLM1"
    snapshot = parse(make())
    assert snapshot.checked() is snapshot
    assert isinstance(snapshot.status, Status)
    assert snapshot.status.measured == tuple(range(18))
    assert (snapshot.mask, snapshot.sweep, snapshot.transit_ms) == (FULL, 9, 5)
    a = snapshot.axes[1]
    assert (a.bus, a.motor_id, a.code, a.raw, a.age_us) == (0, 2, 0, registers(1), 2100)
    assert (a.position, a.speed, a.load) == (2049, -7, -1000)
    assert (a.temperature_c, a.voltage_v, a.error, a.packet_error, a.moving) == (51, 11.9, 0, 0, 1)
    assert (a.current, a.current_ma) == (-2, -13)
    assert (snapshot.axes[3].motor_id, snapshot.axes[10].motor_id) == (11, 11)
    assert snapshot.grasp().position == (2054, 2049, 2050, 2052)
    assert snapshot.grasp(1).current == (-14, -9, -10, -12)
    assert snapshot.grasp().t_ms == 97 and snapshot.grasp(1).t_ms == 96


@pytest.mark.parametrize("change", [{"boot":41}, {"session":1}, {"epoch":5},
                                    {"profile":replace(PROFILE, crc32=0)}, {"now":99}])
def test_identity_and_clock_are_bound_to_request(change):
    with pytest.raises(ProtocolError):
        parse(make(), **change)


def test_reject_corruption_wrong_envelope_length_and_compact_response():
    valid = make()
    corrupt = bytearray(cobs_decode(valid[:-1]))
    corrupt[-5] ^= 1
    for packet in (valid[:-1], valid+valid, b"", b"\x03\x01\0", make(seq=1),
                   cobs_encode(corrupt)+b"\0", make(tag=b"TLM2"), make(mask=FULL+1),
                   make(present=FULL+1), encode(RESPONSE, SEQUENCE, 100, bytes(108)),
                   encode(48, SEQUENCE, 100, bytes(498))):
        with pytest.raises(ProtocolError):
            parse(packet)
    with pytest.raises(ProtocolError):
        Status.parse(valid, SEQUENCE)


@pytest.mark.parametrize("code", range(1, 8))
def test_diagnostic_records_survive_but_cannot_reach_the_observer(code):
    changes = {1:dict(code=code, age_us=65535, raw=bytes(15), packet_error=4 if code==4 else 0)}
    s = parse(make(changes=changes, mask=FULL ^ 2))
    assert s.axes[1].code == code and s.mask != s.status.present
    assert s.axes[1].packet_error == (4 if code==4 else 0)
    with pytest.raises(ProtocolError):
        s.checked()
    with pytest.raises(ProtocolError):
        s.grasp(bus=1)  # Other bus still complete but this is not a healthy snapshot.


@pytest.mark.parametrize("bad", [{"sweep":0}, {"state":4,"fault":12}, {"state":0},
                                 {"present":FULL ^ 1}, {"status_age":36}])
def test_refuse_unpublished_incomplete_faulted_and_stale_snapshots(bad):
    with pytest.raises(ProtocolError):
        parse(make(**bad)).checked()


@pytest.mark.parametrize("field", [dict(bus=1), dict(motor_id=11), dict(packet_error=1),
                                   dict(code=8), dict(code=2)])
def test_reject_inconsistent_axis_envelopes(field):
    with pytest.raises(ProtocolError):
        parse(make(changes={0:field}))
    with pytest.raises(ProtocolError):
        parse(make(mask=FULL ^ 1))


@pytest.mark.parametrize("index,value", [(1,16), (1,128), (5,8), (4,233), (6,89), (6,136),
                                         (7,71), (9,8), (10,2)])
def test_invalid_registers_cannot_be_reported_as_good(index,value):
    raw = bytearray(registers(0))
    raw[index] = value
    with pytest.raises(ProtocolError):
        parse(make(changes={0:{"raw":raw}}))
    diagnostic = parse(make(mask=FULL ^ 1, changes={0:{"raw":raw, "code":5}}))
    assert diagnostic.axes[0].raw == raw
    with pytest.raises(ProtocolError):
        diagnostic.checked()


def test_age_includes_transit_saturation_and_clock_rollover():
    assert parse(make(changes={0:dict(age_us=35000)})).checked()
    for age in (35001,65535):
        with pytest.raises(ProtocolError):
            parse(make(changes={0:dict(age_us=age)})).checked()
    assert parse(make(sent=0xfffffffe), now=1).checked().transit_ms == 3
    assert parse(make(sent=2), now=2).grasp().t_ms == 0xffffffff
    with pytest.raises(ProtocolError):
        parse(make(), now=145).checked()


def test_grasp_requires_synchronized_role_correct_group():
    assert parse(make(changes={6:dict(age_us=6100)})).grasp()
    s = parse(make(changes={6:dict(age_us=6101)})).checked()
    with pytest.raises(ProtocolError):
        s.grasp()
    assert s.grasp(1)
    with pytest.raises(ProtocolError):
        s.grasp(2)
    axes = list(PROFILE.axes)
    axes[1], axes[2] = replace(axes[1],motor_id=3), replace(axes[2],motor_id=2)
    other = replace(PROFILE, axes=tuple(axes))
    remapped = parse(make(profile=other),profile=other).checked()
    with pytest.raises(ProtocolError):
        remapped.grasp(0)


def test_host_stream_fragments_coalescing_and_recovery():
    from so101_arm_bridge.motor_feedback import ReplyStream
    reader = ReplyStream()
    first,second = make(),make(seq=SEQUENCE+1)
    for byte in first[:-1]:
        assert not reader.feed(bytes([byte]))
    assert reader.feed(first[-1:]+second+b"\x00")==[first,second]
    assert reader.feed(b"x"*10000+first+second)==[second]
    assert reader.overflow==1 and not reader.discarding
    assert parse(reader.feed(first)[0]).checked().sweep==9


def test_untrusted_host_current_word_is_rejected_even_with_good_crc():
    data = registers(0)[:13]+struct.pack("<H",512)
    with pytest.raises(ProtocolError):
        parse(make(changes={0:dict(raw=data)}))
