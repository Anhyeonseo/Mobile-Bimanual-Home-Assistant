"""Decode v3 TLM1 feedback on the host, independent of ROS and serial I/O.

The 108-byte controller state and raw motor reads have separate validity and
age. A read can return a previously published sweep. Consumers must deduplicate
sweep numbers within a boot before treating a response as a new measurement.
"""
from __future__ import annotations

from dataclasses import dataclass
import struct

from .grasp_observer import Feedback, IDS
from .hardware_profile import HardwareProfile
from .sil_protocol import FEEDBACK, FULL, RESPONSE, VERSION, Status
from .wire import CRC, HEADER, MAGIC, ProtocolError, cobs_decode, crc32c

REQUEST = b"TLM1"
_PREFIX = struct.Struct("<4sII")
_AXIS = struct.Struct("<BBBBH15s")
_PAYLOAD = FEEDBACK.size + _PREFIX.size + 18 * _AXIS.size
_MAX_AGE_US = 40_000
_MAX_SKEW_US = 4_000
_U32 = 0xFFFFFFFF


def _signed(word: int, bit: int = 15) -> int:
    sign = 1 << bit
    magnitude = word & (sign - 1)
    return -magnitude if word & sign else magnitude


@dataclass(frozen=True)
class MotorFeedback:
    """One READ(56,15). Nonzero codes are diagnostic, never valid readings."""

    bus: int
    motor_id: int
    code: int
    packet_error: int
    age_us: int  # At MCU packet serialization. 65535 means unknown or saturated.
    raw: bytes

    @property
    def position(self) -> int:
        return _signed(int.from_bytes(self.raw[0:2], "little"))

    @property
    def speed(self) -> int:
        # Preserve counts because the speed scale depends on servo configuration.
        return _signed(int.from_bytes(self.raw[2:4], "little"))

    @property
    def load(self) -> int:
        return _signed(int.from_bytes(self.raw[4:6], "little"), 10)

    @property
    def voltage_v(self) -> float:
        return self.raw[6] / 10

    @property
    def temperature_c(self) -> int:
        return self.raw[7]

    @property
    def error(self) -> int:
        return self.raw[9]  # Register 65 is separate from the STS packet status.

    @property
    def moving(self) -> int:
        return self.raw[10]

    @property
    def current(self) -> int:
        return _signed(int.from_bytes(self.raw[13:15], "little"))

    @property
    def current_ma(self) -> float:
        return self.current * 6.5

    def plausible(self) -> bool:
        return (not self.packet_error and not self.error and
                self.raw[1] < 16 and self.moving <= 1 and  # Only 12-bit single-turn words.
                not (self.raw[5] & 0xF8) and abs(self.load) <= 1000 and
                90 <= self.raw[6] <= 135 and self.temperature_c <= 70 and abs(self.current) <= 511)


@dataclass(frozen=True)
class Snapshot:
    status: Status
    sweep: int
    mask: int
    axes: tuple[MotorFeedback, ...]
    transit_ms: int

    def checked(self) -> Snapshot:
        """Require a complete usable observation at receipt, not a motion permit."""
        self.status.checked()
        if self.status.fault != "OK" or self.status.state == "LOCKED":
            raise ProtocolError("controller fault or locked")
        if not self.sweep or self.mask != FULL or self.status.present != FULL:
            raise ProtocolError("missing or incomplete motor feedback")
        oldest_us = max(self.status.age * 1000, max(a.age_us for a in self.axes))
        if oldest_us + self.transit_ms * 1000 > _MAX_AGE_US:
            raise ProtocolError("stale motor feedback")
        return self

    def grasp(self, bus: int = 0) -> Feedback:
        """Use only the configured grip and pitch axes of one synchronized arm."""
        self.checked()
        if type(bus) is not int or bus not in (0, 1):
            raise ProtocolError("invalid arm bus")
        # Select by joint role. A profile with remapped IDs must never attach a
        # different joint's current to the observer's calibrated sign convention.
        group = [self.axes[7*bus+i] for i in (6, 1, 2, 4)]
        if tuple(a.motor_id for a in group) != IDS:
            raise ProtocolError("observer motor mapping changed")
        ages = [a.age_us for a in group]
        if max(ages) - min(ages) > _MAX_SKEW_US:
            raise ProtocolError("grasp motor sample skew")
        # Round the oldest acquisition down, never forward to host delivery.
        stamp = (self.status.now - (max(ages) + 999)//1000) & _U32
        return Feedback.from_sts(stamp, {a.motor_id:a.raw for a in group})


def parse_snapshot(packet: bytes, seq: int, profile: HardwareProfile, *,
                   boot: int, session: int, epoch: int, now: int) -> Snapshot:
    """Check response binding, structure and invariants before exposing diagnostics.

    'now' is the synchronized MCU clock at receipt in uint32 milliseconds.
    Well-formed failed sweeps are inspectable. Call checked() before consumption.
    """
    if not packet or packet[-1] or 0 in packet[:-1]:
        raise ProtocolError("invalid motor feedback delimiter")
    frame = cobs_decode(packet[:-1])
    if len(frame) != HEADER.size + _PAYLOAD + CRC.size:
        raise ProtocolError("invalid motor feedback length")
    if CRC.unpack_from(frame, len(frame)-CRC.size)[0] != crc32c(frame[:-CRC.size]):
        raise ProtocolError("motor feedback CRC32C")
    *fields, sent = HEADER.unpack_from(frame)
    if fields != [MAGIC, VERSION, RESPONSE, 0, _PAYLOAD, seq]:
        raise ProtocolError("motor feedback envelope or sequence")
    if type(now) is not int or not 0 <= now <= _U32:
        raise ProtocolError("invalid MCU time")
    transit_ms = (now - sent) & _U32
    if transit_ms >= 1 << 31:
        raise ProtocolError("future motor feedback")
    offset = HEADER.size + FEEDBACK.size
    status = Status.from_payload(frame[HEADER.size:offset], sent)
    if (status.boot, status.session, status.epoch, status.crc) != (boot, session, epoch, profile.crc32):
        raise ProtocolError("motor feedback identity or profile mismatch")
    tag, sweep, mask = _PREFIX.unpack_from(frame, offset)
    if tag != REQUEST or (mask | status.present) & ~FULL:
        raise ProtocolError("invalid motor feedback schema or mask")
    records = _AXIS.iter_unpack(frame[offset+_PREFIX.size:-CRC.size])
    axes = tuple(MotorFeedback(*record) for record in records)
    for i, (a, configured) in enumerate(zip(axes, profile.axes, strict=True)):
        if (a.bus, a.motor_id) != (configured.bus, configured.motor_id):
            raise ProtocolError(f"misaddressed motor feedback at axis {i}")
        if a.code > 7 or bool(mask & (1 << i)) != (a.code == 0):
            raise ProtocolError(f"inconsistent motor feedback code at axis {i}")
        if a.code == 0 and not a.plausible():
            raise ProtocolError(f"invalid motor registers at axis {i}")
    return Snapshot(status, sweep, mask, axes, transit_ms)


class ReplyStream:
    """Split arbitrary transport reads into bounded, zero-terminated replies.

    Frame boundaries are independent of serial read boundaries. A caller must
    still validate every frame with Status.parse or parse_snapshot against
    its outstanding sequence, session and receipt deadline.
    """
    def __init__(self):
        self.pending = bytearray()
        self.discarding = False
        self.overflow = 0

    def feed(self, chunk: bytes) -> list[bytes]:
        frames = []
        for byte in chunk:
            if not byte:
                if self.pending and not self.discarding:
                    frames.append(bytes(self.pending)+b"\0")
                self.pending.clear()
                self.discarding = False
            elif not self.discarding:
                if len(self.pending) == 521:  # max TLM1 frame excluding delimiter
                    self.pending.clear()
                    self.discarding = True
                    self.overflow += 1
                else:
                    self.pending.append(byte)
        return frames
