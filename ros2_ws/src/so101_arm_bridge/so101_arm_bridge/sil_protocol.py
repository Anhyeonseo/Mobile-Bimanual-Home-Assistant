"""Host wire types for the offline G474 protocol. No plant or native library imports."""
from __future__ import annotations

import struct
from dataclasses import dataclass

from .wire import HEADER, MAGIC, MAX_PAYLOAD, CRC, ProtocolError, cobs_decode, cobs_encode, crc32c

VERSION = 3
HEARTBEAT = 3
HELLO, ARM, STOP, BATCH, GET_STATE, RESPONSE = 1, 16, 20, 32, 48, 49
IDENTITY = struct.Struct("<4I")
SAMPLE = struct.Struct("<I18i")
FEEDBACK = struct.Struct("<4B7I18iI")
SLOT = struct.Struct("<BBBH")
STATES = ("LOCKED", "READY", "ACTIVE", "STOP_LATCHED", "FAULT")
RESULTS = ("OK", "INVENTORY", "PROFILE", "IDENTITY", "ORDER", "WRONG_STATE", "FORMAT",
           "TIME", "RANGE", "RATE", "QUEUE", "WATCHDOG", "FEEDBACK", "TRACKING", "PACKET",
           "RECHECK")
FULL = (1 << 18) - 1
TICK_MS = 5


def encode(kind: int, seq: int, now: int, data: bytes = b"") -> bytes:
    if len(data) > MAX_PAYLOAD:
        raise ValueError("payload > 512 bytes")
    body = HEADER.pack(MAGIC, VERSION, kind, 0, len(data), seq, now) + data
    return cobs_encode(body + CRC.pack(crc32c(body))) + b"\0"


@dataclass(frozen=True)
class Status:
    now: int
    result: str
    state: str
    fault: str
    queued: int
    crc: int
    boot: int
    session: int
    epoch: int
    applied: int
    present: int
    age: int
    measured: tuple[int, ...]
    stop_confirmed: bool

    @classmethod
    def parse(cls, packet, seq):
        if not packet or packet[-1] or 0 in packet[:-1]:
            raise ProtocolError("missing or invalid frame delimiter")
        frame = cobs_decode(packet[:-1])
        if len(frame) != HEADER.size + FEEDBACK.size + CRC.size:
            raise ProtocolError("invalid feedback length")
        if CRC.unpack_from(frame, len(frame)-4)[0] != crc32c(frame[:-4]):
            raise ProtocolError("feedback CRC32C")
        *fields, now = HEADER.unpack_from(frame)
        if fields != [MAGIC, VERSION, RESPONSE, 0, FEEDBACK.size, seq]:
            raise ProtocolError("feedback envelope or sequence")
        return cls.from_payload(frame[HEADER.size:-CRC.size], now)

    @classmethod
    def from_payload(cls, payload, now):
        if len(payload) != FEEDBACK.size:
            raise ProtocolError("invalid status length")
        result, state, fault, *values = FEEDBACK.unpack(payload)
        if values[-1] > 1 or values[0] > 16 or values[6] & ~FULL:
            raise ProtocolError("invalid status fields")
        try:
            return cls(now, RESULTS[result], STATES[state], RESULTS[fault],
                       *values[:8], tuple(values[8:-1]), bool(values[-1]))
        except IndexError as error:
            raise ProtocolError("unknown status") from error

    def checked(self):
        if self.result != "OK" or self.state == "FAULT":
            raise ProtocolError(f"{self.state}: {self.result}/{self.fault}")
        return self


def inventory(profile):
    return [(axis.bus, axis.motor_id, axis.mode, profile.model_raw) for axis in profile.axes]


def batch_payload(identity, points, deadline, to_wire):
    """Serialize exactly the same words on immediate and delayed links."""
    header = identity + struct.pack("<4I", deadline, len(points), 0, 0)
    samples = (SAMPLE.pack(at, *to_wire(target)) for at, target in points)
    return header + b"".join(samples)
