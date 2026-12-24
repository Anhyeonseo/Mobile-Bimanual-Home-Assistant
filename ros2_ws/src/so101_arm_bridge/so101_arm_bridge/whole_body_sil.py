"""Deterministic Jetson ↔ C controller lab. Only a memory transport is provided.

No serial access, node launch, hardware communication or motor calibration.
The fixture decodes STS writes by (bus, id), rather than echoing requested joints.
"""
from __future__ import annotations

import ctypes as ct
import struct
from pathlib import Path

from .hardware_profile import HardwareProfile
from .sil_protocol import (
    ARM, BATCH, FEEDBACK, FULL, GET_STATE, HEARTBEAT, HELLO, IDENTITY, RESPONSE,
    RESULTS, SAMPLE, SLOT, STATES, STOP, TICK_MS, VERSION, Status, batch_payload,
    encode, inventory,
)
from .virtual_plant import START, WHEEL_SCALE, VirtualPlant
from .wire import ProtocolError

# Existing simulations import protocol names and plant types from this module.
__all__ = [
    "ARM", "BATCH", "FEEDBACK", "FULL", "GET_STATE", "HEARTBEAT", "HELLO",
    "IDENTITY", "RESPONSE", "RESULTS", "SAMPLE", "SLOT", "STATES", "STOP",
    "TICK_MS", "VERSION", "Status", "encode", "inventory", "START", "WHEEL_SCALE",
    "VirtualPlant", "NativeController", "WholeBodyLab",
]


def _library(path):
    dll = ct.CDLL(str(Path(path).resolve()))
    ptr, n, u = ct.c_void_p, ct.c_size_t, ct.c_uint32
    for name, ret, args in (
        ("wb_size",n,[]), ("wb_init",None,[ptr,u,ptr,n]), ("wb_tick",None,[ptr]),
        ("wb_feedback",None,[ptr,ptr,u]), ("wb_packets",n,[ptr,ptr]),
        ("wb_exchange",n,[ptr,ptr,n,ptr]), ("wb_bus_enable",ct.c_bool,[ptr]),
        ("wb_bus_plan",n,[ptr,ptr]), ("wb_bus_complete",ct.c_bool,[ptr,ptr,n]),
    ):
        fn = getattr(dll,name)
        fn.restype, fn.argtypes = ret, args
    if hasattr(dll,"wb_delivery"):
        dll.wb_first_failure.argtypes, dll.wb_first_failure.restype = [ptr,ptr],n
        dll.wb_delivery.argtypes, dll.wb_delivery.restype = [ptr,ptr,n],ct.c_bool
        dll.wb_lift_drive.argtypes, dll.wb_lift_drive.restype = [ptr,u,ct.c_int32],None
        dll.wb_evidence.argtypes, dll.wb_evidence.restype = [ptr],u
    return dll


class NativeController:
    """The same controller ABI as the ARM peer, loaded into the PC process."""
    def __init__(self, library):
        self.dll = _library(library)
        self.parity = hasattr(self.dll,"wb_delivery")
        self.context = ct.create_string_buffer(self.dll.wb_size())
        self.out = ct.create_string_buffer(540)

    def init(self, boot, slots, count):
        self.dll.wb_init(self.context, boot, slots, count)

    def feedback(self, values, mask):
        buf = (ct.c_int32 * 18)(*values)
        self.dll.wb_feedback(self.context, buf, mask)

    def tick(self):
        self.dll.wb_tick(self.context)
        size = self.dll.wb_packets(self.context, self.out)
        return self.out.raw[:size]

    def failure_bytes(self):
        n = self.dll.wb_first_failure(self.context,self.out)
        return self.out.raw[:n]

    def delivery(self, data, torque, goal):
        self.dll.wb_lift_drive(self.context,torque,goal)
        return self.dll.wb_delivery(self.context,data,len(data))

    def evidence(self):
        return self.dll.wb_evidence(self.context)

    def enable_polls(self):
        return self.dll.wb_bus_enable(self.context)

    def plan(self):
        size = self.dll.wb_bus_plan(self.context, self.out)
        return self.out.raw[:size]

    def complete(self, data):
        return self.dll.wb_bus_complete(self.context, data, len(data))

    def exchange(self, data):
        size = self.dll.wb_exchange(self.context, data, len(data), self.out)
        return self.out.raw[:size]


class WholeBodyLab:
    """Each instance owns one C session and a virtual 5 ms monotonic clock."""

    def __init__(self, profile: HardwareProfile, library, geometry, *, slots=None, boot=1, events=None, plant_factory=VirtualPlant, motor_bus=None):
        self.profile = profile
        self.events = events
        self.plant = plant_factory(profile, geometry)
        self.controller = library() if callable(library) else NativeController(library)
        self.parity = getattr(self.plant,"parity_drive",None) is not None
        if self.parity != getattr(self.controller,"parity",False) or (self.parity and motor_bus is None):
            raise ProtocolError("plant, polling and parity firmware must match")
        self._written = b""
        slots = inventory(profile) if slots is None else list(slots)
        data = b"".join(SLOT.pack(*slot) for slot in slots)
        self.controller.init(boot, data, len(slots))
        self.now = self.sequence = 0
        self.session, self.epoch, self.boot = 1, 1, boot
        self.motor_bus = motor_bus
        self.last_snapshot = None
        self.armed = False
        if motor_bus is None:
            self.feedback()
        else:
            if not self.controller.enable_polls():
                raise ProtocolError("cannot enable register polling, check inventory")
            self.plant.pinion = True
            # Known simulated lift datum. Require the legacy hold dwell at boot.
            self.advance(140 if self.parity else 20)
        hello = self.request(HELLO)
        if hello.crc != profile.crc32:
            raise ProtocolError("C/Python profiles differ, regenerate and rebuild")

    def first_failure(self):
        """First parity supervision failure. Independent of later successful samples."""
        packet = self.controller.failure_bytes() if self.parity else None
        if not packet:
            return None
        kind,index,stamp,code,error,data,lift = struct.unpack("<BBIBB15sB",packet)
        axis = self.profile.axes[index] if index<18 else None
        return dict(source=("","configuration","delivery","sample","tracking","lift")[kind],
                    tick_ms=stamp,bus=axis.bus if axis else None,motor_id=axis.motor_id if axis else None,
                    name=axis.name if axis else None,read_code=code,servo_status=error,
                    raw=data.hex(),lift_fault=lift)

    def feedback(self, mask=FULL):
        if self.motor_bus is None:
            self.controller.feedback(self.plant.values, mask)
            return
        if mask != FULL:
            raise ValueError("inject transport errors on the virtual bus")
        plan = self._plan
        result = self.motor_bus.exchange(plan, self.plant, self.now)
        if self.events is not None:
            self.events.append(("read", self.now, plan, result))
        if self.parity:
            proof = self.motor_bus.receipt(self.plant,self.profile,self.now,self._written)
            drive = self.plant.lift_drive_readback()
            if self.events is not None:
                self.events.append(("delivery",self.now,proof,drive))
            if not self.controller.delivery(proof,*drive):
                raise ProtocolError("missing or stale virtual bus receipt")
        if not self.controller.complete(result):
            raise ProtocolError("stale or malformed bus completion")
        if self.parity and self.controller.evidence() & 8:
            # Distinct RX transaction, no second output or time extension.
            plan = self.controller.plan()
            result = self.motor_bus.exchange(plan, self.plant, self.now, retry=True)
            if self.events is not None:
                self.events.append(("retry", self.now, plan, result))
            if not self.controller.complete(result) or self.controller.evidence() & 8:
                raise ProtocolError("invalid or repeated reserved re-read")

    def advance(self, milliseconds, *, feedback=True):
        if milliseconds<0 or milliseconds%TICK_MS:
            raise ValueError("time must advance in 5 ms steps")
        for _ in range(milliseconds//TICK_MS):
            packets = self.controller.tick()
            self.now += TICK_MS
            if self.motor_bus is not None and feedback:
                self._plan = self.controller.plan()
                if hasattr(self.motor_bus,"prepare"):
                    self.motor_bus.prepare(self._plan,self.plant)
            self._written = b""
            if packets:
                if self.events is not None:
                    self.events.append(("sts", self.now, packets))
                self.plant.dispatch(packets)
                self._written = packets
            if feedback:
                self.feedback()

    def exchange(self, wire):
        reply = self.controller.exchange(wire)
        if self.events is not None:
            self.events.append(("host", self.now, wire, reply))
        return reply

    def request(self, kind, payload=b""):
        self.sequence += 1
        packet = encode(kind,self.sequence,self.now,payload)
        ack = Status.parse(self.exchange(packet),self.sequence)
        if ack.boot != self.boot or ack.now != self.now or ack.crc != self.profile.crc32:
            raise ProtocolError("controller identity or clock mismatch")
        if ack.state == "ACTIVE" and (ack.session,ack.epoch) != (self.session,self.epoch):
            raise ProtocolError("controller ownership mismatch")
        return ack

    def identity(self):
        return IDENTITY.pack(self.boot,self.session,self.epoch,self.profile.crc32)

    def arm(self):
        ack = self.request(ARM,self.identity()).checked()
        self.armed = True
        return ack

    def snapshot(self, *, transit_ms=0):
        """Inspect one TLM1 response, including diagnostics on failed sweeps."""
        from .motor_feedback import REQUEST, parse_snapshot
        if self.motor_bus is None or type(transit_ms) is not int or transit_ms < 0:
            raise ValueError("register mode and nonnegative transit time required")
        self.sequence += 1
        wire = encode(GET_STATE,self.sequence,self.now,REQUEST)
        return parse_snapshot(self.exchange(wire), self.sequence, self.profile, boot=self.boot,
                              session=self.session if self.armed else 0,
                              epoch=self.epoch if self.armed else 0,
                              now=(self.now+transit_ms)&0xffffffff)

    def fresh_snapshot(self, *, transit_ms=0):
        snap = self.snapshot(transit_ms=transit_ms).checked()
        if self.last_snapshot is not None:
            delta = (snap.sweep-self.last_snapshot.sweep)&0xffffffff
            if not 0 < delta < 0x80000000:
                raise ProtocolError("reused feedback sweep")
        self.last_snapshot = snap
        return snap

    def batch(self, points, deadline):
        if not 1 <= len(points) <= 6:
            raise ValueError("batch requires 1..6 points")
        data = batch_payload(self.identity(), points, deadline, self.plant.to_wire)
        return self.request(BATCH, data)

    def step_policy(self, runtime):
        """One 50 Hz cycle. A missing or rejected sample cancels the session.

        The independent MCU deadline covers loss of the host process itself.
        """
        try:
            target = runtime.sample(self.now)
            if target is None:
                raise ProtocolError("policy expired")
            ack = self.batch([(self.now+20, target)], self.now+80).checked()
            if ack.queued != 1:
                raise ProtocolError("unexpected pending point count")
            self.advance(20)
            status = (self.read().checked() if self.motor_bus is None
                      else self.fresh_snapshot().status)
            if (status.state != "ACTIVE" or status.applied != self.now or
                    status.present != FULL or status.age):
                raise ProtocolError("missing application or stale feedback")
            return target, status
        except Exception:
            self.stop()
            raise

    def read(self):
        return self.request(GET_STATE)

    def stop(self):
        return self.request(STOP)
