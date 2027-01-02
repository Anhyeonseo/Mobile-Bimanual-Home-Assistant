"""Two isolated STS buses with deterministic reply slots and explicit errors.

Only STS packets cross into the C register path. Timing is a schedule model,
not a DMA simulation or a measurement of servo firmware.
"""
from __future__ import annotations

import math
import struct

from so101_arm_bridge.wire import ProtocolError

ENTRY = struct.Struct("<BBH8s")
READ_RESULT = struct.Struct("<BBHB")


def signed(value, bit=15):
    if abs(value) >= 1 << bit:
        raise ValueError("STS magnitude overflow")
    return abs(value) | ((1 << bit) if value < 0 else 0)


def registers(position, speed, load, current, *, voltage=120, temperature=32, error=0):
    return struct.pack("<HHHBBBBBHH", signed(position), signed(speed), signed(load,10),
                       voltage,temperature,0,error,int(bool(speed)),0,signed(current))


def response(mid, data, status=0):
    body = bytes((mid, len(data)+2, status)) + data
    return b"\xff\xff"+body+bytes((~sum(body)&255,))


class RegisterBus:
    """Simulated motors. Supply a source for independent recorded feedback."""

    def __init__(self, *, elapsed_us=440, source=None):
        self.elapsed_us = elapsed_us
        self.source = source
        self.previous = {}
        self.previous_ms = {}
        self._last_speed = {}
        self.inject = {}
        self.retry_transactions = 0
        self.reads = 0
        self.last = {}
        self.max_elapsed = 0
        self.max_reads = [0,0]
        self.missing_receipt = None
        self.wheel_millicounts = [2048000]*3

    def receipt(self,plant,profile,now,written):
        """Separate fixture sideband. Model a missing TX completion after dispatch."""
        healthy = sum(1<<i for i,axis in enumerate(profile.axes)
                      if plant.power_good and plant.modes[i]==axis.mode)
        healthy &= plant.torque_mask
        if not plant.lift_torque:
            healthy &= ~(1<<17)
        if self.missing_receipt is not None and written:
            # Dispatch can have succeeded even if UART completion was lost.
            start,end = {"left":(0,29),"right":(29,58),"drive":(-20,None)}[self.missing_receipt]
            if len(written)==78 or self.missing_receipt=="drive":
                written = written[:start]+(written[end:] if end else b"")
                self.missing_receipt = None
        return struct.pack("<II",now,healthy)+written

    def raw(self, plant, i, now):
        value = plant.values[i]
        if i==17 and getattr(plant,"parity_drive",None) is not None:
            from so101_arm_bridge.parity_lift import position_word
            return registers(position_word(value),plant.lift_speed_raw,0,0)
        if i in (6,13):
            angle = (value/40_000_000+.0017)*86.2361
        elif i < 14:
            angle = value/1e6
        else:
            angle = 0.
        pos = round(value/200) if i==17 else 2048+round(angle*4096/math.tau)
        if 14<=i<=16:
            speed = value
            if getattr(plant, "parity_drive", None) is not None and hasattr(plant, "wheel_counts"):
                # MuJoCo integrates the body displacement before speed rounding.
                pos = round(plant.wheel_counts[i - 14]) % 4096
            elif getattr(plant,"parity_drive",None) is not None:
                # Integrate fractional word-seconds before quantization. The
                # absolute count is synthetic, not calibrated wheel odometry.
                dt = now-self.previous_ms.get(i,now-20)
                self.wheel_millicounts[i-14] += speed*dt
                pos = round(self.wheel_millicounts[i-14]/1000)%4096
            else:
                pos = (self.previous.get(i,2048)+round(speed*.020))%4096
        else:
            dt = now-self.previous_ms.get(i,now-20)
            # The register fixture advances at 5 ms. A second independent
            # read in this tick can still see the same servo velocity word.
            speed = (round((pos-self.previous.get(i,pos))*1000/dt) if dt else
                     self._last_speed[i])
            self._last_speed[i] = speed
        self.previous[i] = pos
        self.previous_ms[i] = now
        # Test patterns for signed transport only, no electrical model.
        effort = min(300, max(-300,round(speed/10))) + (i-9)
        return registers(pos,speed,effort*2,effort)

    def exchange(self, plan, plant, now, *, retry=False):
        if len(plan)<16 or int.from_bytes(plan[:4],"little")!=now:
            raise ProtocolError("invalid MCU read schedule")
        result = bytearray(plan[:4])
        occupied = [0,0]
        if retry:
            bus, slot = plan[4:6]
            if bus not in (0,1) or slot not in (2,3) or len(plan)!=4+(4-slot)*ENTRY.size:
                raise ProtocolError("invalid reserved re-read")
            occupied[bus] = slot
            self.retry_transactions += 1
        blocked = set()
        for bus, slot, start, read in ENTRY.iter_unpack(plan[4:]):
            if (bus not in (0,1) or slot!=occupied[bus] or start!=600+slot*1000 or
                    start+1000>4600 or read[:2]!=b"\xff\xff" or read[3:7]!=bytes((4,2,56,15))
                    or sum(read[2:])%256!=255):
                raise ProtocolError("unsafe slot or invalid STS READ")
            occupied[bus] += 1
            mid = read[2]
            i = plant.index[bus,mid]
            elapsed = self.elapsed_us
            if bus in blocked:
                result.extend(READ_RESULT.pack(bus,slot,0,0))
                continue
            data = (self.source or self.raw)(plant,i,now)
            packet = response(mid,data)
            self.last[i] = data
            self.reads += 1
            action = self.inject.pop((bus,mid),None)
            if isinstance(action,list):
                action, *tail = action
                if tail:
                    self.inject[bus,mid] = tail
            if action == "drop":
                packet,elapsed = b"",900
            elif action == "late":
                elapsed = 901
            elif action == "wrong_id":
                packet = response(mid+1,data)
            elif action == "checksum":
                packet = packet[:-1]+bytes([packet[-1]^1])
            elif action == "duplicate":
                packet += packet
            elif action == "truncated":
                packet = packet[:-2]
            elif action == "status":
                packet = response(mid,b"",8)
            elif action == "echo":
                packet = read+packet
            elif isinstance(action,tuple):
                field,byte = action
                d = bytearray(data)
                d[field] = byte
                packet = response(mid,bytes(d))
            elif action is not None:
                raise ValueError("unknown injected error")
            if elapsed>900 or action in ("drop","duplicate","echo","truncated","checksum"):
                blocked.add(bus)
            self.max_elapsed = max(self.max_elapsed,elapsed)
            result.extend(READ_RESULT.pack(bus,slot,elapsed,len(packet)))
            result.extend(packet)
        self.max_reads = list(map(max,self.max_reads,occupied))
        return bytes(result)
