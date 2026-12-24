"""Virtual STS mechanics, unit conversion and two-bus command decoding."""
from __future__ import annotations

import json
import math
import struct
from pathlib import Path

from home_robot_tasks.base_motion import OmniKinematics, Wheel
from .parity_drive import ParityDrive
from .parity_lift import linear_velocity
from .sil_protocol import FULL, TICK_MS
from .wire import ProtocolError

# Test fixture only. No real scale, zero, linkage or PID gains are implied.
WHEEL_SCALE = 100.0
START = ((0.0,)*6 + (0.025,))*2 + (0.0, 0.0, 0.0, 0.2)


class VirtualPlant:
    """Step-limited unloaded joints with encoder quantization and wheel odometry."""

    def __init__(self, profile, geometry, *, parity=False):
        self.parity_drive = ParityDrive() if parity else None
        self.lift_torque = True
        self.lift_goal_raw = self.lift_speed_raw = 0
        self._lift_um = START[17]*1e6
        # Independent, injectable simulated power and configuration readbacks.
        self.power_good = True
        self.modes = [a.mode for a in profile.axes]
        self.torque_mask = FULL
        doc = json.loads(Path(geometry).read_text(encoding="utf8"))
        if not ([wheel["motor_id"] for wheel in doc["wheels"]] == doc["wheel_order"] ==
                [axis.motor_id for axis in profile.axes[14:17]]):
            raise ValueError("wheel IDs differ from geometry")
        self.base = OmniKinematics(tuple(Wheel(**{k: w[k] for k in
            ("x_m", "y_m", "rolling_angle_rad", "radius_m")}) for w in doc["wheels"]))
        self.index = {(a.bus, a.motor_id): i for i,a in enumerate(profile.axes)}
        self.values = list(self.to_wire(START))
        self.pose = (0., 0., 0.)
        self.stuck = set()
        self.last_speeds = (0, 0, 0, 0)
        self.writes = 0

    def to_wire(self, row):
        if len(row) != 18 or any(not math.isfinite(v) for v in row):
            raise ValueError("expected 18 finite values")
        if any(not 0 <= row[i] <= .05 for i in (6,13)):
            raise ValueError("virtual gripper width outside 0..50 mm")
        arm = [round(v * (20_000_000 if i in (6,13) else 1_000_000))
               for i,v in enumerate(row[:14])]
        wheels = (self.parity_drive.to_raw(row[14:17]) if self.parity_drive else
                  [round(w * WHEEL_SCALE) for w in self.base.wheel_rates(row[14:17])])
        return (*arm, *wheels, round(row[17]*1_000_000))

    def to_si(self, values):
        arm = [v / (20_000_000 if i in (6,13) else 1_000_000)
               for i,v in enumerate(values[:14])]
        twist = (self.parity_drive.to_twist(values[14:17]) if self.parity_drive else
                 self.base.body_twist(tuple(w/WHEEL_SCALE for w in values[14:17])))
        return (*arm, *twist, values[17]/1_000_000)

    def decode_goals(self, packets):
        """7 position words on each bus and 4 speed words on the shared bus."""
        if len(packets) == 78:
            groups = ((0,42,packets[:29]), (1,42,packets[29:58]), (0,46,packets[58:]))
        elif len(packets) == 20:
            # No reliable position readback. Only a zero-speed stop is valid.
            groups = ((0,46,packets),)
        else:
            raise ProtocolError("incomplete STS output")
        goals = {}
        for bus, address, packet in groups:
            if (packet[:3] != b"\xff\xff\xfe" or packet[3] != len(packet)-4 or
                    packet[4:7] != bytes((0x83,address,2)) or sum(packet[2:])%256 != 255):
                raise ProtocolError("STS address, length or checksum")
            for mid, word in struct.iter_unpack("<BH", packet[7:-1]):
                i = self.index.get((bus, mid))
                if i is None or i in goals or (i<14) != (address==42):
                    raise ProtocolError("STS topology mismatch")
                if address == 42:
                    if word > 4095:
                        raise ProtocolError("invalid position count")
                    angle = (word - 2048)*math.tau/4096
                    if getattr(self, "pinion", False) and i in (6,13):
                        goals[i] = min(1_000_000,max(0, round((angle/86.2361-.0017)*40_000_000)))
                    else:
                        goals[i] = round(angle*1e6)
                else:
                    goals[i] = -(word & 0x7fff) if word & 0x8000 else word
        if len(packets) == 20:
            if goals != dict.fromkeys(range(14,18),0):
                raise ProtocolError("invalid drive-only stop")
        elif len(goals) != 18:
            raise ProtocolError("missing motor output")
        return goals

    def lift_drive_readback(self):
        return int(self.lift_torque), self.lift_goal_raw

    def dispatch(self, packets):
        goals = self.decode_goals(packets)
        self.last_speeds = tuple(goals[i] for i in range(14,18))
        self.writes += 1
        self.lift_goal_raw = goals[17]
        self.lift_speed_raw = 0 if 17 in self.stuck or not self.lift_torque else self.lift_goal_raw
        for axis, goal in goals.items():
            if axis in self.stuck:
                continue
            if axis == 17:
                self._advance_lift(goal)
                continue
            limit = 12000 if axis < 14 else 60
            self.values[axis] += max(-limit, min(limit, goal - self.values[axis]))
        self._advance_base()

    def _advance_lift(self, goal):
        if self.parity_drive is None:
            self.values[17] += goal * TICK_MS
            return
        # Keep sub-micron progress across MCU ticks until encoder quantization.
        self._lift_um += linear_velocity(self.lift_speed_raw) * TICK_MS * 1000
        self.values[17] = round(self._lift_um)

    def _advance_base(self):
        vx, vy, wz = self.to_si(self.values)[14:17]
        x, y, yaw = self.pose
        dt = TICK_MS/1000
        self.pose = (x+(vx*math.cos(yaw)-vy*math.sin(yaw))*dt,
                     y+(vx*math.sin(yaw)+vy*math.cos(yaw))*dt, yaw+wz*dt)
