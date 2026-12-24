"""Perturb only simulated hardware, before the normal controller and policy."""
from __future__ import annotations

import math
import numpy as np
import mujoco as mj

from so101_arm_bridge.wire import ProtocolError
from .feedback_bus import signed
from .feedback_physics import PhysicsBus


class EffortBus(PhysicsBus):
    """Perturb signed effort inside valid STS packets, before the C parser."""

    def __init__(self, profile):
        super().__init__()
        self.channels = [
            (4,10,1000,profile.load_sigma_counts,np.random.default_rng([profile.seed,50])),
            (13,15,511,profile.current_sigma_counts,np.random.default_rng([profile.seed,51])),
        ]

    def raw(self,plant,i,now):
        data = bytearray(super().raw(plant,i,now))
        for offset,bit,limit,sigma,rng in self.channels:
            if not sigma:
                continue
            code = int.from_bytes(data[offset:offset+2],"little")
            sign = 1<<bit
            magnitude = code & (sign-1)
            if magnitude>limit or code>=2*sign:
                continue  # Keep a pre-existing invalid reading visible to the safety path.
            raw = -magnitude if code & sign else magnitude
            reading = min(limit,max(-limit,raw+round(rng.normal(0.,sigma))))
            data[offset:offset+2] = signed(reading,bit).to_bytes(2,"little")
        return bytes(data)


def place_base(plant,profile):
    """Perturb the robot in the world, preserving the fixed bench and payload."""
    if not (profile.base_xy_sigma_m or profile.base_yaw_sigma_rad):
        return
    rng = np.random.default_rng([profile.seed,1])
    for name,sigma in (("base_x",profile.base_xy_sigma_m),("base_y",profile.base_xy_sigma_m),
                       ("base_heading",profile.base_yaw_sigma_rad)):
        q = plant.data.joint(name).qpos
        q[0] += rng.normal(0.,sigma)
        joint = plant.model.joint(name)
        if not math.isfinite(q[0]) or (joint.limited[0] and not joint.range[0]<=q[0]<=joint.range[1]):
            raise ValueError("base placement outside fixture range")
    mj.mj_forward(plant.model,plant.data)
    plant._sense()


class SensorDelivery:
    """Release immutable captures only at or after their simulated arrival time.

    The 20 ms consumer takes the newest arrived frame. Never re-stamp a stale
    capture on receipt or release older captures after a newer one has arrived.
    """

    def __init__(self,source,profile):
        self.source = source
        self.jitter = profile.sensor_jitter_ms
        self.delay = {"rgbd":profile.rgbd_delay_ms,"lidar":profile.lidar_delay_ms}
        self.rng = {k:np.random.default_rng([profile.seed,i]) for i,k in enumerate(self.delay,60)}
        self.waiting = {k:[] for k in self.delay}
        self.latest = {k:-1 for k in self.delay}
        self._captured = self.latest.copy()
        self._last = -1

    def _capture(self,now):
        if type(now) is not int or now<0 or now<self._last:
            raise ValueError("monotonic virtual milliseconds required")
        self._last = now
        for name,(stamp,payload) in self.source(now).items():
            if (not isinstance(name,str) or name not in self.delay or type(stamp) is not int
                    or not self._captured[name]<stamp<=now or payload is None):
                raise ProtocolError("invalid or reordered sensor frame")
            self._captured[name] = stamp
            jitter = int(self.rng[name].integers(-self.jitter,self.jitter+1))
            self.waiting[name].append((stamp+self.delay[name]+jitter,stamp,payload))

    def prime(self,lab):
        """Wait disarmed for initial frames, polling the actual virtual bus."""
        if lab.armed or self._last!=-1:
            raise ValueError("prime only once before arming")
        start = lab.now
        while True:
            self._capture(lab.now)
            if all(any(due<=lab.now for due,_,_ in q) for q in self.waiting.values()):
                return
            if lab.now-start>=max(self.delay.values())+self.jitter:
                raise RuntimeError("no initial sensor delivery")
            lab.advance(20)

    def __call__(self,now):
        self._capture(now)
        fresh = {}
        for name,q in self.waiting.items():
            for due,stamp,payload in q:
                if due<=now and stamp>self.latest[name]:
                    self.latest[name] = stamp
                    fresh[name] = (stamp,payload)
            self.waiting[name] = [x for x in q if x[0]>now and x[1]>self.latest[name]]
        return fresh

    def set_enabled(self,name,enabled):
        self.source.set_enabled(name,enabled)

    def close(self):
        for q in self.waiting.values():
            q.clear()
        self.source.close()
