"""One guarded downward search at a pre-aligned, stationary left arm.

Uses only valid RobotRuntime observations and a planned fingertip Jacobian.
Gains, polarity and count thresholds are for the virtual STS profile. No
force calibration, device I/O, assumed contact height or automatic re-arm.
"""
from __future__ import annotations

from collections import deque
from math import hypot, isfinite
from statistics import fmean, median

from .policy_io import Observation

PITCH = (1, 2, 4)  # shoulder lift, elbow, wrist pitch


def _dot(a, b):
    return sum(x*y for x, y in zip(a, b, strict=True))


def _average(rows, function):
    return tuple(map(function, zip(*rows, strict=True)))


class SurfaceProbe:
    """Call once per 20 ms sweep. None requires an immediate latched STOP.

    Start in independently established free space with the intended tool
    already stationary. A contact is valid only during HOLD. Success requires
    the full dwell, unloading and a measured retreat.
    """
    HOLD_MS = 500
    MAX_TRAVEL_M = .038
    # Drive lookahead, not a displacement step. Parity firmware limits the
    # geared column to 100 counts/s and brakes within its 2 mm capture band.
    LOOKAHEAD_M = .010

    def __init__(self, pitch_dz_dq, retreat_rad):
        j = tuple(float(x) for x in pitch_dz_dq)
        norm = hypot(*j)
        if (len(j) != 3 or not .18 <= norm <= .65 or not j[0] < 0 < j[1]
                or j[2] <= 0 or min(abs(j[0]), j[1]) < .30*norm):
            raise ValueError("unobservable or unsupported vertical contact posture")
        self.axis = tuple(-v/norm for v in j)
        self.retreat = tuple(float(x) for x in retreat_rad)
        if (len(self.retreat) != 6 or not .01 <= hypot(*self.retreat) <= .09
                or _dot(j, [self.retreat[i] for i in PITCH]) <= .002):
            raise ValueError("expected a short preflighted vertical arm retreat")
        self.phase = "zero"
        self.reason = None
        self.load_counts = self.deflection_ticks = 0.
        self._last = self._start = self._identity = None
        self._since = self._bad = self._high = self._lost = 0
        self._free = []
        self._filter = deque(maxlen=6)

    def _end(self, reason):
        self.phase = "done" if reason == "released" else "fault"
        self.reason = reason
        return None

    def _enter(self, phase, now):
        self.phase, self._since = phase, now
        self._bad = self._high = self._lost = 0

    def update(self, obs: Observation):
        if self.reason:
            return None
        t = obs.ticket
        now, stamp = obs.now_ms, t.observed_ms
        identity = (t.session, t.boot, t.profile_crc32, t.generation)
        if (not 0 <= now-stamp <= 40 or self._last is not None and
                (identity != self._identity or not 10 <= stamp-self._last <= 30)):
            return self._end("feedback")
        if len(obs.motors) != 18:
            return self._end("feedback")
        motors = [obs.motors[i] for i in PITCH]
        lift = obs.motors[17]
        ages = [m.age_us for m in motors]
        if (tuple((m.bus, m.motor_id) for m in motors) != ((0, 2), (0, 3), (0, 4))
                or (lift.bus, lift.motor_id) != (0, 10)
                or any(m.code or len(m.raw) != 15 or not m.plausible() or not 0 <= m.age_us <= 40000
                       for m in (*motors, lift)) or max(ages)-min(ages) > 4000):
            return self._end("feedback")
        h = obs.measured[17]
        if not isfinite(h) or not 0 <= h <= .600:
            return self._end("lift")
        if self._last is None:
            self._start = self._since = now
            self._identity, self._h0, self._fixed = identity, h, obs.anchor[:14]
        self._last = stamp
        if (obs.anchor[6:14] != self._fixed[6:]
                or (self.phase != "retreat" and obs.anchor[:6] != self._fixed[:6])
                or any(obs.anchor[14:17])
                or any(not abs(v) <= .01 for v in obs.measured[14:17])):
            return self._end("not_stationary")
        floor = self._h0 - self.MAX_TRAVEL_M
        if floor < 0 or h < floor or h > self._h0+.0003:
            return self._end("travel")
        if now-self._start > 40_000:
            return self._end("timeout")
        current = tuple(m.current for m in motors)
        position = tuple(m.position for m in motors)
        if self.phase == "zero":
            if abs(h-self._h0) > .0001:
                return self._end("moving_baseline")
            if now-self._start >= 300:
                self._free.append((current, position))
            if len(self._free) >= 24:
                currents, positions = zip(*self._free)
                self._bias = _average(currents, fmean)
                self._rest = _average(positions, median)
                if (max(abs(x) for x in self._bias) > 18
                        or _dot(self.axis, self._bias) > 6
                        or any(max(col)-min(col) > 1 for col in zip(*positions))
                        or any(median(abs(x-median(col)) for x in col) > 8
                               for col in zip(*currents))):
                    return self._end("bad_baseline")
                self._enter("seek", now)
            return obs.action("lift", [[self._h0]], ttl_ms=120)

        # Upward reaction reduces the holding torque along +Jz. Encoder
        # deflection has the opposite sign to the additional holding current.
        delta = tuple(x-b for x, b in zip(current, self._bias))
        flex = tuple(b-x for x, b in zip(position, self._rest))
        self._filter.append(delta)
        mean = _average(self._filter, fmean)
        self.load_counts = _dot(self.axis, mean)
        self.deflection_ticks = _dot(self.axis, flex)
        signal = self.load_counts
        if max(map(abs, delta)) > 85 or hypot(*mean) > 48:
            return self._end("overload")
        if self.phase == "retreat":
            return self._withdraw(obs)
        if max(map(abs, flex)) > 4:
            return self._end("overload")
        # Reject a jam or a current channel stuck at zero independently
        # of the projected load. Allow short packets of noise.
        mismatch = (hypot(*mean) > max(23, 1.32*signal)
                    or (signal > 23 and (mean[0] < 3 or mean[1] > -2))
                    or self.deflection_ticks < -1.2
                    or self.deflection_ticks > 1.9 and signal < 10)
        self._bad = self._bad+1 if mismatch else 0
        if self._bad >= 4:
            return self._end("inconsistent")
        evidence = (signal >= 12 and mean[0] >= 5 and mean[1] <= -3
                    and self.deflection_ticks >= .35 and not mismatch)
        if self.phase == "seek":
            self._high = self._high+1 if evidence else 0
            if self._high >= 3:
                self._hold = h
                self._enter("confirm", now)
            elif h <= floor+.0021:
                return self._end("no_surface")
            else:
                return obs.action("lift", [[max(floor, h-self.LOOKAHEAD_M)]], ttl_ms=120)
        supported = (signal >= 9 and mean[0] >= 3 and mean[1] <= -2
                     and self.deflection_ticks > .20 and not mismatch)
        if self.phase in ("confirm", "hold"):
            self._lost = 0 if supported else self._lost+1
            if self._lost >= 4 or abs(h-self._hold) > .00065:
                return self._end("lost")
            if (self.phase == "confirm" and now-self._since >= 320
                    and supported and abs(lift.speed) <= 1):
                self._enter("hold", now)
            elif self.phase == "confirm" and now-self._since > 1200:
                return self._end("unsettled")
            elif self.phase == "hold" and now-self._since >= self.HOLD_MS and supported:
                self._enter("retreat", now)
            if self.phase != "retreat":
                return obs.action("lift", [[self._hold]], ttl_ms=120)
        return self._withdraw(obs)

    def _withdraw(self, obs):
        # The lift may be awaiting zero-speed proof under load. Unload via
        # a planned arm-only vertical stroke before asking for STOP proof.
        elapsed = obs.now_ms-self._since
        if elapsed > 3000 or abs(obs.measured[17]-self._hold) > .0007:
            return self._end("release_timeout")
        u = min(1., elapsed/1000)
        ramp = u*u*(3-2*u)
        target = [x+ramp*dx for x, dx in zip(self._fixed[:6], self.retreat)]
        if elapsed >= 1300 and obs.at_rest:
            motion = [x-b for x, b in zip(obs.measured[:6], self._fixed[:6])]
            fraction = _dot(self.retreat, motion) / _dot(self.retreat, self.retreat)
            residual = hypot(*(x-y for x, y in zip(motion, self.retreat)))
            if fraction >= .65 and residual <= .012 and hypot(*_average(self._filter, fmean)) < 13:
                return self._end("released")
        return obs.action("left_arm", [[*target, self._fixed[6]]], ttl_ms=120)
