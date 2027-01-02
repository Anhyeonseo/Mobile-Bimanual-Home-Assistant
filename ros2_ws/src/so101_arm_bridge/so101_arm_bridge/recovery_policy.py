"""Rule baseline for the left, fixed-pitch, offline ParaFlex bench only.

A zone is supplied by the task *before* execution. No block coordinates,
force measurements, friction schedules or simulation labels enter this file.
The controller never asserts that a low-effort gripper is physically clear.
"""
from __future__ import annotations

from collections import deque
import math
from dataclasses import dataclass

from .policy_runtime import _vector
from .wire import ProtocolError


@dataclass(frozen=True)
class BenchZone:
    """Task permissions in the calibrated simulation fixture, not inferred by STS.

    allow_release means the entire finger sweep and possible drop into the
    support zone are acceptable. allow_lower additionally certifies a clear
    vertical path to the original pickup level, at the current pan.
    """
    allow_release: bool = False
    allow_lower: bool = False

    def __post_init__(self):
        if type(self.allow_release) is not bool or type(self.allow_lower) is not bool:
            raise ValueError("explicit bench permissions required")
        if self.allow_lower and not self.allow_release:
            raise ValueError("lowering requires a release zone")


@dataclass(frozen=True)
class Decision:
    phase: str
    target: tuple | None = None
    reason: str | None = None


def relative_effort(frame, baseline):
    if frame.current is None:
        raise ProtocolError("missing recovery currents")
    jaw, shoulder, elbow, wrist = frame.current
    return -shoulder+elbow+wrist-baseline[1], -jaw-baseline[2]


def valid_prefix(rows):
    """Known bench pose, no drive, no imminent descent or opening.

    Rows include the last reported endpoint, any unreported application,
    and the single outstanding commitment. Only pan and lift may change.
    """
    try:
        rows = tuple(_vector(row) for row in rows)
    except (TypeError,ValueError):
        return False
    if len(rows) not in (2,3):
        return False
    for row in rows:
        if (not -.001<=row[0]<=.210 or not .015<=row[6]<=.021 or
                not .200<=row[17]<=.261 or abs(row[13]-.044)>.0001 or
                any(abs(row[i])>1e-6 for i in (*range(1,6),*range(7,13),14,15,16))):
            return False
    return all(abs(a[0]-b[0])<=.010 and a[1:17]==b[1:17] and 0<=b[17]-a[17]<=.001601
               for a,b in zip(rows,rows[1:]))


class RuleRecovery:
    """Single-use closed-loop hold, set-down or stationary opening, then STOP."""
    BUDGET_MS = 4800
    SUPPORT_M = .200
    OPEN_M = .044
    OPEN_MS = 1500

    def __init__(self,zone,baseline,trigger):
        if not isinstance(zone,BenchZone) or trigger not in ("grasp_alert","set_down"):
            raise ValueError("invalid recovery context")
        self.zone = zone
        self.baseline = _vector(baseline,3)
        self.trigger = trigger
        self.phase = "HOLD"
        self.classification = "UNKNOWN"
        self.started = self.entered = self.last_sample = self.last_now = None
        self.history = deque(maxlen=6)
        self._weak = 0
        self._start_width = None

    def _enter(self,phase,now):
        self.phase,self.entered = phase,now
        self.history.clear()

    def _end(self,reason):
        self.phase = "STOP"
        return Decision("STOP",reason=reason)

    def update(self,frame,measured,anchor,now):
        """Use exactly one fresh sample to issue at most one 20 ms endpoint."""
        if self.phase=="STOP":
            raise ProtocolError("recovery has ended")
        if (type(now) is not int or not 0<=now-frame.t_ms<=40 or
                (self.last_now is not None and now<=self.last_now) or
                (self.last_sample is not None and frame.t_ms-self.last_sample!=20)):
            raise ProtocolError("stale or discontinuous recovery samples")
        self.last_now = now
        self.last_sample = frame.t_ms
        if self.started is None:
            self.started = self.entered = now
        if now-self.started>=self.BUDGET_MS:
            return self._end("recovery_timeout")
        row = list(_vector(anchor))
        measured = _vector(measured)
        a,g = relative_effort(frame,self.baseline)
        if (abs(a)>235 or abs(g)>40 or abs(row[6]-measured[6])>.004 or
                abs(row[17]-measured[17])>.012 or
                any(abs(measured[i])>.020 for i in (14,15,16))):
            return self._end("outside_recovery_envelope")
        self.history.append((a,g))
        elapsed = now-self.entered
        full = len(self.history)==self.history.maxlen
        stable = full and all(x>=18 and y>=1.5 for x,y in self.history)
        unloaded = full and all(abs(x)<=6 and abs(y)<=1 for x,y in self.history)
        contact = full and all(x<=-10 and abs(y)<=1 for x,y in self.history)

        if self.phase=="HOLD":
            # Slow loss can still look loaded at 300 ms. Never move on the
            # strength of the alert sample alone, or seek a dropped object.
            if elapsed>=600 and abs(measured[17]-row[17])<=.002:
                if unloaded or contact:
                    self.classification = "UNLOADED" if unloaded else "RESIDUAL"
                    # A dropped payload outside the bench and a very light
                    # contact can produce the same four currents. Do not open
                    # on low readings alone, even with a workspace permit.
                    if unloaded or self.trigger=="set_down" or not self.zone.allow_release:
                        return self._end("verify_support")
                    self._enter("OPEN",now)
                elif stable:
                    self.classification = "LOADED"
                    if not self.zone.allow_lower:
                        return self._end("no_setdown_path")
                    self._enter("LOWER",now)
            if self.phase=="HOLD" and elapsed>=1000:
                return self._end("ambiguous_load")

        elif self.phase=="LOWER":
            # Stop on renewed loss of load outside the support approach.
            self._weak = self._weak+1 if a<10 or g<1 else 0
            near = measured[17]<=self.SUPPORT_M+.010
            # Compliance and load change the height at first support. The
            # extended approach requires opposing force and grip evidence.
            opposed = a<=-8 and measured[17]<=self.SUPPORT_M+.025 and g>=1
            if self._weak>=2 and not near and not opposed:
                return self._end("load_changed_during_descent")
            if not opposed:
                # Ramp the velocity in over 200 ms to avoid a brief inertial
                # unloading at the beginning of the descent.
                gain = .5-.5*math.cos(math.pi*min(1.,elapsed/200))
                row[17] = max(self.SUPPORT_M,row[17]-.0008*gain)
            if row[17]==self.SUPPORT_M or opposed:
                self._enter("SUPPORT",now)

        elif self.phase=="SUPPORT":
            # Additional evidence required for early transfer above the bed.
            near = measured[17]<=self.SUPPORT_M+.010
            opposed = all(x<=0 and y>=1 for x,y in self.history)
            if (elapsed>=180 and full and abs(measured[17]-row[17])<=.0015 and
                    self.SUPPORT_M-.0015<=measured[17]<=self.SUPPORT_M+.025 and
                    (near or opposed) and max(x for x,_ in self.history)<=8):
                self._enter("OPEN",now)
            elif elapsed>=700:
                return self._end("support_unverified")

        elif self.phase=="OPEN":
            # The jaw drive can briefly excite the wrist on a supported
            # release. Keep a single-sample trip for a large return.
            if (a>=36 or (self.classification!="LOADED" and a>15) or
                    (len(self.history)>=2 and min(a,self.history[-2][0])>=18)):
                return self._end("load_returned")
            # A step in jaw velocity excites the compliant rack. Match the
            # smooth 1.5 s opening used by the nominal bench trajectory.
            if self._start_width is None:
                self._start_width = row[6]
            if elapsed>=self.OPEN_MS:
                row[6] = self.OPEN_M
                self._enter("CHECK",now)
            else:
                fraction = .5-.5*math.cos(math.pi*elapsed/self.OPEN_MS)
                row[6] = self._start_width+(self.OPEN_M-self._start_width)*fraction

        elif self.phase=="CHECK":
            if elapsed>=200 and unloaded and abs(measured[6]-self.OPEN_M)<=.001:
                return self._end("open_unloaded_verify_clearance")
            if elapsed>=600:
                return self._end("release_unverified")

        return Decision(self.phase,tuple(row))
