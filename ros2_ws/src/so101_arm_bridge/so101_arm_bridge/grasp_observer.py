"""Experimental passive observer for one close / vertical lift / carry.

Only fresh STS positions and optional phase-current words enter this module.
The arm must keep its shoulder-lift, elbow and wrist pitch setpoints fixed.
Reset in the unloaded, open pose before each attempt. No motor writes.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from statistics import median

# One bus, in this order. Signs depend on the BOM assembly and pose.
IDS = (6, 2, 3, 4)
MODES = ("jaw_position", "arm_position", "jaw_current", "combined")


def _word(block, index):
    word = int.from_bytes(block[index:index+2], "little")
    return -(word & 0x7fff) if word & 0x8000 else word


@dataclass(frozen=True)
class Feedback:
    t_ms: int
    position: tuple[int, ...]
    current: tuple[int, ...] | None = None

    def __post_init__(self):
        if type(self.t_ms) is not int or self.t_ms < 0:
            raise ValueError("invalid sample timestamp")
        channels = (self.position,) if self.current is None else (self.position, self.current)
        for v in channels:
            if (not isinstance(v, tuple) or len(v) != 4 or
                    any(type(x) is not int or abs(x)>32767 for x in v)):
                raise ValueError("expected four decoded STS words")

    @classmethod
    def from_sts(cls, t_ms, blocks):
        """Parse payloads of already checked READ(56,15) replies from one arm.

        Caller checks bus, IDs, checksum, reply freshness and sampling skew.
        Position @56 and phase current @69 use sign-magnitude bit 15.
        """
        if set(blocks) != set(IDS) or any(not isinstance(b, bytes) or len(b)!=15 or b[9]
                                          for b in blocks.values()):
            raise ValueError("invalid STS sample or motor fault")
        return cls(t_ms, tuple(_word(blocks[j],0) for j in IDS),
                   tuple(_word(blocks[j],13) for j in IDS))


class GraspObserver:
    """Advisory states. 'held' means load evidence, 'alert' means possible slip.

    Thresholds are counts in the virtual profile only. Do not act on this
    status without a new calibration for the motors, pose and sample period.
    """
    def __init__(self, mode="combined", *, confirm_ms=1000):
        if mode not in MODES:
            raise ValueError("unknown observer mode")
        if type(confirm_ms) is not int or confirm_ms < 0:
            raise ValueError("invalid confirmation interval")
        self.confirm_ms = confirm_ms
        self.mode = mode
        self.samples = deque()
        self.state = "unknown"
        self.baseline = None
        self.closed_at = self.alert_ms = self.held_ms = self.support_ms = None
        self.peak = self.arm = self.grip = 0.
        self.filtered = deque()
        self._arm_window = deque()
        self._load_reference = None
        self._unloading = 0
        self.failed = False

    def _invalidate(self):
        self.failed = True
        self.state = "unknown"
        return self.state

    def _independent_loss(self, t, q):
        """Watch *loss* at a fixed pitch even when jaw current is inconclusive.

        A sustained load followed by both shaft relaxation and a current
        drop can raise an alert. This channel never grants a positive grasp.
        """
        evidence = q[1] - q[2] - q[3]
        buf = self._arm_window
        buf.append((t, self.arm, evidence))
        while t - buf[0][0] > 300:
            buf.popleft()
        if len(buf) >= 5 and t - buf[0][0] >= 200:
            effort = [v[1] for v in buf]
            position = [v[2] for v in buf]
            if min(effort) >= 18 and max(position) - min(position) <= 1:
                self._load_reference = (median(effort), median(position))
        if self._load_reference is None:
            return False
        effort, position = self._load_reference
        unloading = self.arm < .55 * effort and evidence <= position - 2
        self._unloading = self._unloading + 1 if unloading else 0
        return self._unloading >= 2

    def update(self, sample: Feedback):
        """Consume a single fresh sample. Invalid streams require a new attempt."""
        if self.failed:
            return self.state
        t, q, cur = sample.t_ms, sample.position, sample.current
        if self.samples and not 0 < t-self.samples[-1][0] <= 100:
            return self._invalidate()
        if self.mode in ("jaw_current", "combined") and cur is None:
            return self._invalidate()
        if self.mode == "arm_position":
            arm = q[1]-q[2]-q[3]
        elif self.mode == "combined":
            arm = -cur[1]+cur[2]+cur[3]
        else:
            arm = 0
        grip = -cur[0] if self.mode in ("jaw_current", "combined") else 0
        buf = self.samples
        buf.append((t, q[0], arm, grip))
        while t-buf[0][0] > 280:
            buf.popleft()
        if self.baseline is None:
            # Start only after an unloaded baseline followed by clear inward travel.
            if t-buf[0][0] < 200 or buf[0][1]-q[0] < 24:
                return self.state
            still = [s for s in buf if s[1] >= buf[0][1]-4]
            if len(still) < 3:
                return self._invalidate()
            self.baseline = tuple(median(s[j] for s in still) for j in (1,2,3))
            self.state = "closing"
        self.arm = arm-self.baseline[1]
        self.grip = grip-self.baseline[2]
        if self.closed_at is None:
            window = [s[1] for s in buf if t-s[0]<=160]
            if (self.baseline[0]-q[0] < 100 or len(window)<3 or
                    max(window)-min(window)>6):
                return self.state
            self.closed_at = t
            self.settled = q[0]
            self.state = "unknown"
        if abs(q[0]-self.settled)>12:
            return self._invalidate()  # reopening or setpoint change, no slip inference
        if self.mode == "jaw_position" or self.state=="alert":
            return self.state

        if self.mode == "combined" and self._independent_loss(t, q):
            self.alert_ms, self.state = t, "alert"
            return self.state

        self.filtered.append((t,self.arm,self.grip))
        while t-self.filtered[0][0]>200:
            self.filtered.popleft()
        if t-self.filtered[0][0]<120 or len(self.filtered)<3:
            return self.state
        a = median(s[1] for s in self.filtered)
        g = median(s[2] for s in self.filtered)
        if self.mode=="arm_position":
            evidence, engaged = a, a >= 1.8
        elif self.mode=="jaw_current":
            evidence, engaged = g, g >= 2.0
        else:
            evidence, engaged = a, a >= 18 and g >= 1.5
        if self.support_ms is None:
            if not engaged:
                return self.state
            self.support_ms, self.state = t, "supporting"
        self.peak = max(self.peak, evidence)
        # Require two distinct recent readings, not the same cached packet twice.
        # A drop relative to sustained carrying effort can precede loss of contact.
        channel = 2 if self.mode=="jaw_current" else 1
        short = [s[channel] for s in list(self.filtered)[-2:]]
        if max(short) < self.peak*.55:
            self.alert_ms, self.state = t, "alert"
        elif self.held_ms is None and t-self.support_ms>=self.confirm_ms and engaged:
            # A contact transient while the object remains on the bench is
            # insufficient evidence. Delay the provisional held indication.
            self.held_ms, self.state = t, "held"
        return self.state
