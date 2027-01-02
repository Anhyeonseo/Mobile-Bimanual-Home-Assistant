"""A single fixed-arm carry, using only decoded STS3215 feedback.

All gains are hypotheses for the virtual left arm and the 12 g eraser.
The zero must be sampled with the open gripper just above that eraser.
The lift is vertical, so horizontal gravity moment arms change little.
A positive reading is load evidence, never a placement confirmation.
"""
from collections import deque
from math import hypot
from statistics import fmean, median

from so101_arm_bridge.surface_contact import PITCH


class PayloadMonitor:
    """Latch a suspected loss, including when the unloaded rack does not move."""

    # Sensor hypotheses shared with the virtual register model. The load
    # field is twice the current scale, not a second independent force sensor.
    COUNTS_PER_NM = 2.7 / (30 * .0980665) / .0065
    LOAD_SCALE = .5
    # Three counts of jaw holding effort in this grasp. Express it in the
    # same units as the gravity Jacobian for a 12 g object (about 0.18 m).
    JAW_WEIGHT = .18
    MASS_KG = .012
    SETTLE_MS = 140
    FAST_WINDOW = 10
    WINDOW = 30  # 600 ms at the public 50 Hz rate

    def __init__(self):
        self._zero = deque(maxlen=48)
        self._recent = deque(maxlen=self.WINDOW)
        self._hold_start = self._positions = self._last = None
        self._weak = 0
        self.state = "unmonitored"
        self.zero = self.reference = self.alert_ms = self.minimum = None

    @classmethod
    def _effort(cls, motors):
        channels = (motors[i] for i in (*PITCH, 6))
        return tuple((m.current + m.load * cls.LOAD_SCALE) * .5 for m in channels)

    def tare(self, obs):
        if obs.at_rest and self.state == "unmonitored":
            self._zero.append(self._effort(obs.motors))

    def _project(self, row):
        return sum(a*b for a, b in zip(self._direction, row, strict=True))

    def begin(self, pitch_dz_dq):
        if self.state != "unmonitored" or len(self._zero) < 12:
            raise ValueError("missing unloaded payload reference")
        j = tuple(float(x) for x in pitch_dz_dq)
        if len(j) != 3 or not j[0] < 0 < j[1] or not .18 <= hypot(*j) <= .65:
            raise ValueError("unsupported payload posture")
        direction = (*j, -self.JAW_WEIGHT)
        self._direction = tuple(x / hypot(*direction) for x in direction)
        self.zero = fmean(self._project(r) for r in self._zero)
        self._expected = hypot(*direction) * self.MASS_KG * 9.81 * self.COUNTS_PER_NM
        self.state = "lifting"

    def _alarm(self, now, message):
        if self.state != "alert":
            self.alert_ms, self.state = now, "alert"
        raise ValueError(message)

    def observe(self, obs):
        """Caller validates session, axis identity, status, ages and jaw width."""
        now = obs.ticket.observed_ms
        if self.state not in ("lifting", "carrying"):
            raise ValueError("invalid payload monitor state")
        if self._last is not None and not 10 <= now-self._last <= 30:
            self._alarm(now, "interrupted payload feedback")
        self._last = now
        if self._hold_start is None:
            self._hold_start = now
        if now-self._hold_start < self.SETTLE_MS:
            return
        positions = tuple(obs.motors[i].position for i in PITCH)
        effort = self._project(self._effort(obs.motors)) - self.zero
        self._recent.append((effort, positions))
        if self.state == "lifting":
            return
        if tuple(obs.anchor[:7]) != self._command:
            self._alarm(now, "arm moved during payload monitoring")

        # Require sustained unloading, not a single noisy current sample.
        # Use a shorter window when the gearbox also relaxes against gravity.
        recent = list(self._recent)[-self.FAST_WINDOW:]
        shift = tuple(median(axis)-q for axis, q in
                      zip(zip(*(p for _, p in recent)), self._positions, strict=True))
        relax = sum(u*v for u, v in zip(self._direction[:3], shift, strict=True))
        fast = relax > .45 and fmean(x for x, _ in recent) < self._threshold
        slow = False
        if len(self._recent) == self.WINDOW:
            mean = fmean(x for x, _ in self._recent)
            self.minimum = min(self.minimum, mean)
            slow = mean < self._threshold
        self._weak = self._weak+1 if fast or slow else 0
        if self._weak >= 3:
            self._alarm(now, "payload support lost")

    def confirm(self, obs):
        """Refuse to drive if lifting produced no sustained load evidence."""
        if self.state != "lifting" or len(self._recent) < self.FAST_WINDOW:
            self._alarm(obs.ticket.observed_ms, "missing payload feedback")
        self.reference = fmean(x for x, _ in self._recent)
        if self.reference < .4*self._expected:
            self._alarm(obs.ticket.observed_ms, "payload support unconfirmed")
        self._command = tuple(obs.anchor[:7])
        self._positions = tuple(median(axis) for axis in zip(*(p for _, p in self._recent)))
        # A biased first estimate must not turn into a high trip threshold.
        self._threshold = .45*min(self._expected, self.reference)
        self.minimum = self.reference
        self.state = "carrying"

    def before_lowering(self):
        if self.state != "carrying" or self._weak:
            self._alarm(self._last, "payload support lost")
        self.state = "handover"

    def report(self):
        return dict(state=self.state, empty_counts=self.zero, loaded_delta_counts=self.reference,
                    minimum_delta_counts=self.minimum, alert_ms=self.alert_ms)
