"""Optional STS command latency after decoding the C controller's writes.

Delay is measured on a 1 ms plant clock from the first STS write. It is
additional actuator-side response latency only. MuJoCo still supplies all
inertia, force limits, damping, compliance and contact dynamics.
"""
from __future__ import annotations

from collections import deque

import numpy as np

from .realism import Realism


JOINTS = (*range(6), *range(7, 13))
# Absolute motion limits in the same order and units as the decoded MCU goals.
_ARM_URAD = (1_500_000, 1_500_000, 1_500_000, 1_350_000, 1_450_000, 1_500_000)


class MotorDynamics:
    """Per-servo delay lines for one armed, poll-enabled simulation.

    The 12 encoder zero errors are drawn once. A physical hinge angle is
    logical angle + zero_rad[i]. Gripper linkage, wheels and lift retain the
    original kinematics. Delays are redrawn on the 5 ms write cadence.
    Equal-time arrivals coalesce and a newer packet never overtakes an older
    one on the same servo. Only changed command words need pending entries.
    """

    @classmethod
    def optional(cls, realism, width):
        if realism is None:
            return None
        if not isinstance(realism, Realism):
            raise ValueError("expected a Realism configuration")
        if not (realism.motor_delay_ms or realism.joint_deadband_rad or realism.joint_zero_sigma_rad):
            return None
        return cls(realism, width)

    def __init__(self, realism, width):
        self._random = np.random.default_rng([realism.seed, 30])
        offsets = np.random.default_rng([realism.seed, 31]).normal(
            0., realism.joint_zero_sigma_rad, len(JOINTS))
        zero = [0.]*18
        for i, x in zip(JOINTS, offsets, strict=True):
            zero[i] = float(x)
        self.zero_rad = tuple(zero)
        self._delay = realism.motor_delay_ms
        self._jitter = realism.motor_jitter_ms
        self._deadband = realism.joint_deadband_rad * 1e6
        self._queues = [deque() for _ in range(18)]
        self._active = [0]*18
        self._active[6] = self._active[13] = round(width * 20_000_000)
        self._requested = self._active.copy()
        self._can_initialize = True
        self.elapsed_ms = 0
        self.stop_ms = None
        self.delay_min_ms = self.delay_max_ms = None
        self.cancelled = self.coalesced = self.suppressed = 0
        # Test diagnostics only, never part of the policy observation.
        self.history = deque(maxlen=512)

    @property
    def applied(self):
        """Decoded actuator references, using the same units as decode_goals()."""
        return tuple(self._active)

    def initialize_pose(self, joint_words, *, jaw_words=None):
        """Seed pre-existing position references before the first STS write.

        A nonzero starting pose already has a corresponding servo hold.
        Leaving the delay line at zero would introduce a fictitious motion
        toward home while the very first command is still in flight.
        """
        if not self._can_initialize or self.elapsed_ms:
            raise RuntimeError("initial pose must precede simulation and STS writes")
        if (not isinstance(joint_words, dict) or not joint_words or
                any(type(i) is not int or i not in JOINTS or type(v) is not int or
                    abs(v) > _ARM_URAD[i % 7]
                    for i, v in joint_words.items())):
            raise ValueError("expected in-range arm joint words in microradians")
        if jaw_words is not None:
            if (not isinstance(jaw_words, dict) or set(jaw_words) != {6, 13}
                    or any(type(i) is not int or type(v) is not int or not 0 <= v <= 1_000_000
                           for i, v in jaw_words.items())):
                raise ValueError("expected both initial rack references in fixture words")
        for i, value in (joint_words | (jaw_words or {})).items():
            self._active[i] = self._requested[i] = value
        self._can_initialize = False

    @property
    def stopped(self):
        """A drive-only safety frame has been observed, not proof of rest."""
        return self.stop_ms is not None

    @property
    def pending(self):
        """Outstanding motion writes, excluding the safety brake and fresh hold."""
        return 0 if self.stopped else sum(map(len, self._queues))

    @property
    def braking(self):
        """A prior non-zero drive reference is waiting for the zero-speed write."""
        return self.stopped and any(self._active[14:])

    def submit(self, goals):
        self._can_initialize = False
        # In register mode the C controller sends no writes before ARM and
        # always suppresses both position groups on the first STOP/FAULT tick.
        # Flush *before* the next plant substep, including an arrival due now.
        if 0 not in goals and not self.stopped:
            self.cancelled += self.pending
            self.stop_ms = self.elapsed_ms
            for q in self._queues:
                q.clear()
            self._requested[:] = self._active
        if self.stopped and any(goals[i] for i in range(14, 18)):
            raise RuntimeError("drive restart after stop")
        delays = self._random.integers(self._delay-self._jitter, self._delay+self._jitter+1, 18)
        for i, value in goals.items():
            if value == self._requested[i]:
                continue
            self._requested[i] = value
            q = self._queues[i]
            due = self.elapsed_ms + int(delays[i])
            if q and due <= q[-1][0]:
                due = q.pop()[0]
                self.coalesced += 1
            q.append((due, self.elapsed_ms, value))

    def step_ms(self):
        """Commit due references at the beginning of one integration interval."""
        now = self.elapsed_ms
        self.elapsed_ms += 1
        changed = False
        for i, q in enumerate(self._queues):
            if not q or q[0][0] > now:
                continue
            due, issued, value = q.popleft()
            if value == self._active[i]:
                continue
            # A residual at or below the minimum resolvable change is held.
            # Compare against the last applied value so small steps accumulate.
            if i in JOINTS and abs(value - self._active[i]) <= self._deadband:
                self.suppressed += 1
                continue
            self._active[i] = value
            lag = due-issued
            if self.delay_min_ms is None or lag < self.delay_min_ms:
                self.delay_min_ms = lag
            if self.delay_max_ms is None or lag > self.delay_max_ms:
                self.delay_max_ms = lag
            self.history.append((issued, due, i, value))
            changed = True
        return changed
