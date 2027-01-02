"""Per-point conditioning for the offline G474RE profile, before enqueue.

These are simulation limits, not a collision check or a hardware calibration.
The anchor is the last accepted canonical setpoint (measured initial pose
before the first point). Use the spacing of *applied* points, not host jitter.
"""
from __future__ import annotations

from numbers import Integral

from .parity_drive import ParityDrive
from .policy_runtime import _ordered, _vector


# Intersection of elbow_paraflex.calibration.json and controller.c in_range().
_JOINT_MAX = (1.5, 1.5, 1.5, 1.35, 1.45, 1.5)
_GRIPPERS = (6, 13)
_WHEELS = (14, 15, 16)
# MCU append() uses these integer increments per millisecond. Each arm is six
# joints (urad) + one width (20e6 counts/metre). The lift is in micrometres.
_RATE = (1500,)*6 + (2200,)
_RATE = _RATE * 2 + (10, 10, 10, 80)
_MAXIMUM = ((1_500_000,)*6 + (1_000_000,))*2 + (400, 400, 400, 600_000)
_MINIMUM = ((-1_500_000,)*6 + (0,))*2 + (-400, -400, -400, 0)


def _representable_step(scale, project, error):
    """Try the requested fraction, then reduce it if wire rounding overshoots."""
    result = project(scale)
    if result is not None:
        return result

    low, high = 0., scale
    for _ in range(20):
        middle = (low + high) / 2
        candidate = project(middle)
        if candidate is None:
            high = middle
        else:
            low, result = middle, candidate
    if result is None:
        raise ValueError(error)
    return result


def _coordinated_scale(anchor, target, start, end, budgets):
    """Enforce discontinuity and rate limits in both SI and motor words."""
    scale = 1.
    for i, budget in enumerate(budgets):
        delta = abs(end[i] - start[i])
        if i not in _GRIPPERS and delta > 4 * budget:
            raise ValueError(f"discontinuous target at axis {i}")
        if delta > budget:
            scale = min(scale, budget / delta)

        # The two endpoints can round toward each other. Also limit the
        # unrounded physical distance of each position-controlled axis.
        if i not in _WHEELS:
            change = abs(target[i] - anchor[i])
            step = budget / (20_000_000 if i in _GRIPPERS else 1_000_000)
            if change > step + 1e-12:
                scale = min(scale, step / change)
    return scale


class MotionLimits:
    """Project modest endpoint and slew errors, reject implausible jumps.

    At 20 ms the maximum change is 0.030 rad, 2.2 mm opening, 200 wheel
    counts or 1.6 mm lift. A valid binary gripper target can span the full
    stroke. Other channels reject jumps over four steps. Every output is
    re-encoded using the real wheel conversion before it can be returned.
    Optional parity mode narrows mobile speed to the raw-200 floor model
    and mobile acceleration to its Nav2 envelope and eight words per 20 ms.
    """

    def __init__(self, to_wire, joint_ranges=None, *, damped_drive=False, parity=False):
        if not callable(to_wire):
            raise ValueError("expected a wire encoder")
        if type(damped_drive) is not bool or type(parity) is not bool or (damped_drive and parity):
            raise ValueError("expected mutually exclusive drive settings")
        self._damped_drive = damped_drive
        self._parity = parity
        self._encode = to_wire
        if joint_ranges is None:
            joint_ranges = [(-x, x) for x in _JOINT_MAX]
        if not _ordered(joint_ranges) or len(joint_ranges) not in (6, 12):
            raise ValueError("expected six shared or twelve per-arm joint ranges")
        # Optional bounds may tighten, never widen, the default envelope.
        self._bounds = {}
        for j, limit in enumerate(_JOINT_MAX * 2):
            lo, hi = _vector(joint_ranges[j % len(joint_ranges)], 2)
            lo, hi = max(-limit, lo), min(limit, hi)
            if lo >= hi:
                raise ValueError("empty joint range")
            self._bounds[j if j < 6 else j+1] = (lo, hi, 1e-4)
        for i in _GRIPPERS:
            self._bounds[i] = (0., .05, 1e-5)
        self._bounds[17] = (0., .6, 1e-5)

    def _wire(self, row, *, wheel_margin=0):
        try:
            words = self._encode(row)
        except (ArithmeticError, TypeError) as exc:
            raise ValueError("cannot encode reference") from exc
        if not _ordered(words) or len(words) != 18:
            raise ValueError("expected 18 motor words")
        for i, x in enumerate(words):
            margin = wheel_margin if i in _WHEELS else 0
            if (isinstance(x, bool) or not isinstance(x, Integral)
                    or not _MINIMUM[i]-margin <= x <= _MAXIMUM[i]+margin):
                raise ValueError(f"motor {i} outside wire envelope")
        return tuple(map(int, words))

    def endpoint(self, requested):
        """Check each source endpoint before any interpolation or averaging."""
        target = list(_vector(requested))
        reasons = []
        for i, (lo, hi, tolerance) in self._bounds.items():
            if not lo-tolerance <= target[i] <= hi+tolerance:
                raise ValueError(f"axis {i} outside endpoint tolerance")
            if not lo <= target[i] <= hi:
                target[i] = max(lo, min(hi, target[i]))
                if "endpoint" not in reasons:
                    reasons.append("endpoint")

        if self._parity:
            ratio = ParityDrive.speed_ratio(target[14:17])
            if ratio > 1.:
                target[14:17] = [v / ratio for v in target[14:17]]
                reasons.append("wheel_limit")
            self._parity_wire(tuple(target))
            return tuple(target), tuple(reasons)

        end = self._wire(tuple(target), wheel_margin=1)
        peak = max(abs(x) for x in end[14:17])
        if peak > 400:
            # Keep base motion direction. Independent clipping of the wheel
            # words would produce a different twist and bypass the SI encoder.
            for i in _WHEELS:
                target[i] *= 400 / peak
            self._wire(tuple(target))
            reasons.append("wheel_limit")

        return tuple(target), tuple(reasons)

    def _parity_wire(self, row):
        words = self._wire(row)
        if any(abs(words[i]) > ParityDrive.MAX_RAW for i in _WHEELS):
            raise ValueError("mobile speed exceeds recorded command range")
        return words

    def _parity_step(self, anchor, target, start, dt_ms, reasons):
        """Ramp just the base and verify the actual encoder's rounded delta."""
        old, new = anchor[14:17], target[14:17]
        ratio = ParityDrive.rate_ratio(old, new, dt_ms)
        budget = ParityDrive.STEP_20_MS * dt_ms // 20

        def fits(row):
            wire = self._parity_wire(row)
            return all(abs(wire[i] - start[i]) <= budget for i in _WHEELS)

        if ratio == 1. and fits(target):
            return target

        def project(fraction):
            twist = tuple(a + (b - a) * fraction for a, b in zip(old, new, strict=True))
            row = (*target[:14], *twist, target[17])
            return row if fits(row) else None

        reasons.append("drive_ramp")
        return _representable_step(1. / ratio, project, "no representable mobile step")

    def _coordinated_step(self, anchor, target, start, dt_ms, reasons):
        """Use a single fraction for all channels still being coordinated."""
        end = self._wire(target)
        budgets = tuple(rate * dt_ms for rate in _RATE)
        scale = _coordinated_scale(anchor, target, start, end, budgets)

        # Damped mode retains the MCU discontinuity check, then tightens the
        # wheel budget for the shared fraction across all 18 channels.
        if self._damped_drive:
            drive_step = max(1, 8 * dt_ms // 20)
            budgets = (*budgets[:14], drive_step, drive_step, drive_step, budgets[17])
            peak = max(abs(end[i] - start[i]) for i in _WHEELS)
            if peak > drive_step:
                scale = min(scale, drive_step / peak)
                reasons.append("drive_ramp")
        if scale == 1.:
            return tuple(target)

        def project(fraction):
            row = tuple(a + fraction * (b - a) for a, b in zip(anchor, target, strict=True))
            wire = self._wire(row)
            if all(abs(x - y) <= budget for x, y, budget in zip(wire, start, budgets, strict=True)):
                return row
            return None

        result = _representable_step(scale, project, "no representable coordinated step")
        reasons.append("rate")
        return result

    def condition(self, previous, requested, dt_ms=20):
        """Shape normal targets, including zero velocity. STOP bypasses BATCH."""
        if type(dt_ms) is not int or not 0 < dt_ms < 100 or dt_ms % 5:
            raise ValueError("point spacing must be 5..95 ms on the MCU grid")
        anchor = _vector(previous)
        for i, (lo, hi, _) in self._bounds.items():
            if not lo <= anchor[i] <= hi:
                raise ValueError(f"invalid previous target at axis {i}")
        start = self._parity_wire(anchor) if self._parity else self._wire(anchor)
        target, flags = self.endpoint(requested)
        reasons = list(flags)
        if self._parity:
            target = self._parity_step(anchor, target, start, dt_ms, reasons)
            # Freeze the already ramped twist for the position projection.
            # A drive reversal must not delay arm, gripper or lift motion.
            anchor = (*anchor[:14], *target[14:17], anchor[17])
            start = self._parity_wire(anchor)
        result = self._coordinated_step(anchor, target, start, dt_ms, reasons)
        return result, tuple(reasons)
