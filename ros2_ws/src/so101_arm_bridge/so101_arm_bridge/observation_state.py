"""Sensor freshness and stationary evidence for a single control session."""
from __future__ import annotations

from types import MappingProxyType

from .policy_planning import MAX_AGE
from .policy_io import SensorFrame
from .policy_runtime import _integer
from .wire import ProtocolError

OPTIONAL_TTL = {"rgbd": 200, "lidar": 400}
MOTOR_MAX_AGE_MS = 40


def motor_timestamp(snapshot, now_ms):
    """Oldest axis, conservatively rounded down to whole MCU milliseconds."""
    oldest_us = max(axis.age_us for axis in snapshot.axes)
    stamp = snapshot.status.now - (oldest_us + 999) // 1000
    if not 0 <= now_ms - stamp <= MOTOR_MAX_AGE_MS:
        raise ProtocolError("stale motor state")
    return stamp


class SensorBuffer:
    """Cache immutable frames. Expiration never resets a source's time watermark."""

    def __init__(self, required):
        self._required = dict(required or {})
        for name, age in self._required.items():
            if not isinstance(name, str) or not name or not 1 <= _integer(age, "max_age_ms") <= MAX_AGE:
                raise ValueError("invalid sensor requirement")
        self._frames: dict[str, SensorFrame] = {}
        self._stamps: dict[str, int] = {}

    def receive(self, now_ms, frames):
        for name, (stamp, payload) in frames.items():
            if (not isinstance(name, str) or type(stamp) is not int or
                    not 0 <= stamp <= now_ms or stamp <= self._stamps.get(name, -1) or payload is None):
                raise ProtocolError("invalid or reordered sensor frame")
            self._frames[name] = SensorFrame(stamp, payload)
            self._stamps[name] = stamp

    def expire(self, now_ms):
        expired = []
        for name, frame in self._frames.items():
            ttl = self._required.get(name, OPTIONAL_TTL.get(name, MAX_AGE))
            if now_ms - frame.captured_ms >= ttl:
                expired.append(name)
        for name in expired:
            del self._frames[name]
        return expired

    def missing(self):
        return sorted(self._required.keys() - self._frames.keys())

    def snapshot(self):
        return MappingProxyType(self._frames.copy())

    def _deadlines(self):
        for name, ttl in self._required.items():
            yield name, self._frames[name].captured_ms + ttl

    def deadline(self, now_ms):
        return min((stamp for _, stamp in self._deadlines()), default=now_ms + MAX_AGE)

    def expired_by(self, deadline):
        return sorted(name for name, stamp in self._deadlines() if stamp <= deadline)


class RestMonitor:
    """Track ordinary pose settling, independently of the MCU STOP handshake."""
    SAMPLES = 6  # 100 ms between first and last 20 ms sweep
    JOINT_RAD = .04602
    JAW_M = .001139
    LIFT_M = .002

    def __init__(self):
        self._sweep = self._target = self._encoders = None
        self._pose_count = self._base_count = 0

    def _on_target(self, measured, target):
        if not abs(measured[17] - target[17]) <= self.LIFT_M:
            return False
        return all(abs(measured[i] - target[i]) <= (self.JAW_M if i in (6, 13) else self.JOINT_RAD)
                   for i in range(14))

    def _observe(self, snap, measured, target):
        consecutive = self._sweep is not None and snap.sweep == self._sweep + 1
        wheels = snap.axes[14:17]
        encoders = tuple(a.position for a in wheels)
        if not consecutive or encoders != self._encoders:
            self._base_count = 0
        if not consecutive or target != self._target:
            self._pose_count = 0

        base_quiet = not any(target[14:17]) and not any(a.moving or a.speed for a in wheels)
        pose_quiet = (snap.status.applied and base_quiet and
                      not any(a.moving or a.speed for a in snap.axes) and
                      self._on_target(measured, target))
        self._base_count = self._base_count + 1 if base_quiet else 0
        self._pose_count = self._pose_count + 1 if pose_quiet else 0
        self._sweep, self._target, self._encoders = snap.sweep, target, encoders

    def update(self, snap, measured, target, anchor):
        # A policy switch can publish a second observation of the same sweep.
        if self._sweep != snap.sweep:
            self._observe(snap, measured, target)
        base_still = self._base_count >= self.SAMPLES and not any(anchor[14:17])
        settled = self._pose_count >= self.SAMPLES and target == anchor and base_still
        return settled, base_still
