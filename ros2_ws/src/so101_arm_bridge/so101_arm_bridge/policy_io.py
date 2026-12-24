"""Immutable policy messages and the one-slot handoff to the control owner."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from threading import Lock
from types import MappingProxyType
from typing import Mapping

from .action_adapter import ACTION_DIMS, _sequence
from .policy_planning import MAX_AGE, MAX_ROWS, PERIOD
from .policy_runtime import _integer, _vector
from .wire import ProtocolError

_PARTIAL = {"left_arm": slice(0, 7), "right_arm": slice(7, 14), "lift": slice(17, 18)}
FORMATS = MappingProxyType({
    **ACTION_DIMS,
    **{name: span.stop - span.start for name, span in _PARTIAL.items()},
})


@dataclass(frozen=True)
class Ticket:
    session: str
    boot: int
    profile_crc32: int
    generation: int
    sample: int
    observed_ms: int
    sensor_deadline_ms: int


@dataclass(frozen=True)
class Action:
    ticket: Ticket
    kind: str
    rows: tuple
    dt_ms: int = PERIOD
    ttl_ms: int = 320

    def __post_init__(self):
        if not isinstance(self.ticket, Ticket) or not isinstance(self.kind, str) or self.kind not in FORMATS:
            raise ValueError("unknown observation or action format")
        if (_integer(self.dt_ms, "dt_ms", 1) > 200 or
                _integer(self.ttl_ms, "ttl_ms", 1) > MAX_AGE):
            raise ValueError("invalid action time range")
        if not 1 <= len(self.rows) <= MAX_ROWS:
            raise ValueError("invalid action horizon")
        width = FORMATS[self.kind]
        rows = tuple(_vector(_sequence(row, 1), width) for row in _sequence(self.rows, 2))
        object.__setattr__(self, "rows", rows)

    def expand(self, anchor):
        """Keep committed positions of unspecified axes and request base braking."""
        if self.kind not in _PARTIAL:
            return self.kind, self.rows
        axes = _PARTIAL[self.kind]
        hold = (*anchor[:14], 0., 0., 0., anchor[17])
        rows = [(*hold[:axes.start], *values, *hold[axes.stop:]) for values in self.rows]
        return "whole_body", rows

    def expires_at(self, timeout_ms):
        deadline = self.ticket.observed_ms + min(self.ttl_ms, timeout_ms)
        return min(deadline, self.ticket.sensor_deadline_ms)


@dataclass(frozen=True)
class SensorFrame:
    captured_ms: int
    payload: object


@dataclass(frozen=True)
class Observation:
    ticket: Ticket
    now_ms: int
    names: tuple[str, ...]
    measured: tuple[float, ...]
    anchor: tuple[float, ...]
    applied: tuple[float, ...]
    applied_ms: int
    features: tuple[float, ...]
    motors: tuple
    sensors: Mapping[str, SensorFrame]
    # Stable tracking of the applied target. Payload retention is separate.
    at_rest: bool = False
    base_at_rest: bool = False

    def action(self, kind, rows, *, dt_ms=PERIOD, ttl_ms=320):
        return Action(self.ticket, kind, rows, dt_ms, ttl_ms)


class PolicyMailbox:
    """Only latest() and post() may be called by a predictor thread.

    The control owner checks a ticket before planning and consumes it only
    after successful admission. Planning never holds the mailbox lock.
    """
    def __init__(self):
        self._lock = Lock()
        self._issued = deque(maxlen=32)
        self._accepted = 0
        self._latest: Observation | None = None
        self._pending: Action | None = None

    def publish(self, observation: Observation):
        with self._lock:
            self._issued.append(observation.ticket)
            self._latest = observation

    def latest(self) -> Observation:
        with self._lock:
            if self._latest is None:
                raise ProtocolError("no active policy observation")
            return self._latest

    def invalidate(self):
        with self._lock:
            self._issued.clear()
            self._latest = self._pending = None

    def _valid(self, action):
        return (type(action) is Action and action.ticket in self._issued and
                action.ticket.sample > self._accepted)

    def post(self, action, *, now_ms=None, timeout_ms=MAX_AGE, margin_ms=0) -> bool:
        with self._lock:
            if not self._valid(action):
                return False
            if self._pending is not None:
                if action.ticket.sample <= self._pending.ticket.sample:
                    return False
                # A newer observation can have a shorter action TTL. Preserve
                # the previous result if even the first point cannot fit.
                # This is only a rejection shortcut. The owner always checks
                # the real admission time again after taking the mailbox.
                if now_ms is not None and now_ms + margin_ms >= action.expires_at(timeout_ms):
                    return False
            self._pending = action
            return True

    def take(self) -> Action | None:
        with self._lock:
            action, self._pending = self._pending, None
            return action

    def check(self, action) -> Ticket:
        with self._lock:
            if not self._valid(action):
                raise ValueError("foreign, replaced or consumed policy observation")
            return action.ticket

    def accept(self, ticket: Ticket):
        with self._lock:
            self._accepted = ticket.sample
            # An inference result may have arrived during admission.
            if self._pending is not None and self._pending.ticket.sample <= ticket.sample:
                self._pending = None
