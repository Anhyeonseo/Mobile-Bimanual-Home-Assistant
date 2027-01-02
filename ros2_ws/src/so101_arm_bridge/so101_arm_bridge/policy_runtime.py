"""Policy adapters and a single-session scheduler for the virtual platform.

All times use one local monotonic millisecond clock. The canonical row is
[left q(6), width, right q(6), width, base vx/vy/wz, lift height] in SI.
These are requests. Actuator limits and measured-state checks belong downstream.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from numbers import Real


_INITIAL = ((0.0,) * 6 + (0.025,)) * 2 + (0.0, 0.0, 0.0, 0.2)
_ARM = (*range(6), *range(7, 13))
_WIDTHS = (6, 13)
_DIMENSIONS = {"whole_body": 18, "velocity": 18, "aloha": 14}


def _finite(value) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError("expected a finite scalar")
    try:
        result = float(value)
    except OverflowError as error:
        raise ValueError("scalar overflow") from error
    if not math.isfinite(result):
        raise ValueError("expected a finite scalar")
    return result


def _ordered(values) -> bool:
    return isinstance(values, Sequence) and not isinstance(values, (str, bytes, bytearray))


def _vector(values, size: int = 18) -> tuple[float, ...]:
    if not _ordered(values) or len(values) != size:
        raise ValueError(f"expected {size} ordered scalars")
    return tuple(_finite(value) for value in values)


def _integer(value, name: str, minimum: int = 0) -> int:
    if type(value) is not int or value < minimum:
        raise ValueError(f"{name} must be an integer >= {minimum}")
    return value


def proprioception(measured, previous_measured, dt_s, *, previous_action=None) -> tuple[float, ...]:
    """Build q12, dq12, two widths, body twist, lift height and speed.

    Optionally append the previous canonical action, yielding 49 instead of 31
    features. Velocity estimation uses only the two measured states.
    """
    current = _vector(measured)
    previous = _vector(previous_measured)
    dt = _finite(dt_s)
    if dt <= 0:
        raise ValueError("dt_s must be positive")
    speeds = tuple(_finite((current[i] - previous[i]) / dt) for i in (*_ARM, 17))
    state = (
        tuple(current[i] for i in _ARM) + speeds[:-1]
        + tuple(current[i] for i in _WIDTHS) + current[14:] + speeds[-1:]
    )
    return state if previous_action is None else state + _vector(previous_action)


@dataclass(frozen=True)
class _Chunk:
    kind: str
    rows: tuple[tuple[float, ...], ...]
    start_ms: int
    dt_ms: int
    end_ms: int


class PolicyRuntime:
    """One active chunk, replaced atomically. Serialize submit/sample/reset calls.

    Velocity rows are forward Euler targets for the remaining row duration.
    A replacement supersedes the previous row's unelapsed velocity. Skipped
    intervals are never replayed. Base twist is passed through. An expired
    chunk yields None, never a zero joint position.
    """

    def __init__(self, initial=None, *, gripper_max_m=0.05, max_observation_age_ms=500):
        self._initial = _INITIAL if initial is None else _vector(initial)
        self._width = _finite(gripper_max_m)
        if self._width <= 0:
            raise ValueError("gripper_max_m must be positive")
        self._max_age = _integer(max_observation_age_ms, "max_observation_age_ms", 1)
        self.reset()

    def reset(self) -> None:
        """Start a new session. The caller must discard old in-flight messages."""
        self._active: _Chunk | None = None
        self._now = self._sequence = self._observed = -1
        self._sampled_index = None
        self._velocity = (0.0,) * 18
        self._integrated_until = 0
        self._target = self._initial

    def _advance(self, now_ms: int) -> None:
        if _integer(now_ms, "now_ms") < self._now:
            raise ValueError("clock moved backwards")
        self._now = now_ms
        if self._active is not None and now_ms >= self._active.end_ms:
            self._active = None

    def submit(self, kind, rows, *, dt_ms, observed_ms, start_ms, now_ms, sequence,
               valid_until_ms) -> None:
        """Admit postprocessed [H,D] rows. The validity deadline is exclusive.

        A late arrival starts at its current row. A rejected submission does not
        replace or extend a valid chunk. The local observation age cap applies
        even when the producer supplies a later deadline.
        """
        self._advance(now_ms)
        if not isinstance(kind, str) or kind not in _DIMENSIONS:
            raise ValueError("unknown policy kind")
        _integer(dt_ms, "dt_ms", 1)
        _integer(observed_ms, "observed_ms")
        _integer(start_ms, "start_ms")
        _integer(valid_until_ms, "valid_until_ms")
        if _integer(sequence, "sequence") <= self._sequence or observed_ms < self._observed:
            raise ValueError("out-of-order chunk")
        if not observed_ms <= start_ms <= now_ms:
            raise ValueError("expected observed_ms <= start_ms <= now_ms")
        if not _ordered(rows) or not rows:
            raise ValueError("expected a nonempty chunk")
        end = min(valid_until_ms, start_ms + len(rows) * dt_ms, observed_ms + self._max_age)
        if now_ms >= end:
            raise ValueError("expired chunk or stale observation")
        decoded = tuple(_vector(row, _DIMENSIONS[kind]) for row in rows)
        if kind == "aloha" and any(not 0 <= row[i] <= 1 for row in decoded for i in _WIDTHS):
            raise ValueError("ALOHA opening fraction must be in [0, 1]")
        self._active = _Chunk(kind, decoded, start_ms, dt_ms, end)
        self._sampled_index = None
        self._sequence, self._observed = sequence, observed_ms

    def sample(self, now_ms) -> tuple[float, ...] | None:
        """Return the current SI reference, or None if the caller must hold."""
        self._advance(now_ms)
        chunk = self._active
        if chunk is None:
            return None
        index = (now_ms - chunk.start_ms) // chunk.dt_ms
        if self._sampled_index == index:
            return self._target
        row = chunk.rows[index]
        if chunk.kind == "aloha":
            values = list(row)
            for i in _WIDTHS:
                values[i] *= self._width
            self._target = (*values, 0.0, 0.0, 0.0, self._target[17])
        elif chunk.kind == "velocity":
            end = min(chunk.end_ms, chunk.start_ms + (index + 1) * chunk.dt_ms)
            # The last emitted reference was the old row's endpoint. If a
            # replacement arrived early, recover the reference at this tick.
            overlap = max(0, self._integrated_until - now_ms) / 1000
            dt = (end - now_ms) / 1000
            self._target = tuple(
                v if 14 <= i < 17 else _finite(self._target[i] - self._velocity[i] * overlap + v * dt)
                for i, v in enumerate(row)
            )
            self._velocity = row
            self._integrated_until = end
        else:
            self._target = row
        if chunk.kind != "velocity":
            self._integrated_until = 0
        self._sampled_index = index
        return self._target
