"""Stationary perception without blocking the owner of the motion stream."""
from __future__ import annotations

from concurrent.futures import Future
from math import isfinite
from threading import Thread
import time

from so101_arm_bridge.observation_state import MOTOR_MAX_AGE_MS
from so101_arm_bridge.policy_planning import PERIOD


class MissionWorker:
    """A single-flight job. Only the controller consumes its result and moves.

    A computation receives immutable frames/arguments and must not mutate the
    robot, mission or map. Even if it fails to return, cancellation never joins
    a blocked thread. At most one job can run in a mission at a time.
    """

    def __init__(self, *, timeout_ms=900, delay_ms=0):
        if not (isfinite(timeout_ms) and timeout_ms > 0 and isfinite(delay_ms) and delay_ms >= 0):
            raise ValueError("invalid stationary job timing")
        self.timeout_ms = timeout_ms
        self.delay_ms = delay_ms
        self.metrics = []
        self._future = None
        self._closed = False
        self._wake = 0.

    @property
    def busy(self):
        return self._future is not None

    def pace(self):
        """Offline only. Avoid consuming a virtual deadline faster than real time.

        Called *after* servicing a hold. Never wait for a result or replay
        missed ticks; the control owner never calls this on a real device.
        """
        if self.busy:
            delay = self._wake - time.monotonic()
            if delay > 0:
                time.sleep(delay)

    @staticmethod
    def _run(future, delay_ms, func, args, kwargs, stats):
        if not future.set_running_or_notify_cancel():
            return
        started = time.monotonic()
        try:
            if delay_ms:
                time.sleep(delay_ms / 1000)
            result = func(*args, **kwargs)
        except BaseException as exc:
            stats["work_ms"] = round((time.monotonic()-started)*1000, 3)
            future.set_exception(exc)
        else:
            stats["work_ms"] = round((time.monotonic()-started)*1000, 3)
            future.set_result(result)

    @staticmethod
    def _identity(obs, stationary=None):
        ticket = obs.ticket
        fixed = obs.at_rest if stationary is None else stationary(obs)
        if (not fixed or any(obs.anchor[14:17]) or
                not 0 <= obs.now_ms-ticket.observed_ms <= MOTOR_MAX_AGE_MS):
            raise ValueError("stationary job needs fresh stopped feedback")
        return ticket.session, ticket.boot, ticket.profile_crc32, ticket.generation

    def compute(self, owner, func, *args, **kwargs):
        """Overlap the existing 15 stationary ticks with perception."""
        if self._closed or self.busy:
            raise ValueError("stationary worker unavailable")
        obs = owner.obs
        stationary = getattr(owner, "stationary", None)
        identity = self._identity(obs, stationary)
        since = time.monotonic()
        info = dict(name=getattr(func, "__name__", type(func).__name__), holds=0,
                    max_hold_gap_ms=0., state="pending")
        self.metrics.append(info)
        future = self._future = Future()
        stats = {}
        previous = obs.ticket.observed_ms
        last_hold = since
        try:
            thread = Thread(target=self._run, args=(future, self.delay_ms, func, args, kwargs, stats),
                            name="stationary-perception", daemon=True)
            try:
                thread.start()
            except RuntimeError as exc:
                raise ValueError("cannot start stationary job") from exc
            while True:
                self._wake = time.monotonic() + PERIOD/1000
                yield from owner._hold(1, stationary=True)
                now = time.monotonic()
                info["holds"] += 1
                info["max_hold_gap_ms"] = max(info["max_hold_gap_ms"], round((now-last_hold)*1000, 3))
                last_hold = now
                current = owner.obs
                if (self._closed or self._identity(current, stationary) != identity or
                        not 0 < current.ticket.observed_ms-previous <= MOTOR_MAX_AGE_MS):
                    raise ValueError("interrupted stationary job")
                previous = current.ticket.observed_ms
                if (now-since > self.timeout_ms/1000 or
                        current.now_ms-obs.now_ms > self.timeout_ms):
                    raise ValueError("stationary job timed out")
                if future.done() and (info["holds"] >= 15 or future.exception() is not None):
                    info.update(stats)
                    info["state"] = "rejected"
                    error = future.exception()
                    if isinstance(error, ValueError):
                        raise error  # Preserve a recoverable partial-view failure.
                    if error is not None:
                        raise ValueError("stationary job failed") from error
                    info["state"] = "complete"
                    return future.result()
        finally:
            if info["state"] == "pending":
                self.close()
                info["state"] = "aborted"
            info.update(elapsed_ms=round((time.monotonic()-since)*1000, 3),
                        command_wait_ms=owner.obs.now_ms-obs.now_ms)
            self._future = None

    def close(self):
        self._closed = True
        if self.busy:
            self._future.cancel()
            self._future = None
            if self.metrics[-1]["state"] == "pending":
                self.metrics[-1]["state"] = "aborted"

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
