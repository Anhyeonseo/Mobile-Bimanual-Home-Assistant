"""Single-writer policy lifecycle over one offline, clock-driven robot session.

Only the control owner calls initialize/arm/step/submit_action/switch_policy/stop.
An inference worker can read get_observation() and post_action() without owning
the simulator, its clock or a device. No ROS, CUDA or MuJoCo imports here.
"""
from __future__ import annotations

from collections import Counter, deque
from types import MappingProxyType
from uuid import uuid4

from .observation_state import OPTIONAL_TTL, RestMonitor, SensorBuffer, motor_timestamp
from .policy_executor import PolicyExecutor
from .policy_planning import MAX_AGE, PERIOD
from .policy_io import FORMATS, Action, Observation, PolicyMailbox, SensorFrame, Ticket
from .policy_runtime import _integer, proprioception
from .wire import ProtocolError

# Preserve the public import path for policy modules and replay tools.
__all__ = ["Action", "Observation", "RobotRuntime", "SensorFrame", "Ticket", "FORMATS", "OPTIONAL_TTL"]
_PRODUCING = ("ARMED", "RUNNING")
_RUNNING = (*_PRODUCING, "DRAINING", "RECOVERING")


class RobotRuntime:
    """Bounded, single-writer 50 Hz stream with per-observation action leases."""

    def __init__(self, lab, *, adapter=None, guard=None, preflight=None, sensors=None,
                 required_sensors=None, timeout_ms=320, damped_drive=False, parity=False,
                 observe_preflight=None):
        if not 100 <= _integer(timeout_ms, "timeout_ms") <= MAX_AGE:
            raise ValueError("timeout must be 100..500 ms")
        if lab.profile.calibrated or lab.profile.motion_enabled:
            raise ValueError("simulation profile required")
        if observe_preflight is not None and (not callable(observe_preflight) or preflight is None):
            raise ValueError("feedback observer needs a callable hook and path check")
        self._observe_preflight = observe_preflight
        self._executor = PolicyExecutor(
            lab, adapter=adapter, guard=guard, preflight=preflight,
            damped_drive=damped_drive, parity=parity,
        )
        if required_sensors and not callable(sensors):
            raise ValueError("required sensors have no source")
        self._lab = lab
        self._source = sensors
        self._sensors = SensorBuffer(required_sensors)
        self._rest = RestMonitor()
        self._mailbox = PolicyMailbox()
        self._session = uuid4().hex
        self._generation = self._sample = 0
        self._ready = self._closed = False
        self._timeout = timeout_ms
        self._lease = self._origin = 0
        self._reason = None
        self.events = deque(maxlen=1024)
        self.counts = Counter()
        self.names = tuple(a.name for a in lab.profile.axes[:14]) + (
            "base_vx", "base_vy", "base_yaw_rate", "lift",
        )
        has_ik = getattr(self._executor.adapter, "ik", None)
        self.formats = MappingProxyType({
            name: width for name, width in FORMATS.items() if not name.startswith("tcp_") or has_ik
        })

    @property
    def state(self):
        if self._closed:
            return "CLOSED"
        if self._executor.state == "IDLE":
            return "READY" if self._ready else "NEW"
        return self._executor.state

    @property
    def payload_evidence(self):
        """Advisory motor evidence at a fixed pitch, independent of drive rest."""
        from .policy_executor import CarryGuard
        guard = self._executor.guard
        if not isinstance(guard, CarryGuard):
            return "unmonitored"
        if guard.observer.state == "alert":
            return "alert"
        if (self.state in ("FAULT", "CLOSED", "RETIRED") or guard.last_frame is None
                or self.now_ms - guard.last_frame.t_ms > 100 or guard.observer.failed):
            return "unknown"
        return guard.observer.state

    @property
    def reason(self):
        if self.state == "FAULT":
            return self._executor.reason
        return self._reason or self._executor.reason

    @property
    def now_ms(self):
        return self._lab.now

    @property
    def remaining(self):
        return self._executor.remaining

    def is_running(self):
        return self.state in _RUNNING

    def _log(self, event, **details):
        self.counts[event] += 1
        self.events.append(dict(ms=self.now_ms, event=event, **details))

    def _sense(self):
        now = self.now_ms
        if self._source is not None:
            self._sensors.receive(now, self._source(now))
        for name in self._sensors.expire(now):
            self._log("sensor_expired", sensor=name)
        return self._sensors.missing()

    def initialize(self):
        if self.state != "NEW":
            raise ProtocolError("initialize requires a new session")
        lab = self._lab
        snap = lab.snapshot().checked()
        status = snap.status
        if (status.state != "READY" or status.queued or lab.armed or
                (status.boot, status.crc) != (lab.boot, lab.profile.crc32) or
                any(a.speed or a.moving for a in snap.axes)):
            raise ProtocolError("startup inventory or stationary state invalid")
        missing = self._sense()
        if missing:
            raise ProtocolError(f"required sensors unavailable {missing}")
        self._ready = True
        self._log("ready", profile_crc32=lab.profile.crc32)
        return self.names

    def arm(self):
        if self.state != "READY":
            raise ProtocolError("initialize before arming")
        try:
            if self._sense():
                raise ProtocolError("required sensors unavailable at arm")
            self._executor.arm()
            if self._sense():
                raise ProtocolError("expired sensor during arm")
            return self._publish(initial=True)
        except Exception:
            if self.is_running():
                self.stop("startup_failure")
            raise

    def _publish(self, *, initial=False):
        ex = self._executor
        snap = ex.latest
        now = self.now_ms
        stamp = motor_timestamp(snap, now)
        measured = tuple(self._lab.plant.to_si(snap.status.measured))
        features = ex.observation
        if initial:
            features = proprioception(measured, measured, PERIOD / 1000, previous_action=ex.applied)
        deadline = self._sensors.deadline(now)
        self._sample += 1
        ticket = Ticket(self._session, self._lab.boot, self._lab.profile.crc32,
                        self._generation, self._sample, stamp, deadline)
        if initial and self._sample == 1:
            self._origin, self._lease = stamp, stamp + self._timeout
        at_rest, base_at_rest = self._rest.update(snap, measured, ex.applied, ex.anchor)
        observation = Observation(
            ticket=ticket, now_ms=now, names=self.names, measured=measured, anchor=ex.anchor,
            applied=ex.applied, applied_ms=snap.status.applied, features=features, motors=snap.axes,
            sensors=self._sensors.snapshot(), at_rest=at_rest, base_at_rest=base_at_rest,
        )
        if self._observe_preflight is not None:
            # Keep geometry current even between inference jobs, and revoke
            # the lease on bad feedback before exposing it to a producer.
            try:
                self._observe_preflight(observation)
            except Exception:
                self.stop("preflight_feedback")
                raise
        self._mailbox.publish(observation)
        return observation

    def get_observation(self):
        return self._mailbox.latest()

    def switch_policy(self):
        """Revoke queued inference work without renewing the previous timeout."""
        self._executor.discard_unsent()
        self._mailbox.invalidate()
        self._generation += 1
        self._log("switch", generation=self._generation)
        return self._publish(initial=self._executor.observation is None)

    def post_action(self, action):
        """Queue the latest result. The control owner still has to admit it."""
        return self._mailbox.post(action, now_ms=self.now_ms, timeout_ms=self._timeout,
                                  margin_ms=self._executor.application_margin_ms)

    def submit_action(self, action):
        """Atomically validate and stage a policy output. Return admitted SI points."""
        if self.state not in _PRODUCING:
            raise ProtocolError("no active producer")
        ex = self._executor
        try:
            ticket = self._mailbox.check(action)
            expiry = action.expires_at(self._timeout)
            kind, rows = action.expand(ex.anchor)
            points = ex.submit(
                kind, rows, dt_ms=action.dt_ms, observed_ms=ticket.observed_ms,
                valid_until_ms=expiry, sequence=ex.last_sequence + 1, boot=ticket.boot,
                lift_only=action.kind == "lift",
            )
        except ValueError as error:
            self._log("rejected", error=str(error))
            raise
        except Exception:
            self.stop("admission_failure")
            raise
        self._origin, self._lease = ticket.observed_ms, expiry
        self._mailbox.accept(ticket)
        self._log("admitted", kind=action.kind, sample=ticket.sample, until_ms=expiry,
                  points=len(points), corrections=sum(bool(p.corrections) for p in points))
        return points

    def _fill_gap(self):
        ex = self._executor
        if self.now_ms + ex.application_margin_ms >= self._lease:
            # Separate an expired required stream from slow inference on an old frame.
            exhausted = self._sensors.expired_by(self._lease)
            self._reason = "sensor_deadline/" + ",".join(exhausted) if exhausted else "policy_timeout"
            self._log("timeout", reason=self._reason)
            # Acknowledge queued targets, but never extend a producer deadline.
            if ex.state == "ARMED":
                self.stop(self._reason)
            return
        hold = (*ex.anchor[:14], 0., 0., 0., ex.anchor[17])
        ex.submit("whole_body", [hold], dt_ms=PERIOD, observed_ms=self._origin,
                  sequence=ex.last_sequence + 1, valid_until_ms=self._lease, boot=self._lab.boot)
        self._log("hold")

    def _prepare_cycle(self):
        mail = self._mailbox.take()
        if mail is not None and self.state in _PRODUCING:
            try:
                self.submit_action(mail)
            except ValueError:
                pass  # A rejected replacement leaves the admitted plan and its deadline intact.
        if self.state in _PRODUCING and not self.remaining:
            self._fill_gap()

    def step(self):
        """One virtual 20 ms control period. Never invoke a predictor here."""
        if not self.is_running():
            raise ProtocolError("session is not running")
        try:
            self._prepare_cycle()
            if self.is_running():
                self._executor.step()
                self.counts["cycles"] += 1
            if self.state in (*_PRODUCING, "RECOVERING"):
                missing = self._sense()
                if missing:
                    self.stop("sensor_timeout/" + ",".join(missing))
                    return None
                if self.state in _PRODUCING:
                    return self._publish()
            self._mailbox.invalidate()
            return None
        except Exception:
            self._mailbox.invalidate()
            if self.is_running():
                self.stop("runtime_failure")
            raise

    def stop(self, reason="operator"):
        self._mailbox.invalidate()
        if not self._closed:
            self._executor.stop(reason)

    def poll_stop(self):
        if self._closed:
            raise ProtocolError("session is closed")
        return self._executor.poll_stop()

    def close(self):
        if self._closed:
            return
        try:
            # A link error can leave a FAULT with live queued motion. Allow
            # cancellation to be retried if the first attempt fails.
            if self.is_running() or (self.state == "FAULT" and not self._executor.stop_acknowledged):
                self.stop("close")
        finally:
            source, self._source = self._source, None
            if hasattr(source, "close"):
                source.close()
        self._closed = True

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
