"""Jetson-side policy execution against a clocked G474 TLM1 session.

Single writer. No device opens, sleeps, learned weights or automatic rearming.
Input times are synchronized MCU milliseconds. Start a fresh session before
the 32-bit clock rolls over. The SIL port provides the clock and I/O here.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from weakref import ref

from .action_adapter import ActionAdapter
from .grasp_observer import GraspObserver
from .motion_limits import MotionLimits
from .policy_planning import MAX_AGE, MAX_ROWS, PERIOD, _resample
from .policy_runtime import _integer, proprioception
from .recovery_policy import BenchZone, RuleRecovery, valid_prefix
from .sil_protocol import FULL
from .wire import ProtocolError

LEAD = 40
STOP_TIMEOUT = 200
STOP_SAMPLES = 3


@dataclass(frozen=True)
class Point:
    at: int
    target: tuple[float, ...]
    corrections: tuple[str, ...]
    sequence: int
    kind: str


def _schedule(path, *, now, expires, receipt_ms, sequence, kind):
    """Keep the usable prefix while still checking the entire trajectory."""
    prepared = deque()
    for index, (target, corrections) in enumerate(path):
        at = now + LEAD + index * PERIOD
        if at + receipt_ms < expires:
            prepared.append(Point(at, target, corrections, sequence, kind))
    return prepared


class _RackProgress:
    """A blocked ParaFlex rack can mean contact or a jam. Never infer a grasp."""
    def __init__(self):
        self._windows = {}

    def _blocked(self, axis, applied, position, sweep, direction, *, ramp):
        """A window spans at least six independent 20 ms intervals."""
        key = axis, ramp
        window = self._windows.get(key)
        if not direction:
            self._windows.pop(key, None)
        elif window is None or window[0] != direction or abs(position - window[1]) >= 3:
            self._windows[key] = direction, position, sweep, applied
        elif ((sweep - window[2]) & 0xffffffff) >= 6:
            # A changing reference can reveal a jam during acceleration.
            # A stationary setpoint requires the full sustained lag test.
            return not ramp or direction * (applied - window[3]) >= .001
        return False

    def update(self, previous, current, applied, anchor):
        if (current.sweep - previous.sweep) & 0xffffffff != 1:
            self._windows.clear()
        for i, side in ((6, "left"), (13, "right")):
            width = current.status.measured[i] / 20_000_000
            lag, pending = applied[i] - width, anchor[i] - width
            # Require lag on both applied and pending commands. Fin compression
            # alone is normal, and says nothing about rack progress.
            error = min(abs(lag), abs(pending)) if lag * pending > 0 else 0.
            direction = -1 if lag < 0 else 1
            position = current.axes[i].position
            sustained = self._blocked(i, applied[i], position, current.sweep,
                                      direction if error >= .003 else 0, ramp=False)
            advancing = self._blocked(i, applied[i], position, current.sweep,
                                      direction if error >= .00025 else 0, ramp=True)
            if sustained or (advancing and error >= .0015):
                return f"jaw_obstruction/{side}/{'closing' if lag < 0 else 'opening'}"
        return None


class CarryGuard:
    """Opt-in for one simulated open/close/lift/carry with fixed pitch targets.

    End monitoring before deliberate release. Do not share across attempts.
    Neither the observer nor this callback issues a motor command.
    """
    def __init__(self, *, bus=0):
        if type(bus) is not int or bus not in (0,1):
            raise ValueError("expected an arm bus")
        self.bus = bus
        self.observer = GraspObserver()
        self.last_frame = None

    def observe_stop(self, snapshot):
        """Continue passive sensing with no recovery, motor write or re-arm."""
        if self.observer.failed or self.observer.state == "alert":
            return
        self.last_frame = snapshot.grasp(bus=self.bus)
        self.observer.update(self.last_frame)

    def __call__(self,snapshot):
        self.last_frame = snapshot.grasp(bus=self.bus)
        state = self.observer.update(self.last_frame)
        if self.observer.failed:
            raise ProtocolError("grasp monitor invalidated")
        if state=="alert":
            return "grasp_alert"
        return None


class RecoveryGuard(CarryGuard):
    """Opt-in only. A soft load alert may transfer control before a hard STOP."""
    def __init__(self,zone):
        if not isinstance(zone,BenchZone):
            raise ValueError("expected bench permissions")
        super().__init__(bus=0)
        self.zone = zone
        self._finish = False

    def request_setdown(self):
        """The task wants to end a normal carry on the known support surface."""
        self._finish = True

    def __call__(self,snapshot):
        reason = super().__call__(snapshot)
        if reason=="grasp_alert":
            return RuleRecovery(self.zone,self.observer.baseline,reason)
        if self._finish:
            if self.observer.state!="held":
                return "load_not_confirmed"
            return RuleRecovery(self.zone,self.observer.baseline,"set_down")
        return None


class PolicyExecutor:
    """An accepted replacement supersedes only the not-yet-sent suffix.

    The last acknowledged setpoint anchors new requests. STOP cancels both
    queues. A failed submission leaves the former chunk and its expiry intact.
    """
    def __init__(self, lab, *, adapter=None, joint_ranges=None, guard=None, preflight=None, damped_drive=False, parity=False):
        if lab.motor_bus is None or lab.profile.motion_enabled:
            raise ValueError("requires an offline TLM1 session")
        self.lab = lab
        if preflight is not None and not callable(preflight):
            raise ValueError("preflight must be callable")
        self._preflight = preflight
        self.adapter = adapter if adapter is not None else ActionAdapter()
        self.joint_ranges = joint_ranges
        self.damped_drive = damped_drive
        self.parity = parity
        self._racks = _RackProgress() if parity else None
        self._rack_steps = (0., 0.)
        if parity != getattr(lab,"parity",False):
            raise ValueError("motion limits and firmware must match")
        self.limits = MotionLimits(lab.plant.to_wire,joint_ranges,damped_drive=damped_drive,parity=parity)
        if guard is not None and not callable(guard):
            raise ValueError("guard must be callable")
        self.guard = guard
        self._recovery = None
        self._zone = guard.zone if type(guard) is RecoveryGuard else None
        # Delayed ports need the final application receipt before the MCU
        # watchdog expires. Never extend a producer deadline to make it fit.
        self._receipt_ms = _integer(getattr(lab,"final_receipt_ms",0),"final_receipt_ms")
        if self._receipt_ms>PERIOD:
            raise ValueError("unsupported final receipt latency")
        self._boots = {lab.boot}
        self._past_guards = []
        self.state = "IDLE"
        self.reason = None
        self.stable_stop = False
        self._quiet = 0
        self._stopped_at = None
        self._sequence = self._observed = -1
        self._local = deque()
        self._sent = deque()
        self._applied_at = 0
        self._expires = 0
        self.latest = self.observation = None
        self.anchor = self.applied = None
        self.events = deque(maxlen=2048)

    @property
    def remaining(self):
        return len(self._local)

    @property
    def last_sequence(self):
        return self._sequence

    @property
    def stop_acknowledged(self):
        """A queue cancellation receipt, independent of stationary confirmation."""
        return self._stopped_at is not None

    @property
    def application_margin_ms(self):
        return LEAD+self._receipt_ms

    def discard_unsent(self):
        """On a producer change, preserve only the controller's commitments."""
        if self.state not in ("ARMED","RUNNING"):
            raise ProtocolError("cannot replace this plan")
        self._record("discard",count=len(self._local))
        self._local.clear()

    def _check_path(self,points):
        if self._preflight is None:
            return
        now = self.lab.now
        anchor_ms = max(now,self._sent[-1].at) if self._sent else now
        self._preflight(self.anchor,tuple(points),now_ms=now,anchor_ms=anchor_ms)
        if self.lab.now!=now:
            raise ProtocolError("clock advanced during path validation")

    def _record(self, what, **details):
        self.events.append(dict(ms=self.lab.now,event=what,state=self.state,**details))

    def arm(self):
        if self.state!="IDLE":
            raise ProtocolError("new session required")
        first = self.lab.fresh_snapshot()
        if first.status.state!="READY" or first.status.queued or any(a.moving or a.speed for a in first.axes):
            raise ProtocolError("arm requires stationary READY snapshot")
        self.latest = first
        self.anchor = self.applied = tuple(self.lab.plant.to_si(first.status.measured))
        self.limits.condition(self.anchor,self.anchor)
        try:
            ack = self.lab.arm()
            if ack.state!="ACTIVE" or ack.queued or ack.measured!=first.status.measured:
                raise ProtocolError("unexpected ARM acknowledgement")
        except Exception as exc:
            self._fault(exc)
            raise
        self._next = self.lab.now
        self.state = "ARMED"
        self._record("arm",sweep=first.sweep)
        return first

    def _admission_deadline(self, now, rows, *, dt_ms, observed_ms, sequence, valid_until_ms, boot):
        """Check session, ordering and lifetime before invoking the adapter."""
        if boot is not None or len(self._boots) > 1:
            if type(boot) is not int or boot != self.lab.boot:
                raise ValueError("policy boot mismatch")
        _integer(sequence, "sequence")
        _integer(dt_ms, "dt_ms", 1)
        _integer(observed_ms, "observed_ms")
        _integer(valid_until_ms, "valid_until_ms", 1)
        if sequence <= self._sequence or not self._observed <= observed_ms <= now:
            raise ValueError("out-of-order policy result")
        if not 1 <= len(rows) <= MAX_ROWS or not 1 <= dt_ms <= 200:
            raise ValueError("invalid horizon or policy period")
        expires = min(valid_until_ms, observed_ms + MAX_AGE)
        if now + self.application_margin_ms >= expires or now + MAX_AGE >= 2**32:
            raise ValueError("no time for an unexpired application")
        return expires

    def submit(self, kind, rows, *, dt_ms, observed_ms, sequence, valid_until_ms, boot=None, lift_only=False):
        """Validate a whole chunk before replacing the outstanding local plan."""
        if self.state not in ("ARMED", "RUNNING"):
            raise ProtocolError("executor is not armed")
        try:
            now = self.lab.now
            expires = self._admission_deadline(
                now, rows, dt_ms=dt_ms, observed_ms=observed_ms, sequence=sequence,
                valid_until_ms=valid_until_ms, boot=boot)
            endpoints = self.adapter.convert(kind, rows, anchor=self.anchor, dt_ms=dt_ms)
            lift = self.latest.status.measured[17] / 1e6 if self.parity else None
            racks = (tuple(self.latest.status.measured[i] / 20_000_000 for i in (6, 13))
                     if self.parity else None)
            path = _resample(self.anchor, endpoints, dt_ms, self.limits,
                             lift_position=lift, lift_only=lift_only, rack_widths=racks,
                             rack_steps=self._rack_steps, incremental_racks=kind in ("velocity", "joint_delta"))
            prepared = _schedule(path, now=now, expires=expires, receipt_ms=self._receipt_ms,
                                 sequence=sequence, kind=kind)
            if not prepared or self.lab.now != now or now != self._next:
                raise ValueError("missed planning window")
            self._check_path(prepared)
        except (TypeError, ValueError, OverflowError) as exc:
            self._record("reject", error=str(exc))
            raise ValueError(str(exc)) from exc

        # Only a successfully checked replacement may change the active lease.
        replaced = len(self._local)
        self._local = prepared
        self._expires, self._sequence, self._observed = expires, sequence, observed_ms
        self.state = "RUNNING"
        self._record("admit", sequence=sequence, kind=kind, replaced=replaced,
                     scheduled=len(prepared), valid_until_ms=expires)
        return tuple(prepared)

    def _rechecking(self, status):
        """An isolated read gap already cancelled motion at the MCU.

        Accept only the cancellation, never use these bytes as an observation.
        A queued command crossing that stop may receive WRONG_STATE.
        """
        return (self.parity and status.state == "STOP_LATCHED" and
                status.fault == "RECHECK" and status.result in ("OK", "WRONG_STATE") and
                not status.queued and not status.stop_confirmed and not status.present and
                (status.boot, status.session, status.epoch, status.crc) ==
                (self.lab.boot, self.lab.session, self.lab.epoch, self.lab.profile.crc32) and
                0 <= self.lab.now - status.now <= PERIOD)

    def _reconcile(self,status):
        status.checked()
        if status.state!="ACTIVE" or status.present!=FULL:
            raise ProtocolError("inactive or incomplete command acknowledgement")
        while self._sent and self._sent[0].at<=status.now:
            applied = self._sent.popleft()
            self._applied_at, self.applied = applied.at,applied.target
        if status.applied!=self._applied_at or status.queued!=len(self._sent):
            raise ProtocolError("MCU application or queue diverged")

    def _read_at(self,end):
        if hasattr(self.lab,"observe_at"):
            return self.lab.observe_at(end)
        self.lab.advance(end-self.lab.now)
        return self.lab.snapshot()

    def _check_new(self,snap):
        prior = self.latest
        status = snap.status
        if ((status.boot,status.session,status.epoch,status.crc) !=
                (self.lab.boot,self.lab.session,self.lab.epoch,self.lab.profile.crc32) or
                (status.fault!="OK") != (status.state=="FAULT") or
                status.now+snap.transit_ms!=self.lab.now or snap.transit_ms<0 or
                status.age+snap.transit_ms>40 or
                (prior is not None and status.now<=prior.status.now)):
            raise ProtocolError("wrong session, fault or time on TLM1 feedback")
        if prior is not None and not 0 < ((snap.sweep-prior.sweep)&0xffffffff) < 0x80000000:
            raise ProtocolError("reused or reordered TLM1 feedback")
        if (not snap.sweep or snap.mask!=FULL or snap.status.present!=FULL or
                snap.status.result!="OK" or len(snap.axes)!=18 or
                any(a.code or not a.plausible() or (a.bus,a.motor_id)!=(b.bus,b.motor_id)
                    for a,b in zip(snap.axes,self.lab.profile.axes,strict=True)) or
                max(a.age_us for a in snap.axes)+1000*snap.transit_ms>40000):
            raise ProtocolError("invalid or expired TLM1 sweep")

    @property
    def recovery_phase(self):
        return self._recovery.phase if self._recovery is not None else None

    def _take_over(self,rule):
        # A delayed TLM1 may include a target that has since become due. Do
        # not confuse it with the single point still committed in the future.
        now = self.lab.now
        future = [point.at for point in self._sent if point.at>now]
        prefix = [self.applied,*(point.target for point in self._sent)]
        if (self.state!="RUNNING" or self._zone is not rule.zone or future!=[now+PERIOD] or
                not valid_prefix(prefix) or self.anchor!=prefix[-1]):
            self.stop("unsafe_recovery_prefix")
            return
        self._record("takeover",trigger=rule.trigger,discarded=len(self._local),
                     committed=future[0])
        self._local.clear()
        self._recovery = rule
        self.state = "RECOVERING"

    def _recovery_point(self,snap):
        now = self.lab.now
        if self._local or self.state!="RECOVERING" or now!=self._next:
            raise ProtocolError("recovery lost ownership of the control cycle")
        frame = snap.grasp(bus=0)
        decision = self._recovery.update(frame,self.lab.plant.to_si(snap.status.measured),
                                         self.anchor,now)
        self._record("recovery",phase=decision.phase,evidence=self._recovery.classification,
                     sample_ms=frame.t_ms,reason=decision.reason)
        if decision.reason:
            self.stop(decision.reason)
            return
        # Only a single point may follow each fresh observation. This path
        # cannot enter through public submit() or the policy's custom adapter.
        target,changes = self.limits.condition(self.anchor,decision.target,PERIOD)
        opening = target[6]-self.anchor[6]
        descent = self.anchor[17]-target[17]
        if (changes or any(a!=b for i,(a,b) in enumerate(zip(self.anchor,target,strict=True))
                           if i not in (6,17)) or
                not 0<=opening<=.00061+1e-12 or not 0<=descent<=.0008+1e-12 or
                target[6]>.044 or target[17]<.200 or
                (opening and (not self._zone.allow_release or decision.phase not in ("OPEN","CHECK"))) or
                (descent and (not self._zone.allow_lower or decision.phase not in ("LOWER","SUPPORT"))) or
                now+100>=2**32):
            raise ProtocolError("invalid recovery endpoint")
        self._sequence += 1
        self._expires = now+80
        self._local.append(Point(now+LEAD,target,(),self._sequence,"recovery"))

    def step(self):
        """Send at most one point. If the producer ends, drain accepted points then stop."""
        if self.state not in ("ARMED","RUNNING","DRAINING","RECOVERING"):
            raise ProtocolError("cannot step a stopped executor")
        try:
            now = self.lab.now
            if now!=self._next:
                raise ProtocolError("missed control cycle")
            if self._local:
                point = self._local[0]
                if point.at!=now+LEAD or point.at>=self._expires:
                    raise ProtocolError("unusable policy deadline")
                # Recheck the committed prefix and current segment against
                # the latest scene, including recovery and watchdog holds.
                self._check_path((point,))
                ack = self.lab.batch([(point.at,point.target)],min(self._expires,now+80))
                if self._rechecking(ack):
                    self.stop("feedback_recheck")
                    return None
                self._sent.append(point)
                self._reconcile(ack)
                # Replans, rejected chunks and unsent tails cannot build speed.
                if self.parity:
                    self._rack_steps = tuple(point.target[i] - self.anchor[i] for i in (6, 13))
                self.anchor = point.target
                self._local.popleft()
                self._record("send",sequence=point.sequence,kind=point.kind,at=point.at,
                             corrections=point.corrections,target=point.target)
            elif self._sent:
                # A changed scene can invalidate an acknowledged command even
                # when no new command is due. Cancel it before the next tick.
                future = tuple(p for p in self._sent if p.at>now)
                if self._preflight is not None and future:
                    self._preflight(self.applied,future,now_ms=now,anchor_ms=now)
                    if self.lab.now!=now:
                        raise ProtocolError("clock advanced during drain validation")
                self.state = "DRAINING"
            else:
                raise ProtocolError("no current policy action")
            self._next = now+PERIOD
            snap = self._read_at(self._next)
            if self._rechecking(snap.status):
                self.stop("feedback_recheck")
                return None
            snap.checked()
            self._check_new(snap)
            self._reconcile(snap.status)
            obstruction = (self._racks.update(self.latest, snap, self.applied, self.anchor)
                           if self._racks is not None else None)
            before = self.latest.status
            dt = (snap.status.now-snap.status.age)-(before.now-before.age)
            self.observation = proprioception(self.lab.plant.to_si(snap.status.measured),
                self.lab.plant.to_si(before.measured),dt/1000,previous_action=self.applied)
            self.latest = snap
            self._record("feedback",sweep=snap.sweep,applied=snap.status.applied,
                         queued=snap.status.queued,measured=snap.status.measured)
            if obstruction:
                self.stop(obstruction)
            elif self._recovery is None:
                reason = self.guard(snap) if self.guard is not None else None
                if type(reason) is RuleRecovery and type(self.guard) is RecoveryGuard:
                    self._take_over(reason)
                elif reason:
                    self.stop(str(reason))
                elif not self._local and not self._sent:
                    self.stop("plan_complete")
            if self.state=="RECOVERING":
                self._recovery_point(snap)
            return snap
        except Exception as exc:
            self._fault(exc)
            raise

    def _fault(self,exc):
        self.state = "FAULT"
        try:
            self.stop(str(exc))
        except Exception as stop_error:
            self._record("stop_failed",error=str(stop_error))

    def stop(self, reason="requested"):
        """Cancel local and MCU queues. An ACK never implies mechanical rest."""
        self._local.clear()
        self._sent.clear()
        if self._stopped_at is not None:
            return
        self.reason = str(reason)
        self._stopped_at = self.lab.now
        self._quiet = 0
        self.stable_stop = False
        try:
            ack = self.lab.stop()
            if ack.result!="OK" or ack.state not in ("STOP_LATCHED","FAULT") or ack.queued:
                raise ProtocolError("STOP not acknowledged")
            if ack.state=="FAULT" or self.state=="FAULT":
                self.state = "FAULT"
            else:
                self.state = "STOPPING"
            self._record("stop",reason=self.reason,mcu_fault=ack.fault)
        except Exception:
            self.state = "FAULT"
            self._stopped_at = None  # allow another explicit STOP on a broken link
            raise

    def _rest_consistent(self, axes, consecutive):
        """Cross-check the MCU proof against a fixed host encoder bracket."""
        if not self._quiet or not consecutive:
            self._stop_anchor = tuple(a.position for a in axes)
            self._stop_edges = [0] * len(axes)
            return True
        for i, (axis, origin) in enumerate(zip(axes, self._stop_anchor, strict=True)):
            delta = (axis.position - origin + 2048) % 4096 - 2048
            if not delta:
                continue
            if i == 17 or abs(delta) > 1 or self._stop_edges[i] not in (0, delta):
                return False
            self._stop_edges[i] = delta
        return True

    def poll_stop(self):
        """Require three contiguous, fresh, stationary observations, and revoke on motion."""
        if self._stopped_at is None or self.state=="RETIRED":
            raise ProtocolError("no acknowledged stop for live session")
        try:
            snap = self._read_at(self.lab.now+PERIOD)
            status = snap.status
            if status.state not in ("STOP_LATCHED","FAULT") or status.queued:
                raise ProtocolError("controller did not remain stopped")
            if status.fault == "RECHECK" and self._rechecking(status):
                # Incomplete feedback is diagnostic only. Never advance the
                # latest valid snapshot or preserve a pending rest proof.
                self._quiet = 0
            else:
                self._check_new(snap)
                consecutive = self.latest is not None and snap.sweep==self.latest.sweep+1
                self.latest = snap
                if isinstance(self.guard, CarryGuard) and status.fault == "OK":
                    self.guard.observe_stop(snap)
                quiet = status.stop_confirmed and not any(a.speed or a.moving for a in snap.axes)
                if quiet and self.parity:
                    quiet = self._rest_consistent(snap.axes, consecutive)
                self._quiet = (self._quiet+1 if consecutive else 1) if quiet else 0
            self.stable_stop = self._quiet>=STOP_SAMPLES
            if status.state=="FAULT" or self.state=="FAULT":
                self.state = "FAULT"
            elif self.stable_stop:
                self.state = "STOPPED"
            elif self.lab.now-self._stopped_at>=STOP_TIMEOUT:
                self.state = "UNCONFIRMED"
            else:
                self.state = "STOPPING"
            self._record("stop_check",sweep=snap.sweep,confirmed=status.stop_confirmed,
                         stable=self.stable_stop,mcu_fault=status.fault)
            return snap
        except Exception:
            self._quiet = 0
            self.stable_stop = False
            self.state = "FAULT"
            raise

    def recover(self, fresh_lab, *, guard=None, preflight=None):
        """Explicit handover to a newly booted, still unarmed, compatible session."""
        if (self.state!="STOPPED" or not self.stable_stop or
                self.lab.now-self.latest.status.now>PERIOD or
                fresh_lab.boot in self._boots or fresh_lab.profile.crc32!=self.lab.profile.crc32):
            raise ProtocolError("recovery requires fresh stable stop and different compatible boot")
        old = self.lab.snapshot().checked()
        new = fresh_lab.snapshot().checked()
        if (old.status.state!="STOP_LATCHED" or old.status.queued or not old.status.stop_confirmed or
                old.sweep!=self.latest.sweep or new.status.state!="READY" or new.status.queued or
                new.status.session or new.status.epoch or fresh_lab.armed or
                any(a.speed or a.moving for a in (*old.axes,*new.axes))):
            raise ProtocolError("handover requires a stationary old and new session")
        # Inspect the owning instance too. Each obj.method lookup creates a
        # new method object, but keeps the old observer's accumulated samples.
        owner = getattr(self.guard,"__self__",self.guard)
        new_owner = getattr(guard,"__self__",guard)
        if self.guard is not None and (not callable(guard) or new_owner is owner or
                any(previous() is new_owner for previous in self._past_guards)):
            raise ProtocolError("supply a new guard for this session")
        if self._preflight is not None and (preflight is None or
                getattr(preflight,"__self__",preflight) is getattr(self._preflight,"__self__",self._preflight)):
            raise ProtocolError("supply a new path checker for the new plant")
        successor = type(self)(fresh_lab,adapter=self.adapter,joint_ranges=self.joint_ranges,
                               guard=guard,preflight=preflight,damped_drive=self.damped_drive,parity=self.parity)
        successor._boots.update(self._boots)
        # Do not keep retired observer closures and their robot models alive.
        successor._past_guards = [r for r in self._past_guards if r() is not None]
        if owner is not None:
            try:
                successor._past_guards.append(ref(owner))
            except TypeError:  # some slotted callable instances have no weakref support
                successor._past_guards.append(lambda: owner)
        self.state = "RETIRED"
        self._record("handover",boot=fresh_lab.boot)
        return successor
