"""End-to-end acceptance of register-mode controller builds, including failures."""
from __future__ import annotations

from collections import Counter
import math

from so101_arm_bridge.policy_runtime import PolicyRuntime, proprioception
from so101_arm_bridge.whole_body_sil import (
    ARM, FULL, GET_STATE, START, WholeBodyLab, encode,
)
from so101_arm_bridge.wire import ProtocolError
from .feedback_bus import RegisterBus, ENTRY
from .feedback_physics import trial
from .feedback_timing import run as timed
from .whole_body_validation import _policy_rows, require


def episode(lab):
    initial = lab.fresh_snapshot().checked()
    require(initial.status.state=="READY" and initial.sweep==1 and lab.plant.writes==0,
            "unexpected register boot")
    runtime = PolicyRuntime()
    measured = lab.plant.to_si(lab.arm().measured)
    peak = [0.]*18
    trace = []
    resample = 0
    for k in range(400):
        if k == resample:
            kind,rows,consume = _policy_rows(k, measured)
            runtime.submit(kind,rows,dt_ms=20,observed_ms=lab.now,start_ms=lab.now,
                           now_ms=lab.now,sequence=k+1,valid_until_ms=lab.now+len(rows)*20)
            resample = k+consume
        target, state = lab.step_policy(runtime)
        snap = lab.last_snapshot
        require(snap.sweep==k+2 and snap.mask==FULL and state.applied==lab.now,
                "wrong feedback sweep or apply time")
        require(all(a.raw==lab.motor_bus.last[i] for i,a in enumerate(snap.axes)),
                "virtual reply differs from Jetson payload")
        require(len(snap.grasp().current)==len(snap.grasp(1).current)==4,"arm projection")
        previous, measured = measured,lab.plant.to_si(state.measured)
        obs = proprioception(measured,previous,.02,previous_action=target)
        require(len(obs)==49 and all(map(math.isfinite,obs)), "invalid policy observation")
        peak = [max(p,abs(x-y)) for p,x,y in zip(peak,target,measured,strict=True)]
        trace.append(dict(t_ms=lab.now,kind=kind,sweep=snap.sweep,applied=state.applied,
                          target=target,measured=measured,axes=[
                            [a.bus,a.motor_id,a.age_us,a.position,a.speed,a.load,a.current,
                             a.voltage_v,a.temperature_c,a.error,a.moving,a.code] for a in snap.axes]))
    bus = lab.motor_bus
    require(bus.reads==401*18 and bus.max_reads==[4,4],"read coverage or schedule")
    excursion = [max(v)-min(v) for v in zip(*(r["measured"] for r in trace))]
    require(min(excursion)>.001,"command did not exercise all axes")
    require(not lab.stop().checked().stop_confirmed,"ack mistaken for measured stop")
    confirmations = []
    for _ in range(10):
        lab.advance(20)
        s = lab.fresh_snapshot().status
        require(not s.queued and not any(lab.plant.last_speeds),"drive active after stop")
        confirmations.append(s.stop_confirmed)
    require(not confirmations[0] and all(confirmations[-5:]),"stable stop missing")
    joints = max(peak[i] for i in (*range(6), *range(7,13)))
    # Compare asynchronous readings with the end target, not their local
    # setpoints. Allow 15 ms of phase + one encoder count on this trajectory.
    require(joints<.01 and max(peak[6],peak[13])<.00005 and
            max(peak[14:17])<.01 and peak[17]<.002, f"unexpected tracking error {peak}")
    return dict(commands=len(trace),duration_ms=8000,sweep_hz=50,feedback_axes=len(peak),
                observed_axes=sum(d>.001 for d in excursion),observations=49,
                reacquired_stop_ms=20*(1+confirmations.index(True)),
                max_joint_end_error_mrad=joints*1000,peak_error_si=peak,
                source_age_range_us=[min(a.age_us for a in initial.axes),
                                     max(a.age_us for a in initial.axes)],
                reads_with_start_and_stop=bus.reads,trace=trace)


def failures(factory):
    rows = []
    def check_bad_snapshot(snap):
        try:
            snap.checked()
        except ProtocolError:
            return
        raise RuntimeError("invalid measurement accepted")

    # Fail each axis, including devices with the same ID on different buses.
    probes = [(i,"drop",2) for i in range(18)]
    probes += [(6,kind,code) for kind,code in (
        ("wrong_id",3),("checksum",3),("duplicate",3),("truncated",3),("echo",3),
        ("status",4),("late",6),((9,8),4),((6,89),5),((6,136),5),((7,71),5),
        ((10,2),5),((14,127),5),((5,8),5),((1,100),5))]
    for index,failure,code in probes:
        lab = factory()
        lab.arm()
        row = list(START)
        row[14],row[17] = .02,.204
        lab.batch([(lab.now+60,row)],lab.now+150).checked()
        lab.advance(20)
        axis = lab.profile.axes[index]
        lab.motor_bus.inject[axis.bus,axis.motor_id] = failure
        lab.advance(20)
        snap = lab.snapshot()
        check_bad_snapshot(snap)
        a = snap.axes[index]
        require(a.code==code and not (snap.mask & (1<<index)) and
                all(x.code==0 for x in snap.axes if x.bus!=a.bus),"wrong bad/isolated motor")
        require(snap.status.fault=="FEEDBACK" and snap.status.queued==0 and
                not snap.status.stop_confirmed and snap.status.present==0,"fault not latched")
        lab.advance(5)
        require(not any(lab.plant.last_speeds),"nonzero drive after feedback error")
        lab.advance(75)
        require(lab.request(ARM,lab.identity()).result=="WRONG_STATE" and
                lab.read().fault=="FEEDBACK","session resumed after transport error")
        rows.append(dict(axis=axis.name,bus=a.bus,motor_id=a.motor_id,injection=failure,
                         code=code,mask=snap.mask,packet_error=a.packet_error,error=a.error))
    lab = factory(elapsed_us=900)
    lab.arm()
    original = lab.fresh_snapshot()
    try:
        lab.fresh_snapshot()
    except ProtocolError as exc:
        require("reused" in str(exc),"unexpected duplicate error")
    else:
        raise RuntimeError("duplicate sweep")
    lab.advance(15)
    midway = lab.snapshot()
    require(midway.sweep==original.sweep and midway.axes[0].age_us==original.axes[0].age_us+15000,
            "published a partial sweep")
    lab.advance(5)
    require(lab.snapshot().checked().sweep==original.sweep+1,"missing sweep at deadline")
    lab.advance(10,feedback=False)
    require(lab.read().fault=="FEEDBACK" and not any(lab.plant.last_speeds),"lost poll callback")
    lab = factory()
    lab.arm()
    # An old host state request cannot extend the command watchdog.
    data = encode(GET_STATE,202,lab.now,b"TLM1")
    damaged = data[:-4]+bytes([data[-4]^0x40])+data[-3:]
    require(not lab.exchange(damaged),"accepted damaged host frame")
    for _ in range(5):
        lab.advance(20)
        lab.snapshot()
    require(lab.read().fault=="WATCHDOG","read refreshed drive watchdog")
    lab = factory()
    lab.arm()
    lab.plant.stuck.add(3)
    target = list(START)
    target[3] = .135
    lab.batch([(lab.now+90,target)],lab.now+160).checked()
    for _ in range(6):
        lab.advance(20)
        if lab.read().fault=="TRACKING":
            break
        # A preplanned second point keeps the command watchdog independent.
        if lab.now==80:
            lab.batch([(lab.now+50,target)],lab.now+100).checked()
    require(lab.read().fault=="TRACKING" and not lab.read().queued,"elbow tracking guard")
    return dict(axis_faults=rows,deadline_us=900,late_rejected_us=901,
                duplicate_rejected=True,partial_hidden=True,missed_callback_stopped=True,
                dropped_host_request_rejected=True,watchdog_stopped=True,stuck_elbow_stopped=True)


def validate(profile, library, geometry, scene):
    events = []
    def factory(**options):
        return WholeBodyLab(profile,library,geometry,events=events,motor_bus=RegisterBus(**options))
    run = episode(factory())
    timing = timed(profile,library,geometry,events)
    faults = failures(factory)
    physical = [trial(profile,library,scene,drop,events) for drop in (False,True)]
    counts = Counter(event[0] for event in events)
    plans = [entry for kind,_,*data in events if kind=="read"
             for entry in ENTRY.iter_unpack(data[0][4:])]
    require(all(len(data[-1])<=522 for kind,_,*data in events if kind=="host"),
            "response exceeds wire budget")
    return dict(episode=run,timing=timing,faults=faults,physical=physical,
                traffic=dict(events=len(events),by_kind=dict(counts),planned_slots=len(plans))),events
