"""Matched Step 2 and Step 3 episodes on the same continuous MuJoCo plant."""
from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import os

import numpy as np

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.policy_executor import CarryGuard, PolicyExecutor, RecoveryGuard
from so101_arm_bridge.recovery_policy import BenchZone
from so101_arm_bridge.whole_body_sil import WholeBodyLab
from so101_arm_bridge.wire import ProtocolError
from . import grasp_bench
from .executor_physics import (CARRY_END, PERIOD, SCRIPT_END, _MonitoredPlant,
                               _command, _fixture, _truth)
from .executor_timing import DelayedLab
from .feedback_physics import PhysicsBus
from .feedback_postflight import _REFERENCE
from .physics_scene import LAYOUT, PROFILE
from .whole_body_validation import require


class PerturbedBus(PhysicsBus):
    """Brief measured-current bias, with the physical load left unchanged."""
    disturbance = None

    def raw(self,plant,i,now):
        data = super().raw(plant,i,now)
        if self.disturbance and self.disturbance[0]<=now<self.disturbance[1] and i in (1,2,4):
            return data[:13]+b"\0\0"
        return data


def _trial(job,*,events=None):
    name,condition,mode,timed,bias,library,scene = job
    model,fins = _fixture(scene,condition)
    bus = PerturbedBus()
    port = DelayedLab if timed else WholeBodyLab
    lab = port(load_profile(PROFILE),library,LAYOUT,motor_bus=bus,events=events,
               plant_factory=lambda p,g:_MonitoredPlant(p,g,model,bench=True))
    data = lab.plant.data
    initial = data.body("block").xpos[2]
    fixed = {model.geom(i).name for i in range(model.ngeom) if model.geom_bodyid[i]==0}
    guard = (RecoveryGuard(BenchZone(allow_release=True,allow_lower=True))
             if mode=="recovery" else CarryGuard())
    ex = PolicyExecutor(lab,guard=guard)
    ex.arm()
    origin = lab.now+PERIOD
    if bias:
        bus.disturbance = (origin+3950,origin+3950+bias)
    trace,truth,prefix,stops = [],[],[],{}
    alert = stopped = separated = recontact = None
    phases = []
    opened_at = supported_at_open = None
    drive_writes = 0
    settled_loss = None
    while lab.now-origin < max(SCRIPT_END,(stopped or 0)+1000):
        ms = lab.now-origin+PERIOD
        lab.plant.contacts.clear()
        if ms<=CARRY_END:
            model.geom_friction[fins,0] = grasp_bench.friction(condition,max(0.,(ms-PERIOD)/1000))
        if stopped is None:
            if ex.state in ("ARMED","RUNNING"):
                require(ms<=CARRY_END,"task continued after handoff")
                if ms==CARRY_END and mode=="recovery":
                    guard.request_setdown()
                ex.submit("whole_body",[_command(condition,min(ms+PERIOD,CARRY_END))],
                          dt_ms=PERIOD,observed_ms=lab.now,sequence=ms//PERIOD+1,
                          valid_until_ms=lab.now+100)
            try:
                snap = ex.step()
            except ProtocolError:
                # Track actual C tracking failure as an outcome, never hide a
                # communication, guard, deadline or internal programming error.
                require(lab.read().fault=="TRACKING" or ex.reason=="grasp monitor invalidated",
                        f"unexpected recovery protocol failure {name} {ms} {ex.reason}")
                snap = lab.snapshot()
            if mode=="baseline" and ms==CARRY_END and ex.state=="RUNNING":
                ex.stop("script_end")
            if ex.state not in ("RUNNING","RECOVERING"):
                stopped = ms
                ack = lab.read()
                require(not ack.queued and not ex.remaining and ack.state in ("STOP_LATCHED","FAULT"),
                        "outstanding movement on STOP")
                lab.plant.stopped = True
        else:
            snap = ex.poll_stop()
            require(not snap.status.queued and not any(lab.plant.last_speeds),"post-stop drive")
            drive_writes += 4
            if ms-stopped in (200,1000):
                stops[ms-stopped] = ex.state
        require(lab.now==ms+origin,"clock drift")
        if alert is None and guard.observer.alert_ms is not None:
            alert = ms
        if ms<=min(alert if alert is not None else CARRY_END,CARRY_END):
            prefix.append((snap.sweep,snap.status.measured,tuple(a.raw for a in snap.axes)))
        phase = "STOP" if stopped is not None else ex.recovery_phase or "CARRY"
        if not phases or phases[-1][1]!=phase:
            phases.append((ms,phase))
        # Independent ground truth, obtained only after the control decision.
        row = _truth(model,data,initial,ms)
        if ms<=CARRY_END:
            truth.append(row)
        if (ms>CARRY_END and row[1]>8 and not row[5] and not row[4]
                and settled_loss is None):
            settled_loss = ms
        touch = any("payload" in pair and fixed.isdisjoint(pair) for pair in lab.plant.contacts)
        if alert is not None and alert<ms<=SCRIPT_END:
            if not touch and separated is None:
                separated = ms
            if touch and separated is not None and recontact is None:
                recontact = ms
        if phase=="OPEN" and opened_at is None:
            opened_at,supported_at_open = ms,bool(row[4])
        if ms<=SCRIPT_END:
            motors = [snap.axes[i] for i in (6,1,2,4)]
            raw = [a.current for a in motors]
            effort = -raw[1]+raw[2]+raw[3]
            raw_base = guard.observer.baseline
            measured = lab.plant.to_si(snap.status.measured)
            trace.append(dict(ms=ms,phase=phase,state=ex.state,alert=alert is not None,
                              effort=effort-raw_base[1] if raw_base else 0.,
                              width_mm=round(1000*measured[6],4),lift_mm=round(1000*measured[17],4),
                              rise_mm=round(float(row[1]),4),contact=bool(touch),supported=bool(row[4]),
                              positions=[a.position for a in motors],currents=raw))
    require(stopped is not None and lab.plant.stop_writes==drive_writes,"post-stop coverage")
    score = grasp_bench.label(np.asarray(truth))
    window = trace[-25:]
    final_supported = all(f["supported"] for f in window)
    final_clear = not any(f["contact"] for f in window)
    final_stopped = all(f["state"]=="STOPPED" for f in window)
    return dict(name=name,mode=mode,case=condition.case,mass_g=condition.grams,
                modulus_mpa=condition.modulus,delay=timed,bias_ms=bias,
                family=condition.family,offset_mm=[condition.dx_mm,condition.dy_mm],
                close_mm=condition.close_mm,pan_rad=condition.pan_rad,
                rise_m=condition.rise_m,rise_time_s=condition.rise_time_s,
                carry=score["state"],loss_ms=score["loss_ms"],alert_ms=alert,
                stop_ms=stopped,reason=ex.reason,phases=phases,
                evidence=next((r["evidence"] for r in reversed(ex.events)
                               if r["event"]=="recovery"),None),
                opening_ms=opened_at,table_at_opening=supported_at_open,
                airborne_without_finger_contact_after_carry_ms=settled_loss,
                first_clear_ms=separated,recontact_ms=recontact,
                contact_windows_after_carry=sum(f["contact"] for f in trace if f["ms"]>CARRY_END),
                off_bench=any(f["rise_mm"] < -100 for f in trace),
                final_supported=final_supported,final_clear=final_clear,final_stopped=final_stopped,
                supported_clear_stopped=final_supported and final_clear and final_stopped,
                stop_200ms=stops[200],stop_1000ms=stops[1000],fault=lab.read().fault,
                zero_drive_writes=drive_writes),prefix,trace


def conditions():
    """The selection is independent of the measured outcomes."""
    plan = list(grasp_bench.plan())
    hf = {c.split:c.modulus for c in plan if c.split.startswith("hf_")}
    for index in _REFERENCE:
        yield "previous",f"STEP 2 · {index}",plan[index],False,0
    yield "normal","40 g · 정상 운반",plan[0],False,0
    for split,modulus in hf.items():
        for i in (0,2):
            case = replace(plan[i],modulus=modulus,split=split)
            label = "정상 운반" if i==0 else "마찰 급락"
            yield "hf_pilot",f"40 g · HF {split[-2:].upper().strip('_')} · {label}",case,False,0
    for i,bias,delayed in ((0,80,False),(0,80,True),(0,0,True),(2,0,True),(0,1200,False)):
        label = f"팔 전류 누락 {bias} ms" if bias else ("정상 운반" if i==0 else "마찰 급락")
        link = "지연" if delayed else "즉시"
        yield "stress",f"40 g · {link} · {label}",plan[i],delayed,bias
    for i,c in enumerate(plan):
        if c.split.startswith("hf_") and c.case in ("dry","sudden","gradual"):
            yield "expanded",f"{c.grams} g · {c.split.upper()} · {c.case} · {i}",c,False,0

    # Separate combinations fixed after developing on the 91 pairs above.
    # No condition attributes are supplied to the recovery policy.
    for j,(grams,dx,dy) in enumerate(((45,-1.25,.6),(90,.75,-.4),(130,-.5,-1.2),(160,1.2,.3))):
        split = "hf_xy" if j%2==0 else "hf_z"
        for case in ("dry","sudden","gradual"):
            c = replace(plan[0],family=40+j,grams=grams,modulus=hf[split],case=case,
                        dx_mm=dx,dy_mm=dy,pan_rad=.14,rise_time_s=1.65,rise_m=.055,split="additional")
            yield "additional",f"추가 · {grams} g · {split.upper()} · {case}",c,False,0


def _pair(job):
    group,name,c,timed,bias,library,scene = job
    base,signals_b,trace_b = _trial((name,c,"baseline",timed,bias,library,scene))
    rule,signals_r,trace_r = _trial((name,c,"recovery",timed,bias,library,scene))
    require(signals_b==signals_r and base["alert_ms"]==rule["alert_ms"],
            f"pre-decision measurements differ for {name}")
    require(len(trace_b)==len(trace_r)==481,"incomplete observation window")
    return (dict(group=group,name=name,prefix_samples=len(signals_b),baseline=base,recovery=rule),
            dict(name=name,baseline=trace_b,recovery=trace_r))


def summary(records):
    return dict(trials=len(records),alerts=sum(r["alert_ms"] is not None for r in records),
                lost_during_carry=sum(r["carry"]=="lost" for r in records),
                stopped_1000ms=sum(r["stop_1000ms"]=="STOPPED" for r in records),
                opened=sum(r["opening_ms"] is not None for r in records),
                opening_without_table=sum(r["table_at_opening"] is False for r in records),
                airborne_after_carry=sum(r["airborne_without_finger_contact_after_carry_ms"] is not None
                                         for r in records),
                contact_after_carry=sum(r["contact_windows_after_carry"]>0 for r in records),
                recontacts=sum(r["recontact_ms"] is not None for r in records),
                faults=sum(r["fault"]!="OK" for r in records),
                **{k:sum(r[k] for r in records) for k in
                   ("off_bench","final_supported","final_clear","final_stopped","supported_clear_stopped")})


def run(library,scene,*,workers=8):
    jobs = [(*case,library,scene) for case in conditions()]
    pairs,traces = [],[]
    with ProcessPoolExecutor(max_workers=min(workers,os.cpu_count() or 1)) as pool:
        for pair,trace in pool.map(_pair,jobs):
            pairs.append(pair)
            traces.append(trace)
            if len(pairs)%10==0 or len(pairs)==len(jobs):
                print(f"  MuJoCo · {len(pairs)}/{len(jobs)}쌍",flush=True)
    groups = {group:{mode:summary([p[mode] for p in pairs if p["group"]==group])
                     for mode in ("baseline","recovery")}
              for group in dict.fromkeys(p["group"] for p in pairs)}
    subsets = {}
    for group in ("expanded","additional"):
        for alerts in (True,False):
            subset = [p for p in pairs if p["group"]==group and
                      (p["baseline"]["alert_ms"] is not None)==alerts]
            key = group+("_alert" if alerts else "_no_alert")
            subsets[key] = {mode:summary([p[mode] for p in subset]) for mode in ("baseline","recovery")}
            metric = "supported_clear_stopped"
            subsets[key]["gained"] = sum(not p["baseline"][metric] and p["recovery"][metric] for p in subset)
            subsets[key]["lost"] = sum(p["baseline"][metric] and not p["recovery"][metric] for p in subset)
    return dict(groups=groups,subsets=subsets,cases=pairs,matched_pairs=len(pairs)),traces


def compare_arm(library,arm,scene):
    """Replay all bytes on representative open, set-down and ambiguity paths."""
    results = []
    for group,name,c,delayed,bias in conditions():
        if not ((group=="hf_pilot" and c.case=="sudden" and c.split=="hf_xy") or
                (group=="stress" and (delayed and bias==80 or bias==1200))):
            continue
        native_events,arm_events = [],[]
        job = (name,c,"recovery",delayed,bias)
        native = _trial((*job,library,scene),events=native_events)
        match = _trial((*job,arm,scene),events=arm_events)
        require(native==match and native_events==arm_events,"Cortex-M4 recovery mismatch")
        results.append(dict(name=name,events=len(native_events),reason=native[0]["reason"],
                            phases=native[0]["phases"],identical=True))
    require(len(results)==3,"missing Cortex-M4 comparison")
    return results


def check(results,step2):
    """Gate protocol invariants separately from physical trial outcomes."""
    pairs = results["cases"]
    require(len(pairs)==results["matched_pairs"]==103 and len({p["name"] for p in pairs})==103,
            "expected 91 development and 12 additional pairs")
    previous = [p["baseline"] for p in pairs if p["group"]=="previous"]
    require(len(previous)==len(step2["guarded"]["cases"])==9,"missing original incident")
    for p,reference in zip(previous,step2["guarded"]["cases"],strict=True):
        require((p["name"],p["alert_ms"],p["stop_ms"],p["carry"])==
                (f"STEP 2 · {reference['trial']}",reference["first_alert_received_ms"],
                 reference["stop_requested_ms"],reference["carry"]),"baseline did not reproduce")
    for pair in pairs:
        r = pair["recovery"]
        start = r["alert_ms"] if r["alert_ms"] is not None else CARRY_END
        require(0<=r["stop_ms"]-start<=4800 and pair["prefix_samples"]==start//PERIOD+1,
                "takeover deadline or paired observation history changed")
        require(all(mode["zero_drive_writes"]>=200 for mode in (pair["baseline"],r)),
                "insufficient stopped drive observations")
        phases = [p for _,p in r["phases"]]
        if "LOWER" in phases:
            require(r["evidence"]=="LOADED","lowered without positive load")
        if "OPEN" in phases:
            require(r["evidence"]=="RESIDUAL" or
                    ("SUPPORT" in phases and phases.index("SUPPORT")<phases.index("OPEN")),
                    "opened without support evidence")
        require(phases[-1]=="STOP" and phases.count("STOP")==1,"non-terminal STOP")
    pilot = results["groups"]["hf_pilot"]["recovery"]
    require(pilot["trials"]==4 and pilot["supported_clear_stopped"]==4,
            "HF pilot did not end with a supported, clear object and stationary robot")
    return dict(control_contract=True,step2_incidents_reproduced=True,
                every_opening_table_supported=all(p["recovery"]["table_at_opening"] is not False
                                                  for p in pairs),
                every_trial_supported_clear_stopped=all(p["recovery"]["supported_clear_stopped"]
                                                        for p in pairs),
                no_grasp_losses=all(p["recovery"]["loss_ms"] is None for p in pairs),
                automatic_regrasp=False,hardware_release=False)
