"""Offline scoring. The observer never sees this module or a trial label."""
from __future__ import annotations

import csv
from dataclasses import asdict
import json
from statistics import median

import numpy as np

from so101_arm_bridge.grasp_observer import IDS, MODES
from .grasp_bench import END_MS, label, surface_check
from .grasp_replay import (COUNTS_PER_NM, SENSORS, evaluate_case, example,
                           motor_stream, observe, summarize)


def save(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False)+"\n")


def sensitivity(samples, records):
    """Matched replays only. Never pool different seeds as independent trials."""
    metrics = ("held_correct", "held_false_alarm", "drift_alarm", "failed_lift_or_miss_ever_held",
               "lost_alarm_after_acquisition", "near_onset_before_loss", "lost_median_margin_ms")
    counts = []
    for repeat in range(10):
        replay = []
        for (c, motor, _), record in zip(samples, records, strict=True):
            seed = 3215+c.family+repeat*1000
            prediction, _ = observe(motor_stream(motor, SENSORS["nominal"], seed), "combined")
            replay.append(dict(truth=record["truth"], predictions={"nominal":{"combined":prediction}}))
        counts.append(summarize(replay, "nominal", "combined"))
    ranges = {}
    for name in metrics:
        values = [v[name] for v in counts if v[name] is not None]
        ranges[name] = [min(values),median(values),max(values)] if values else None
    cutoffs = {}
    for mm in (3,5,8):
        scored = [dict(truth=label(trace, mm), predictions=r["predictions"])
                  for (_,_,trace),r in zip(samples,records,strict=True)]
        stats = summarize(scored, "nominal", "combined")
        cutoffs[mm] = dict(actual=stats["actual"],drift_alarm=stats["drift_alarm"],
                           drift_called_held=stats["confusion"]["drift"]["held"])
    return dict(nominal_10_seeds_min_median_max=ranges, drift_threshold_mm=cutoffs)


def surface_metrics(rows):
    """Compare direct surface motion against the geometric drift proxy."""
    result = {}
    for mm in ("3","5"):
        groups = {}
        for kind in ("held", "drift", "lost"):
            scored = [r for r in rows if r["truth"]["state"]==kind
                      and r["surface_slide_mm"][mm]["onset_ms"] is not None]
            alarm = [(r["surface_slide_mm"][mm]["onset_ms"],r["predictions"]["nominal"]["combined"]["alert_ms"])
                     for r in scored]
            groups[kind] = dict(n=len(scored),alarm=sum(t is not None for _,t in alarm),
                                before_slide=sum(t is not None and t<onset for onset,t in alarm))
        result[mm] = groups
    return result


def export_samples(out, samples):
    with (out/"motor_samples.csv").open("w", newline="") as f, (out/"truth.csv").open("w", newline="") as g:
        registers, reference = csv.writer(f), csv.writer(g)
        registers.writerow(["trial","received_ms",*(f"position_{j}" for j in IDS),
                             *(f"current_{j}" for j in IDS)])
        reference.writerow(["trial","t_ms","rise_mm","tip_relative_mm","bilateral","on_table","any_touch","surface_down_mm_s"])
        for trial,(c, motor, trace) in enumerate(samples):
            for frame in motor_stream(motor, SENSORS["nominal"], 3215+c.family):
                registers.writerow([trial,frame.t_ms,*frame.position,*frame.current])
            for t, rise, rel, both, table, touch, speed in trace:
                reference.writerow([trial,int(t),rise,rel,int(both),int(table),int(touch),speed])


def counterexample(samples, records):
    indices = [next(i for i,(c,_,_) in enumerate(samples) if c.split=="hf_z" and (c.grams,c.case)==key)
               for key in ((74,"dry"),(74,"sudden"),(172,"dry"))]
    states = [records[i]["truth"]["state"] for i in indices]
    if states != ["held","lost","drift"]:
        raise ValueError(f"representative trials changed, check examples: {states}")
    comparison = dict(trials=indices[:2])
    for sensor in ("ideal", "nominal"):
        pair = [motor_stream(samples[i][1], SENSORS[sensor], 3215+samples[i][0].family) for i in indices[:2]]
        matches = sum(a.position[0]==b.position[0] for a,b in zip(*pair,strict=True))
        comparison[sensor] = dict(equal_gripper_ticks=matches, total=len(pair[0]))
    titles = ["74 g · 안정 유지", "74 g · 파지 상실", "172 g · 느린 상대 하강"]
    cases = [example(title,*samples[i]) for title,i in zip(titles,indices,strict=True)]
    return comparison, cases


def report(out, conditions, chart=True):
    with np.load(out/"physics.npz", allow_pickle=False) as data:
        meta = json.loads(str(data["metadata"]))
        motor, truth = data["motor"], data["truth"]
    if (meta.pop("conditions") != [asdict(c) for c in conditions] or
            motor.shape != (len(conditions),END_MS//20+1,9) or
            truth.shape != (len(conditions),END_MS//20+1,7) or
            not np.isfinite(truth).all() or not np.array_equal(truth[:,:,0],motor[:,:,0])):
        raise ValueError("cached bench does not match plan, rerun without --replay")
    samples = list(zip(conditions, motor, truth, strict=True))
    records = [dict(trial=n, **evaluate_case(*s,post)) for n,(s,post) in
               enumerate(zip(samples,meta.pop("post"),strict=True))]
    for r, trace in zip(records, truth, strict=True):
        r["surface_slide_mm"] = {str(mm):surface_check(trace,r["truth"],mm) for mm in (3,5)}
    export_samples(out,samples)
    pair, cases = counterexample(samples,records)
    result = dict(simulation_only=True,hardware_connected=False,observer_writes=False,
                  current_calibrated=False,counts_per_Nm_assumed=COUNTS_PER_NM,
                  scored_until_ms=END_MS,simulations=len(records),bus_ids=IDS,
                  sensors={k:asdict(v) for k,v in SENSORS.items()},
                  same_gripper_position=pair,model=meta,splits={})
    for name in dict.fromkeys(c.split for c in conditions):
        indices = [i for i,c in enumerate(conditions) if c.split==name]
        rows = [records[i] for i in indices]
        metrics = {k:{m:summarize(rows,k,m) for m in MODES} for k in SENSORS}
        post = dict(tracking_faults=[r["trial"] for r in rows if r["postflight"]["tracking_fault_ms"] is not None],
                    stop_unconfirmed_200ms=[r["trial"] for r in rows if not r["postflight"]["stop_confirmed"]])
        subset = dict(n=len(rows),postflight=post,metrics=metrics,
                      surface_slide_mm=surface_metrics(rows))
        if name not in ("pilot","development"):
            subset.update(sensitivity([samples[i] for i in indices],rows))
        result["splits"][name] = subset
        z = metrics["nominal"]["combined"]
        print(name, z["actual"], "pre-loss",z["near_onset_before_loss"], "drift alarms",z["drift_alarm"],
              "tracking faults",len(post["tracking_faults"]),"stop unconfirmed",len(post["stop_unconfirmed_200ms"]),
              flush=True)
    save(out/"trials.json",records)
    save(out/"report.json",result)
    if chart:
        from .grasp_chart import render_chart
        render_chart(out/"comparison.png",cases)
    print(out)
