"""Paired MuJoCo runs of the generic Jetson executor on the prior nine cases.

Only TLM1 arm registers can trigger cancellation. Physical measurements are
kept on the bench, after the decision. Commands, contact geometry, friction
history and the observation horizon remain matched even after a cancellation.
"""
from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
from copy import copy
from dataclasses import replace
import os
from pathlib import Path

import mujoco as mj
import numpy as np

from so101_arm_bridge.policy_executor import CarryGuard, PolicyExecutor
from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.whole_body_sil import FULL, WholeBodyLab
from so101_arm_bridge.wire import ProtocolError
from . import grasp_bench
from .feedback_physics import PhysicsBus
from .feedback_postflight import _REFERENCE
from .physics_runtime import ramp
from .physics_scene import LAYOUT, PROFILE
from .upgrade_trials import CompliantPlant, contact_loads, grasp_command
from .whole_body_validation import require

PERIOD = 20
CARRY_END = grasp_bench.END_MS
SCRIPT_END = 9600


def _fixture(scene, condition):
    """Apply the same block, finger stiffness and poses as the Step 1 replay."""
    c = condition
    model = copy(grasp_bench._base_model(scene))
    joints = np.array(["_fin_" in model.joint(j).name for j in range(model.njnt)])
    model.jnt_stiffness[joints] *= c.modulus/7.
    model.dof_damping[model.jnt_dofadr[joints]] *= c.modulus/7.
    fins = [i for i in range(model.ngeom)
            if "_fin_" in model.geom(i).name and model.geom(i).group[0] == 3]
    block = model.body("block")
    block.inertia[:] *= (c.grams/1000)/block.mass[0]
    block.mass[0] = c.grams/1000
    first = int(model.joint("block_free").qposadr[0])
    model.qpos0[first:first+2] += np.array((c.dx_mm,c.dy_mm))/1000
    mj.mj_setConst(model,mj.MjData(model))
    model.geom_friction[fins,0] = grasp_bench.friction(c,0.)
    return model, fins


def _command(c, ms):
    t = ms/1000
    row = grasp_command(t)
    row[0] *= c.pan_rad/.205
    if ms <= CARRY_END:
        row[17] = .20+c.rise_m*ramp((t-2.10)/c.rise_time_s)
        row[6] = .044-(.044-c.close_mm/1000)*ramp((t-.3)/1.5)
    else:
        row[17] = .20+c.rise_m*(1.-ramp((t-4.70)/1.5))+.05*ramp((t-8.10)/1.2)
        row[6] = .044-(.044-c.close_mm/1000)*(1.-ramp((t-6.30)/1.5))
    return row


class _MonitoredPlant(CompliantPlant):
    """Verify every 5 ms drive write after cancellation, not just host samples."""

    stopped = False
    stop_writes = 0

    def dispatch(self, packets):
        super().dispatch(packets)
        if self.stopped:
            self.stop_writes += 1
            require(not any(self.last_speeds), "post-stop wheel or lift command")


def _truth(model, data, initial, ms):
    mj.mj_forward(model,data)
    pos = data.body("block").xpos
    midpoint = .5*(data.site("left_tip_a").xpos+data.site("left_tip_b").xpos)
    axis = data.site("left_tcp").xmat.reshape(3,3)[:,2]
    loads, on_table = contact_loads(model,data)
    return (ms,1000*(pos[2]-initial),1000*np.dot(midpoint-pos,axis),
            min(loads)>.001,on_table,max(loads)>.001)


def _stop_summary(flags):
    """Only fresh 20 ms controller samples contribute to the stability test."""
    require(len(flags)>=1000//PERIOD, "stop observation ended before one second")
    window = flags[200//PERIOD-1:1000//PERIOD]
    return dict(confirmed_200ms=window[0], confirmed_1000ms=window[-1],
                sustained_200_to_1000ms=all(window),
                sustained_800_to_1000ms=all(window[-11:]),
                first_confirmed_ms=next(((i+1)*PERIOD for i,x in enumerate(flags) if x),None),
                revocations_in_first_second=sum(a and not b for a,b in
                                                zip(flags[:49],flags[1:50])))


def _trial(job):
    index, c, guarded, library, scene = job
    model, fins = _fixture(scene,c)
    lab = WholeBodyLab(load_profile(PROFILE),library,LAYOUT,motor_bus=PhysicsBus(),
                       plant_factory=lambda p,g: _MonitoredPlant(p,g,model,bench=True))
    # The first target goes to t+40. On the first 20 ms step the executor is
    # still priming its queue. All reported times below use the script clock.
    origin_ms = lab.now+PERIOD
    horizon = SCRIPT_END if index else CARRY_END
    data = lab.plant.data
    initial = data.body("block").xpos[2]
    monitor = CarryGuard()
    first_alert = first_contact = None
    separated = recontact = None
    post_contact_windows = 0
    stop_at = None
    stop_flags = []
    stop_checks = []
    truth = []
    prefix = []
    sequence = 0
    last_sweep = None
    queued_on_alert = None

    def guard(snapshot):
        nonlocal first_alert, queued_on_alert
        elapsed = snapshot.status.now-origin_ms
        if elapsed <= CARRY_END and first_alert is None:
            reason = monitor(snapshot)
            frame = monitor.last_frame
            prefix.append((frame.t_ms,frame.position,frame.current))
            if reason:
                first_alert = elapsed
                queued_on_alert = snapshot.status.queued
                if guarded:
                    return reason
        return None

    runner = PolicyExecutor(lab,guard=guard)
    runner.arm()
    while lab.now-origin_ms < max(horizon, (stop_at or 0)+1000):
        ms = lab.now-origin_ms+PERIOD
        lab.plant.contacts.clear()
        if ms <= CARRY_END:
            model.geom_friction[fins,0] = grasp_bench.friction(c,max(0.,(ms-PERIOD)/1000))
        if stop_at is None:
            # One extra held last target keeps the command queue served while
            # observing the final point. It is cancelled on the same host tick.
            sequence += 1
            runner.submit("whole_body",[_command(c,min(ms+PERIOD,horizon))],
                          dt_ms=PERIOD,observed_ms=lab.now,sequence=sequence,
                          valid_until_ms=lab.now+100)
            try:
                runner.step()
            except ProtocolError:
                require(lab.read().fault=="TRACKING","unexpected executor exception")
                stop_at = ms
            else:
                if guarded and first_alert is not None:
                    require(runner.reason=="grasp_alert" and queued_on_alert==1,
                            "guard did not interrupt a pending command")
                    stop_at = ms
                elif ms==horizon:
                    runner.stop("script_end")
                    stop_at = ms
            if stop_at is not None:
                ack = lab.read()
                require(ack.state in ("STOP_LATCHED","FAULT") and not ack.queued and not runner.remaining,
                        "stop did not clear controller queue")
                lab.plant.stopped = True
                last_sweep = lab.snapshot().sweep
                anchor = ack.measured
        else:
            snap = runner.poll_stop()
            state = snap.status
            require(state.state in ("STOP_LATCHED","FAULT") and not state.queued
                    and snap.sweep==last_sweep+1 and snap.mask==FULL and state.present==FULL,
                    "invalid post-stop observation, command or reactivation")
            last_sweep = snap.sweep
            stop_flags.append(state.stop_confirmed)
            elapsed = ms-stop_at
            if elapsed in (200,1000) or ms==horizon:
                nonzero = {axis.name:data.speed for axis,data in zip(lab.profile.axes,snap.axes)
                           if data.moving or data.speed}
                stop_checks.append(dict(after_stop_ms=elapsed,nonzero_speed=nonzero,
                                        lift_change_um=state.measured[17]-anchor[17],
                                        stop_bit=state.stop_confirmed,supervisor=runner.state,
                                        stable_stop=runner.stable_stop))

        require(lab.now-origin_ms==ms,"executor clock drift")
        # Object state is sampled strictly after this tick's skip/stop decision.
        if ms <= CARRY_END:
            truth.append(_truth(model,data,initial,ms))
        # A table-supported block can remain between the fingers. Distinguish
        # sustained contact from touching again after a full 20 ms clear window.
        touch = any("payload" in pair and "bench" not in pair for pair in lab.plant.contacts)
        if first_alert is not None and first_alert < ms <= horizon:
            if not touch and separated is None:
                separated = ms
            if touch and separated is not None and recontact is None:
                recontact = ms
        if CARRY_END < ms <= horizon and touch:
            post_contact_windows += 1
            if first_contact is None:
                first_contact = ms
    score = grasp_bench.label(np.asarray(truth))
    require(lab.plant.stop_writes==len(stop_flags)*4, "missing stop command window")
    status = lab.read()
    return dict(trial=index,mode="guarded" if guarded else "passive",mass_g=c.grams,
                case=c.case,modulus_mpa=c.modulus,carry=score["state"],peak_rise_mm=round(score["peak_rise_mm"],3),
                first_loss_ms=score["loss_ms"],first_alert_received_ms=first_alert,
                last_carry_estimate=monitor.observer.state,stop_requested_ms=stop_at,
                first_post_carry_contact_ms=first_contact,executed_descent=stop_at>CARRY_END,
                first_clear_window_after_alert_ms=separated,first_recontact_after_alert_ms=recontact,
                post_carry_contact_windows=post_contact_windows,
                fault=status.fault,controller=status.state,executor=runner.state,
                reason=runner.reason,queued_on_alert=queued_on_alert,stop_checks=stop_checks,
                supervisor_at_1000ms=next(x["supervisor"] for x in stop_checks
                                          if x["after_stop_ms"]==1000),
                supervisor_stable_1000ms=next(x["stable_stop"] for x in stop_checks
                                              if x["after_stop_ms"]==1000),
                queue_empty=True,zero_drive_writes=lab.plant.stop_writes,
                **_stop_summary(stop_flags)),prefix


def _summary(rows):
    return dict(trials=len(rows),alerts=sum(r["first_alert_received_ms"] is not None for r in rows),
                dropped=sum(r["carry"]=="lost" for r in rows),
                descent=sum(r["executed_descent"] for r in rows),
                recontacts_after_alert=sum(r["first_recontact_after_alert_ms"] is not None for r in rows),
                post_carry_contacts=sum(r["first_post_carry_contact_ms"] is not None for r in rows),
                tracking_faults=sum(r["fault"]=="TRACKING" for r in rows),
                unconfirmed_200ms=sum(not r["confirmed_200ms"] for r in rows),
                confirmed_1000ms=sum(r["confirmed_1000ms"] for r in rows),
                sustained_200_to_1000ms=sum(r["sustained_200_to_1000ms"] for r in rows),
                sustained_800_to_1000ms=sum(r["sustained_800_to_1000ms"] for r in rows),
                supervisor_stable_1000ms=sum(r["supervisor_stable_1000ms"] for r in rows),
                supervisor_stopped_1000ms=sum(r["supervisor_at_1000ms"]=="STOPPED" for r in rows),
                cases=rows)


def run(library, scene):
    """Compare matched cases on PC only. These selected failures are not a rate estimate."""
    conditions = list(grasp_bench.plan())
    jobs = [(i,conditions[i],guarded,Path(library),Path(scene))
            for i in _REFERENCE for guarded in (False,True)]
    jobs.append((0,conditions[0],True,Path(library),Path(scene)))
    # Keep the same pilot block and motor script for the two HF coupon
    # values. These four sensitivity runs never enter the nine-pair score.
    hf = {c.split:c.modulus for c in conditions if c.split.startswith("hf_")}
    require(set(hf)=={"hf_xy","hf_z"},"missing TPU 95A HF coupon assumptions")
    paired_jobs = len(jobs)-1
    for split,modulus in hf.items():
        for i in (0,2):
            c = replace(conditions[i],modulus=modulus,split=split)
            jobs.append((i,c,True,Path(library),Path(scene)))
    with ProcessPoolExecutor(max_workers=min(6,os.cpu_count() or 1)) as pool:
        results = list(pool.map(_trial,jobs))
    control, _ = results[paired_jobs]
    sensitivity = {}
    for job,(result,_) in zip(jobs[paired_jobs+1:],results[paired_jobs+1:],strict=True):
        sensitivity.setdefault(job[1].split,{})[job[1].case] = result
        if result["first_alert_received_ms"] is not None:
            require(result["stop_requested_ms"]==result["first_alert_received_ms"] and
                    not result["executed_descent"],"HF trial ignored an alert")
    results = results[:paired_jobs]
    passive, guarded = [], []
    for (baseline,a),(interrupted,b) in zip(results[::2],results[1::2],strict=True):
        require(baseline["trial"]==interrupted["trial"] and a==b and
                baseline["first_alert_received_ms"]==interrupted["first_alert_received_ms"],
                "motion or telemetry differed before the guard decision")
        passive.append(baseline)
        guarded.append(interrupted)
    require(all(r["first_alert_received_ms"] is None or
                (r["stop_requested_ms"]==r["first_alert_received_ms"] and not r["executed_descent"])
                for r in guarded), "guard did not interrupt on a delivered motor alert")
    require(control["first_alert_received_ms"] is None and control["carry"]=="held"
            and control["last_carry_estimate"]=="held","normal lift false alarm or missed hold")
    return dict(simulation_only=True,selection="nine previously exceptional post-carry trials",
                measured_servo_currents=False,source="four TLM1 motor registers via GraspObserver",
                common_contact_horizon_ms=SCRIPT_END,carry_end_ms=CARRY_END,
                identical_prefix_pairs=len(passive),passive=_summary(passive),
                guarded=_summary(guarded),normal_lift=control,hf_sensitivity=sensitivity)
