"""Closed-loop simulation and *separate* scoring truth for the ParaFlex observer.

The physical trace is private to the bench. Only quantized, time-stamped STS
records from motor_stream() may cross the observer boundary.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from functools import lru_cache
import json

import mujoco as mj
import numpy as np

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.wire import ProtocolError
from .physics_runtime import start, step, ramp
from .physics_scene import FIXTURE, PROFILE
from .upgrade_trials import CompliantPlant, grasp_command
from .whole_body_validation import require

JOINTS = ("left_jaw_a", "left_shoulder_lift", "left_elbow", "left_wrist_pitch")
DRIVES = ("left_gripper", *JOINTS[1:])
END_MS = 4700   # score only up to the end of the carry, before planned lowering
CASES = ("dry", "weak", "sudden", "gradual", "moderate", "transient", "empty")


@dataclass(frozen=True)
class Condition:
    family: int
    grams: int
    modulus: float
    close_mm: int
    dx_mm: float
    dy_mm: float
    pan_rad: float
    split: str
    case: str
    rise_time_s: float = 1.5
    rise_m: float = .060


def _base_plan():
    # Entire parameter families belong to one split. All seven members of a
    # family see identical instructions, including the misplaced-object trial.
    pilot = [(40,7,18), (80,5,17), (150,7,18), (65,10,20)]
    development = [(g,e,close) for g in (30,55,95,125,165)
            for e,close in ((4.5,17),(6.,20),(8.5,16),(10.,19))]
    for i,(grams,modulus,close) in enumerate(pilot+development):
        for case in CASES:
            yield Condition(i, grams, modulus, close, (0,-2,2,1,-1)[i%5],
                            (0,1,-1)[i%3], (.205, .12, .0, .18)[i%4],
                            "pilot" if i<len(pilot) else "development", case)

    # Lock inference and the one-second confirmation rule before these runs.
    # Different masses, pose offsets, speeds and distances from the development set.
    for j,grams in enumerate((36,49,63,74,87,99,111,123,138,149,159,172)):
        for case in CASES:
            yield Condition(24+j, grams, (5.5,7.5,9.)[j%3], (19,17,18,20)[j%4],
                            (-1.5,.5,1.5)[j%3], (-.8,.8)[j%2], (.08,.16,.20)[j%3],
                            "holdout", case, (1.32,1.85)[j%2], (.052,.058)[j%2])


def plan():
    base = list(_base_plan())
    yield from base
    # Matched sensitivity reruns, not independent validation families.
    ref = json.loads(FIXTURE.read_text())["printing"]["fin_material_reference"]
    for axis, value in ref["coupon_young_mpa"].items():
        for c in base:
            if c.split == "holdout":
                yield replace(c, split="hf_"+axis, modulus=value)


def friction(c,t):
    when = 2.96 + (c.family*7 % 11)*.094
    if c.case == "weak":
        return .075
    if c.case == "moderate":
        return .32
    if c.case == "sudden" and t>=when:
        return .045
    if c.case == "gradual":
        return 1. - .945*ramp((t-when)/.5)
    if c.case == "transient" and when<=t<when+.060:
        return .23
    return 1.


@lru_cache(maxsize=1)
def _base_model(scene):
    return mj.MjModel.from_xml_path(str(scene))


def contact_motion(model, data, up):
    """Independent check of sliding at the two fin surfaces, never an input.

    For each contact use velocities of both material points at the SAME
    spatial location. Remove the normal component (penetration/compliance).
    Project along downward tool Z, then average by normal force within a fin.
    Equal weight per side prevents a rotating block from mimicking translation.
    """
    loads = np.zeros(2)
    speeds = np.zeros(2)
    wrench = np.zeros(6)
    jac = np.empty((3, model.nv))
    payload = model.geom("payload").id
    supported = False
    for i, contact in enumerate(data.contact):
        if contact.dist > 0 or payload not in contact.geom:
            continue
        other = contact.geom2 if contact.geom1 == payload else contact.geom1
        name = model.geom(other).name
        if name == "bench":
            supported = True
        if not name.startswith(("left_a_fin_","left_b_fin_")):
            continue
        side = 0 if name.startswith("left_a_fin_") else 1
        mj.mj_contactForce(model, data, i, wrench)
        if wrench[0] <= 0:
            continue
        mj.mj_jac(model, data, jac, None, contact.pos, model.geom_bodyid[payload])
        relative = jac @ data.qvel
        mj.mj_jac(model, data, jac, None, contact.pos, model.geom_bodyid[other])
        relative -= jac @ data.qvel
        normal = contact.frame[:3]
        tangential = relative - normal * (normal @ relative)
        loads[side] += wrench[0]
        speeds[side] += -1000 * (up @ tangential) * wrench[0]
    bilateral = min(loads) > .001
    speed = float(np.mean(speeds/loads)) if bilateral else 0.
    return bilateral, supported, max(loads) > .001, speed


def surface_check(trace, score, threshold_mm=5.):
    """Integrate signed downward slip only over contiguous bilateral samples."""
    if score["acquired_ms"] is None:
        return dict(peak_mm=None, onset_ms=None)
    start = np.searchsorted(trace[:,0],score["acquired_ms"])
    end = len(trace) if score["loss_ms"] is None else np.searchsorted(trace[:,0],score["loss_ms"])
    ts, _, _, both, table, _, speed = trace[start:end].T
    active = (both==1) & (table==0)
    step = (speed[1:]+speed[:-1])*.5 * np.diff(ts)/1000
    motion = np.cumsum(np.where(active[1:] & active[:-1],step,0.))
    hits = np.flatnonzero(motion >= threshold_mm)
    return dict(peak_mm=float(motion.max(initial=0.)),
                onset_ms=int(ts[hits[0]+1]) if hits.size else None)


def simulate(c, scene, library):
    from copy import copy
    model = copy(_base_model(scene))
    profile = load_profile(PROFILE)
    mask = np.array(["_fin_" in model.joint(j).name for j in range(model.njnt)])
    model.jnt_stiffness[mask] *= c.modulus/7.
    model.dof_damping[model.jnt_dofadr[mask]] *= c.modulus/7.
    fins = [i for i in range(model.ngeom)
            if "_fin_" in model.geom(i).name and model.geom(i).group[0]==3]
    block = model.body("block")
    block.inertia[:] *= (c.grams/1000)/block.mass[0]
    block.mass[0] = c.grams/1000
    adr = int(model.joint("block_free").qposadr[0])
    model.qpos0[adr] += (.145 if c.case=="empty" else c.dx_mm/1000)
    model.qpos0[adr+1] += c.dy_mm/1000
    mj.mj_setConst(model,mj.MjData(model))
    model.geom_friction[fins,0] = friction(c,0)
    lab,policy = start(profile,library,model,bench=True,plant_type=CompliantPlant)
    d = lab.plant.data
    origin = d.body("block").xpos[2]
    motor = []
    truth = []
    joint_ids = [model.joint(name).qposadr[0] for name in JOINTS]
    drives = [model.actuator(name).id for name in DRIVES]
    gear = float(model.actuator("left_gripper").gear[0])
    # The jaw actuator uses a physical rack in metres. Reflect *one* rack
    # through the pinion. Its actuator_force is already motor torque in Nm.
    for ms in range(0,END_MS+1,20):
        if ms:
            t = ms/1000
            model.geom_friction[fins,0] = friction(c,t-.020)
            cmd = grasp_command(t)
            cmd[0] *= c.pan_rad/.205
            cmd[17] = .20+c.rise_m*ramp((t-2.10)/c.rise_time_s)
            cmd[6] = .044 - (.044-c.close_mm/1000)*ramp((t-.3)/1.5)
            step(lab,policy,cmd)
        mj.mj_forward(model,d)
        theta = d.qpos[joint_ids].copy()
        theta[0] = (theta[0]+.0017)*gear
        motor.append([ms, *theta, *d.actuator_force[drives]])
        # Object, fin tips and environment contacts are never sent to the estimator.
        pos = d.body("block").xpos
        middle = .5*(d.site("left_tip_a").xpos+d.site("left_tip_b").xpos)
        direction = d.site("left_tcp").xmat.reshape(3,3)[:,2]
        contact = contact_motion(model,d,direction)
        truth.append([ms, 1000*(pos[2]-origin), 1000*np.dot(middle-pos,direction),
                      *contact])
    # Finish the commanded lower/release outside the scoring window.
    # A loaded stop may legitimately remain unconfirmed while gravity acts.
    fault_ms = None
    for ms in range(END_MS+20,9601,20):
        t = ms/1000
        cmd = grasp_command(t)
        cmd[0] *= c.pan_rad/.205
        cmd[17] = .20+c.rise_m*(1.-ramp((t-4.70)/1.5))+.05*ramp((t-8.10)/1.2)
        cmd[6] = .044 - (.044-c.close_mm/1000)*(1.-ramp((t-6.30)/1.5))
        try:
            step(lab,policy,cmd)
        except ProtocolError:
            # A fallen block can obstruct the scripted descent. step_policy
            # stops on error. Preserve the fault, never resume that trajectory.
            if lab.read().fault != "TRACKING":
                raise
            fault_ms = ms
            break
    if fault_ms is None:
        lab.stop().checked()
    lab.advance(200)
    status = lab.read()
    post = dict(tracking_fault_ms=fault_ms, stop_confirmed=status.stop_confirmed,
                final_controller_state=status.state)
    require(np.isfinite(motor).all() and np.isfinite(truth).all(), "invalid bench sample")
    return np.array(motor),np.array(truth),post


def _first(mask, consecutive):
    hits = np.flatnonzero(np.convolve(mask.astype(int),np.ones(consecutive,int),"valid")==consecutive)
    return int(hits[0]) if hits.size else None


def label(truth, threshold_mm=5.):
    """Define retention separately from motor behavior and disturbance schedules."""
    if (truth.ndim != 2 or truth.shape[1] < 6 or len(truth) < 6 or
            not np.isfinite(truth).all() or not np.all(np.diff(truth[:,0])==20) or
            not np.isfinite(threshold_mm) or threshold_mm <= 0):
        raise ValueError("invalid truth trace or threshold")
    stamps, rise, relative, both, supported, any_touch = truth[:,:6].T
    afloat = (rise>8) & (supported==0) & (both==1)
    first = _first(afloat,6)  # 100 ms of bilateral, unsupported transport
    reference = first if first is not None else min(len(stamps)-1, int(np.searchsorted(stamps,2100)))
    drift = relative-relative[reference]
    onset = loss = None
    if first is None:
        state = "failed_lift" if any_touch.any() else "miss"
    else:
        after = np.arange(len(stamps))>=first
        onset = _first(after & (drift>=threshold_mm), 3)
        loss = _first(after & ((any_touch==0)|(supported==1)), 3)
        if loss is not None:
            state = "lost"
        elif onset is not None:
            state = "drift"
        elif np.all(afloat[-10:]) and np.min(rise[-10:])>40:
            state = "held"
        else:
            state = "ambiguous"
    stamp = lambda k: None if k is None else int(stamps[k])
    return dict(state=state, acquired_ms=stamp(first), onset_ms=stamp(onset),
                loss_ms=stamp(loss), peak_rise_mm=float(rise.max()),
                final_rise_mm=float(rise[-1]), max_drift_mm=float(drift[reference:].max()),
                reference_ms=stamp(reference))
