"""Acceptance and counterexamples for the uncalibrated contact fixture."""
from __future__ import annotations

import json
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from so101_arm_bridge.policy_runtime import proprioception
from .physics_runtime import BASIC, PhysicsPlant, pairs, run_grasp, start
from .physics_scene import LAYOUT, build_scene
from .physics_urdf import export_urdf, verify_urdf
from .whole_body_validation import _policy_rows, require

BENCH_ONLY = {("bench","payload")}
GRASP = BENCH_ONLY | {("left_pad_a","payload"), ("left_pad_b","payload")}


def save(path, result):
    path.write_text(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2)+"\n",
                    encoding="utf-8")


def prepare(folder, profile):
    scene = build_scene(folder, profile)
    model = mj.MjModel.from_xml_path(str(folder/"scene.xml"))
    path = folder/"robot.urdf"
    export_urdf(scene, path, model)
    error = verify_urdf(path, model)
    require(error < 1e-8, f"URDF / MJCF TCP mismatch {error}")
    robot = ET.parse(path)
    require(len(robot.findall("joint/mimic")) == 2, "expected two mirrored jaw pairs")
    require(all((folder/m.get("filename")).is_file() for m in robot.findall(".//mesh")),
            "missing URDF mesh")
    require(model.neq == 2 and model.ntendon == 2 and model.nu == 21, "drive count")
    require(model.joint("block_free").type[0] == mj.mjtJoint.mjJNT_FREE and
            all(model.eq_type==mj.mjtEq.mjEQ_JOINT), "payload must not be welded")
    return model, dict(tcp_checks=6, worst_fk_numeric_error=error, links=len(robot.findall("link")),
                       block_free=True, motor_count=18, planar_virtual_drives=3)


def check_boundaries(profile, model):
    plant = PhysicsPlant(profile, LAYOUT, model, bench=False)
    # Check all individual mechanical bounds in the adapter, including bounds
    # outside the smaller uncalibrated firmware envelope.
    refused=0
    for i,(lo,hi) in plant.maxima.items():
        for value in (lo-.001, hi+.001):
            row=list(BASIC)
            row[i]=value
            try:
                plant.to_wire(row)
            except ValueError as exc:
                require(plant.arms[i] in str(exc), "unexpected rejection reason")
                refused+=1
    require(refused == 24, "joint limit check")
    d = plant.data
    mj.mj_forward(model,d)
    require(not pairs(model,d), "unexpected neutral contact")
    # Deliberately intersect the arms in a separate FK query, with no motor writes.
    d.joint("left_shoulder_pan").qpos[0]=-.35
    d.joint("right_shoulder_pan").qpos[0]=.35
    mj.mj_forward(model,d)
    clashes=sorted((a,b) for a,b in pairs(model,d) if a.startswith("left_") and b.startswith("right_"))
    require(clashes, "inter-arm collision was not detected")
    # Start just inside each stop and inject an outward disturbance. Keep the
    # target exactly on the stop so the test cannot pass by retreating early.
    stops = {}
    cycle_steps = round(.020 / model.opt.timestep)
    require(np.isclose(cycle_steps * model.opt.timestep, .020), "non-integral policy cycle")
    for side in ("left", "right"):
        roll = side + "_elbow_roll"
        for end, sign in (("lower", -1), ("upper", 1)):
            stop = float(model.joint(roll).range[int(sign > 0)])
            d = PhysicsPlant(profile, LAYOUT, model, bench=False).data
            joint = d.joint(roll)
            joint.qpos[0] = stop - sign * .0001
            joint.qvel[0] = sign * 1.
            d.actuator(roll).ctrl[0] = stop
            # The first cycle must recover fully. Watch one further cycle for
            # rebound, never clamp the state to make the reading appear valid.
            errors = []
            for _ in range(2 * cycle_steps):
                mj.mj_step(model, d)
                errors.append(sign * (float(joint.qpos[0]) - stop))
            name = f"{roll}_{end}"
            peak = max(errors)
            require(np.isfinite(errors).all() and not any(w.number for w in d.warning),
                    f"{name} solver state")
            require(0 < peak < .005 and max(errors[cycle_steps-1:]) <= 0,
                    f"{name} stop recovery, peak {peak}, at 20 ms {errors[cycle_steps-1]}")
            last_outside = max(i for i, error in enumerate(errors) if error > 0)
            stops[name] = dict(peak_rad=peak, recovery_ms=(last_outside + 2) * model.opt.timestep * 1000)
    return dict(outside_commands_rejected=refused, roll_stops=stops,
                roll_stop_peak_rad=max(item["peak_rad"] for item in stops.values()),
                deliberate_collision=clashes)


def check_motion(profile, library, model):
    lab,policy=start(profile,library,model,bench=False)
    plant=lab.plant
    current=plant.to_si(lab.read().measured)
    resample=0
    history=[]
    for k in range(400):
        if k==resample:
            kind, rows, consume = _policy_rows(k,current)
            policy.submit(kind,rows,dt_ms=20,observed_ms=lab.now,start_ms=lab.now,
                          now_ms=lab.now,sequence=k+1,valid_until_ms=lab.now+len(rows)*20)
            resample=k+consume
        target, state=lab.step_policy(policy)
        prior,current=current,plant.to_si(state.measured)
        obs=proprioception(current,prior,.02,previous_action=target)
        require(len(obs)==49 and np.isfinite(obs).all(),"invalid observation")
        history.append(dict(t_ms=lab.now,kind=kind,command=target,measured=current,
                            qpos=plant.data.qpos.tolist(),observation49=obs))
    require(plant.contacts == BENCH_ONLY, f"unplanned contact {plant.contacts-BENCH_ONLY}")
    data=np.array([h["measured"] for h in history])
    peak=np.max(np.abs(data-np.array([h["command"] for h in history])),axis=0)
    joint=float(max(peak[i] for i in plant.arms))
    require(np.all(np.ptp(data,axis=0)>.001), "some actions were never exercised")
    require(joint<.03 and max(peak[6],peak[13])<.001 and max(peak[14:17])<.01
            and peak[17]<.002, f"tracking outside fixture tolerances {peak}")
    lab.stop().checked()
    lab.advance(200)
    require(lab.read().stop_confirmed,"unconfirmed stop after sweep")
    return dict(actions=len(history), peak_joint_error_rad=joint,
                peak_lift_error_m=float(peak[17]), unplanned_contacts=0,
                stop_confirmed=True),history


def grasp_result(trace, shift_bounds=(.05,.075)):
    afloat=[r for r in trace if r["phase"]=="hold"]
    require(afloat and all(np.isfinite(r["block_m"]).all() for r in trace), "invalid block trace")
    last=trace[-1]
    dy=last["block_m"][1]-trace[0]["block_m"][1]
    held=all(all(r["contact"]) and not r["supported"] and r["rise_m"]>.045 for r in afloat)
    released=last["supported"] and not any(last["contact"]) and abs(last["rise_m"])<.002
    return dict(peak_rise_mm=max(r["rise_m"] for r in trace)*1000,
                min_hold_rise_mm=min(r["rise_m"] for r in afloat)*1000,
                shift_y_mm=dy*1000, held=held, released=released,
                max_jaw_mismatch_mm=1000*max(r["rack_mismatch_m"] for r in trace),
                transfer=bool(held and released and shift_bounds[0] < dy < shift_bounds[1]))


def contact_checks(profile, library, model, folder, arm=None):
    positive,contacts,status=run_grasp(profile,library,model)
    result=grasp_result(positive)
    require(contacts==GRASP and result["transfer"] and status.stop_confirmed,
            f"nominal grasp {result}, contacts={contacts}, stop={status.stop_confirmed}")
    require(result["max_jaw_mismatch_mm"] < .05, "rack mismatch")
    negative,contacts,status=run_grasp(profile,library,model,grip=False)
    control=grasp_result(negative)
    require(contacts==BENCH_ONLY and status.stop_confirmed and not control["transfer"]
            and control["peak_rise_mm"] < .5 and abs(control["shift_y_mm"])<.5,
            f"open-gripper negative control {control}, contacts={contacts}")
    if arm is not None:
        repeated,pairs_arm,status_arm=run_grasp(profile,arm,model)
        require(repeated==positive and pairs_arm==GRASP and status_arm.stop_confirmed,
                "emulated Cortex-M4 and PC contact traces disagree")
    save(folder/"trace.json",positive)
    save(folder/"open_control.json",negative)
    return dict(nominal=result, open_control=control, arm_replay_equal=True if arm else None,
                frames=len(positive), duration_ms=positive[-1]["t_ms"])


def sensitivity(profile, library, folder):
    """Exploratory synthetic conditions. Report failures without tuning them away."""
    rows=[]
    for grams in (40,150):
        for mu in (.1,.3,1.):
            model=mj.MjModel.from_xml_path(str(folder/"scene.xml"))
            block=model.body("block")
            block.inertia[:] *= (grams/1000)/block.mass[0]
            block.mass[0]=grams/1000
            for pad in ("left_pad_a","left_pad_b"):
                model.geom(pad).friction[0]=mu
            mj.mj_setConst(model,mj.MjData(model))
            trace,contacts,status=run_grasp(profile,library,model)
            require(contacts<=GRASP and status.stop_confirmed, "unplanned contact or stop failure")
            result=grasp_result(trace)
            rows.append(dict(grams=grams, friction=mu,
                             bilateral_samples=sum(all(r["contact"]) for r in trace), **result))
            if grams==150 and mu in (.1,.3):
                save(folder/f"compare_{grams}g_mu{mu}.json",trace)
            elif not result["transfer"]:
                save(folder/f"miss_{grams}g_mu{mu}.json",trace)
    return rows
