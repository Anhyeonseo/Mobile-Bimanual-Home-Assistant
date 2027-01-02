"""Paired hardware-free tests of stationary error, response, tracking and STOP."""
from __future__ import annotations

import math
from statistics import median

import numpy as np

from so101_arm_bridge.wire import ProtocolError
from .realism import Realism
from .sim_runtime import create_simulator
from .system_trials import confirm_stop
from .upgrade_calibration import load_calibration, tcp_pose
from .whole_body_validation import require

SEEDS = (24, 5, 61, 101, 207, 3215)
MODES = ("ideal","typical","stress")
CONTROLLERS = ("standard","damped")


def _observed_surface(frame):
    """Small orange-top fixture detector. No simulator poses or segmentation IDs."""
    image = frame["rgb"].astype(float)
    r,g,b = np.moveaxis(image,-1,0)
    keep = (r>190)&(r>1.5*g)&(g>85)&(b<60)&frame["valid"]
    v,u = np.nonzero(keep)
    if len(u)<6:
        return None
    z = frame["depth_m"][v,u]
    k = frame["K"]
    xyz = np.array([(u-k[0,2])*z/k[0,0],(v-k[1,2])*z/k[1,1],z])
    return (frame["base_from_optical"]@np.append(np.median(xyz,axis=1),1.))[:3]


def _world(base, pose, ground):
    x,y,yaw = pose
    c,s = math.cos(yaw),math.sin(yaw)
    return np.array([x+c*base[0]-s*base[1],y+s*base[0]+c*base[1],base[2]-ground])


def _measure_start(plant,obs):
    profile = load_calibration()
    ground = profile["ground_z_m"]
    errors = []
    for side,i in (("left",0),("right",7)):
        local = tcp_pose(profile,side,obs.measured[i:i+6],obs.measured[17])[:3,3]
        expected = _world(local,(-.38,0.,0.),ground)
        errors.append(float(np.linalg.norm(expected-plant.data.site(side+"_tcp").xpos)*1000))
    surface = _observed_surface(obs.sensors["rgbd"].payload)
    estimate_mm = None
    if surface is not None:
        actual = plant.data.body("block").xpos.copy()
        actual[2] += plant.model.geom("payload").size[2]
        estimate_mm = float(np.linalg.norm(actual-_world(surface,plant.pose,ground))*1000)
    return dict(tcp_initial_error_mm=errors,top_center_error_mm=estimate_mm,
                placement_xy_mm=1000*math.hypot(plant.pose[0]+.38,plant.pose[1]),
                placement_yaw_deg=math.degrees(plant.pose[2]))


def _reference(index):
    """Absolute open-loop command shared across paired runs, independent of truth."""
    alpha = min((index+1)/20,1.)
    q = [alpha*x for x in (.08,-.075,.12,-.09,.07,-.05)]
    left = [*q,.025+.006*alpha]
    right = [-q[0],*q[1:5],-q[5],.025+.006*alpha]
    twist = (.02,-.01,.025) if 80<=index<100 else (0.,0.,0.)
    return (*left,*right,*twist,.2+.012*alpha)


def trial(scene,mode,controller,seed,*,library=None,events=None):
    """Measure plant state out of band, never in the example policy."""
    config = Realism.preset(mode,seed)
    with create_simulator("mujoco",scene=scene,library=library,realism=config,controller=controller,
                          sensors=True,required_sensors={"rgbd":400,"lidar":500},events=events) as r:
        r.initialize()
        obs = r.arm()
        start = r.now_ms
        plant = r._lab.plant
        out = dict(mode=mode,controller=controller,seed=seed,**_measure_start(plant,obs))
        trace = []
        stamps = dict(rgbd=[],lidar=[])
        ramps = 0
        for i in range(120):
            if i%5==0:
                rows = [_reference(k) for k in range(i,i+5)]
                batch = r.submit_action(obs.action("whole_body",rows))
                require(len(batch)==5,"input expired before the end of the scheduled chunk")
                ramps += sum("drive_ramp" in p.corrections for p in batch)
            try:
                obs = r.step()
            except ProtocolError:
                status = r._lab.read()
                # The unmodified controller can hit the wheel guard during the
                # velocity step. No other fault is an expected comparison case.
                if (controller!="standard" or i<80 or r.state!="FAULT" or
                        status.fault!="TRACKING" or status.queued or r.remaining):
                    raise
                break
            require(obs is not None and obs.now_ms==start+20*(i+1),"lost periodic feedback")
            ages = {}
            for channel,frame in obs.sensors.items():
                age = obs.now_ms-frame.captured_ms
                require(0<=age<{"rgbd":400,"lidar":500}[channel],"bad sensor timestamp")
                ages[channel] = age
                if not stamps[channel] or frame.captured_ms!=stamps[channel][-1]:
                    stamps[channel].append(frame.captured_ms)
            d = plant.data
            trace.append(dict(ms=r.now_ms-start,lift_mm=float(d.joint("lift").qpos[0]*1000),
                              vx_m_s=float(d.joint("base_x").qvel[0]),age_ms=ages,
                              body_x_m=plant.pose[0],motor_age_ms=obs.now_ms-obs.ticket.observed_ms))
        require(len(trace)>=80,"insufficient tracking data")
        stable = np.array([row["lift_mm"]-212 for row in trace[40:80]])
        rise = next((row["ms"] for row in trace if row["lift_mm"]>=210.8),None)
        require(rise is not None,"lift did not reach 90 percent")
        out.update(lift_rms_mm=float(np.mean(stable**2)**.5),lift_peak_mm=float(np.max(abs(stable))),
                   rise_90_ms=rise,drive_ramp_points=ramps,motion_samples=len(trace),
                   max_sensor_age_ms={k:max(x["age_ms"][k] for x in trace) for k in stamps},
                   max_motor_age_ms=max(x["motor_age_ms"] for x in trace),
                   max_abs_vx_m_s=max(abs(x["vx_m_s"]) for x in trace))
        if r.state=="FAULT":
            for _ in range(30):
                r.poll_stop()
            require(r.state=="FAULT" and not any(plant.last_speeds) and not r._lab.read().queued,
                    "tracking fault cleared or motion left queued")
            out.update(state="FAULT",reason="TRACKING",stop_confirm_ms=None)
        else:
            ms = confirm_stop(r)
            out.update(state=r.state,reason=r.reason,stop_confirm_ms=ms)
        dyn = plant.motor_dynamics
        if dyn is not None:
            require(dyn.stopped and dyn.pending==0 and not dyn.braking and
                    config.motor_delay_ms-config.motor_jitter_ms<=dyn.delay_min_ms<=dyn.delay_max_ms
                    <=config.motor_delay_ms+config.motor_jitter_ms,"unflushed or invalid motor response")
        out["observed_delay_ms"] = [dyn.delay_min_ms,dyn.delay_max_ms] if dyn else [0,0]
        return out,trace


def _pair(job):
    scene,mode,seed = job
    pair = [trial(scene,mode,controller,seed) for controller in CONTROLLERS]
    first,second = [v[0] for v in pair]
    for k in ("top_center_error_mm","placement_xy_mm","placement_yaw_deg","tcp_initial_error_mm"):
        require(first[k]==second[k],"unmatched physical scene")
    return pair


def run_pairs(scene,workers,seeds):
    from concurrent.futures import ProcessPoolExecutor
    import multiprocessing as mp
    jobs = [(scene,mode,seed) for mode in MODES for seed in (seeds[:1] if mode=="ideal" else seeds)]
    results = []
    # Each process owns an EGL context. Never fork a live renderer.
    with ProcessPoolExecutor(max_workers=workers,mp_context=mp.get_context("spawn")) as pool:
        for i,pair in enumerate(pool.map(_pair,jobs),1):
            print(f"  MuJoCo {i}/{len(jobs)} · "+pair[0][0]["mode"],flush=True)
            results.extend(pair)
    return [x for x,_ in results],[y for _,y in results]


def score(rows):
    by_mode = {}
    for mode in MODES:
        groups = {}
        for controller in CONTROLLERS:
            subset = [x for x in rows if x["controller"]==controller and x["mode"]==mode]
            surface = [r["top_center_error_mm"] for r in subset if r["top_center_error_mm"] is not None]
            faults = sum(r["state"]=="FAULT" for r in subset)
            group = dict(trials=len(subset),tracking_faults=faults,
                         lift_rms_mm_median=median(r["lift_rms_mm"] for r in subset),
                         lift_rms_mm_worst=max(r["lift_rms_mm"] for r in subset),
                         rise_90_ms_median=median(r["rise_90_ms"] for r in subset),
                         tcp_initial_mm_median=median(x for r in subset for x in r["tcp_initial_error_mm"]),
                         camera_top_detections=len(surface),
                         top_center_mm_median=median(surface) if surface else None,
                         delay_ms=[min(r["observed_delay_ms"][0] for r in subset),
                                   max(r["observed_delay_ms"][1] for r in subset)])
            if controller=="damped":
                require(all(r["state"]=="STOPPED" and r["motion_samples"]==120 and
                            r["max_abs_vx_m_s"]>.015 and r["max_motor_age_ms"]<=40 and
                            r["drive_ramp_points"]>0 for r in subset),"damped path incomplete")
                require(group["lift_rms_mm_worst"]<.5,"lift did not settle to 0.5 mm in this fixture")
            groups[controller] = group
        if mode!="ideal":
            require(groups["damped"]["lift_rms_mm_median"]<groups["standard"]["lift_rms_mm_median"],
                    "paired lift response did not improve")
        by_mode[mode] = groups
    return by_mode
