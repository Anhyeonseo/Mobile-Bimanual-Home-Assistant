"""Offline STEP 6. Keep plant setup, fault injection and physical scoring out of the mission."""
from dataclasses import replace
import subprocess
from time import perf_counter_ns

import mujoco as mj
import numpy as np

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.robot_runtime import RobotRuntime
from so101_arm_bridge.wire import ProtocolError
from .eraser_bench import Audit, MASS_KG, FRICTION, references, score
from .eraser_pick import plan_pick
from .finray import Upgrade
from .fingertip_calibration import build_fingertips, load_fingertips
from .parity_travel import TravelCheck
from .mission_worker import MissionWorker
from .cabinet_route import CabinetRoute
from .physics_scene import ROOT, PROFILE, build_scene
from .realism import Realism
from .realism_io import SensorDelivery
from .robust_bench import build_station
from .sim_sensors import SimSensors
from .step6_guard import MeasuredCollision
from .step6_mission import MobileTransfer, TRAVEL, START, HOME, PICK, LIDAR_TTL_MS, STOW_MAX_X, boxes
from .surface_bench import staged_lab
from .tape_archive import load_paths
from .tape_grasp import _scene
from .vision_bench import BurstCamera

OUT = ROOT/"output/step6"
LIB = ROOT/"build/sil_mobile/libwhole_body_sil.so"
STOW = np.array([[.03, -.72, -1.15, 0., -1.23, 0.], [-.03, -.72, -1.15, 0., -1.23, 0.]])


def prepare(folder=OUT):
    subprocess.run(["cmake", "-S", ROOT/"firmware/whole_body_sil", "-B", LIB.parent,
                    "-DWB_PARITY=ON", f"-DCMAKE_C_FLAGS=-DWB_FIXTURE_HEIGHT_UM={round(START*1e6)}"],
                   check=True)
    subprocess.run(["cmake", "--build", LIB.parent, "-j4"], check=True)
    build_scene(folder, load_profile(PROFILE), upgrade=Upgrade())
    scene = build_station(folder/"scene.xml")
    if build_fingertips(mj.MjModel.from_xml_path(str(scene))) != load_fingertips().record:
        raise ValueError("calibration mismatch")


def task(number):
    row, = (r for r in load_paths() if r["name"] == f"grasp-{number}")
    return replace(plan_pick(row, PICK), transfer=np.zeros(3))


def fixture(folder, plan, shift, drop):
    delta = np.asarray(shift)*.001
    a, b = boxes(plan, plan.bounds[1, 2]+delta[2], -.001*drop)
    model = _scene(folder, dict(cabinet_bounds_m=a, destination_m=b, object_center_m=plan.centre+delta,
                                object_size_m=plan.size, object_yaw_rad=plan.yaw), MASS_KG, FRICTION,
                   source="station-primary-0.5-1.0.xml")
    model.geom("payload").rgba[:3] = [.90, .91, .95]
    return model


class MissionAudit(Audit):
    """Perturb the plant, never policy inputs or the independent acceptance rules."""

    def __init__(self, profile, fault, gain, scope, loss_after_ms):
        super().__init__(profile)
        self.fault = fault
        self.loss_after_ms = loss_after_ms
        self.loss_ms = None
        self.gain, self.scope = gain, scope
        # The bus recreates its per-slot sampler every 5 ms.
        self.stop_history = []
        self.stop_indices = None

    def prepare(self, plan, plant):
        super().prepare(plan, plant)
        if self.stop_indices is None:
            self.stop_indices = [plant.model.joint(name).qposadr[0] for name in
                                 ("base_x", "base_y", "base_heading", "lift", *plant.arms.values())]
        capture = plant.capture_registers
        block = plant.data.joint("block_free")
        def sample(substep):
            capture(substep)
            if self.phase == "stop":
                self.stop_history.append(plant.data.qpos[self.stop_indices])
            if self.fault != "payload_loss":
                return
            if len(self.records) == 2000:
                self._source = block.qpos.copy()
            if (self.phase == "transfer" and self.loss_ms is None and
                    len(self.records)-self.events["transfer"] >= self.loss_after_ms):
                # A forced separation tests detection, not the probability of slip.
                self.loss_ms = len(self.records)
                block.qpos[:] = self._source
                block.qvel[:] = 0.
        plant.capture_registers = sample

    def instrument(self, plant):
        if self.gain == 1.:
            return
        drive = plant.parity_drive
        class WheelFeedback:
            def __getattr__(self, name):
                return getattr(drive, name)

            @staticmethod
            def encoder_delta(before, after):
                delta = drive.encoder_delta(before, after)
                k = self.gain if self.scope == "all" or self.phase == self.scope else 1.
                return tuple(k*x for x in delta)
        plant.parity_drive = WheelFeedback()


class MobileSensors(BurstCamera):
    def __init__(self, plant, profile, policy, fault):
        super().__init__(plant, profile, policy, fault)
        self.laser = SimSensors(plant, realism=profile, measured_lidar=True)
        self.laser.set_enabled("rgbd", False)

    def __call__(self, now):
        frames = super().__call__(now)
        if self.fault == "lidar_loss" and self.policy.phase == "dock":
            self.laser.set_enabled("lidar", False)
        if "rgbd" in frames and self.fault == "blind_survey" and self.policy.phase == "survey":
            stamp, f = frames["rgbd"]
            frames["rgbd"] = stamp, dict(f, valid=np.zeros_like(f["valid"]))
        if self.fault == "transit_loss" and self.policy.phase == "transfer":
            self.laser.set_enabled("lidar", False)
        if self.fault == "approach_scan_loss" and self.policy.phase == "approach_front":
            self.laser.set_enabled("lidar", False)
        if self.fault == "missing_registration" and self.policy.phase == "transfer" and "rgbd" in frames:
            stamp, f = frames["rgbd"]
            frames["rgbd"] = stamp, dict(f, native_valid=np.zeros_like(f["native_valid"]))
        frames.update(self.laser(now))
        return frames

    def close(self):
        self.laser.close()
        super().close()


def trial(number=36, seed=36, shift=(0, 0, 0), drop=10, level="typical", fault=None, folder=OUT, verbose=False, stow_delta=0.,
          approach_gap=None, planner=None, encoder_gain=1., encoder_scope="all", delay_ms=0, loss_after_ms=1000):
    plan = task(number)
    model = fixture(folder, plan, shift, drop)
    profile = Realism.preset(level, seed)
    route = CabinetRoute(plan, planner) if approach_gap is not None else None
    physical_start = HOME if route is None else (route.target-approach_gap, HOME[1], 0.)
    control = MobileTransfer(plan, references(folder, plan), route=route)
    if encoder_scope not in ("all", "transfer") or not np.isfinite(encoder_gain) or encoder_gain <= 0:
        raise ValueError("invalid encoder simulation")
    bus = MissionAudit(profile, fault, encoder_gain, encoder_scope, loss_after_ms)
    bus.phase = "ready"
    home = STOW.copy()
    home[0, :3] += stow_delta*np.array([1., .75, -.5])
    lab = staged_lab(model, replace(plan, q=home), profile, bus, 0., start=START, library=LIB, base=physical_start)
    bus.instrument(lab.plant)
    lab.plant.use_nominal_limits()
    camera = MobileSensors(lab.plant, profile, control, fault)
    d = lab.plant.data
    initial = d.body("block").xpos.copy()
    # Prior to the first wrist registration the higher surface bounds both.
    upper = plan.bounds.copy()
    upper[1, 2] += .008
    guard = MeasuredCollision(folder/"scene.xml", base_pose=control.origin, boxes=[upper])
    travel = TravelCheck(SensorDelivery(camera, profile), guard, LIDAR_TTL_MS)
    # Warm up the required lidar while disarmed. RGB-D is requested only at rest.
    travel(lab.now)
    lab.advance(((profile.lidar_delay_ms+profile.sensor_jitter_ms+19)//20)*20)
    robot = RobotRuntime(lab, parity=True, sensors=travel, required_sensors={"lidar": LIDAR_TTL_MS},
                         preflight=travel.preflight, observe_preflight=guard.observe, timeout_ms=160)
    reason = previous = None
    timeline = []
    mapped = revision = 0
    durations = []
    with robot, MissionWorker(delay_ms=delay_ms) as worker:
        control.worker = worker
        robot.initialize()
        obs = robot.arm()
        for _ in range(7700 if route else 5700):
            wall_start = perf_counter_ns()
            act = control.update(obs)
            bus.phase = control.phase
            if verbose and previous != bus.phase:
                print(len(bus.records), bus.phase, np.round(control.odom.pose, 5), obs.measured[17],
                      control.survey, flush=True)
            previous = bus.phase
            if control.revision != revision:
                guard.odometry.pose = control.odom.pose
                guard.observe(obs)
                revision = control.revision
            if len(control.map_heights) != mapped:
                guard.set_boxes(boxes(plan, control.map_heights[-1], control.survey[1]))
                mapped = len(control.map_heights)
            timeline.append((len(bus.records), *obs.measured, *control.odom.pose, obs.motors[6].current))
            if act is None:
                reason = control.error or "complete"
                break
            try:
                robot.submit_action(act)
                durations.append(((perf_counter_ns()-wall_start)/1e6, control.phase))
                obs = robot.step()
                worker.pace()
            except (ProtocolError, ValueError) as exc:
                reason = str(exc)
                break
            if obs is None:
                reason = robot.reason
                break
        bus.phase = "stop"
        if robot.is_running():
            robot.stop(reason or "timeout")
        stopped = first_confirmed = None
        # Keep observing a latched stop, including noisy/withdrawn reports.
        # This is a diagnostic recording limit, never an extension of a motor
        # deadline. No motion, recovery or new commands during observation.
        revocations = []
        for tick in range(1, 501):
            robot.poll_stop()
            if robot.state == "STOPPED" and lab.read().stop_confirmed:
                if stopped is None:
                    stopped = tick*20
                    if first_confirmed is None:
                        first_confirmed = stopped
                if tick*20-stopped >= 1000:
                    break
            elif stopped is not None:
                revocations.append(tick*20)
                stopped = None
        clean = bool(stopped and tick*20-stopped >= 1000 and robot._executor.stable_stop and not lab.read().queued
                     and not robot.remaining and not lab.first_failure() and not d.warning.number.any())
    for pair in lab.plant.contacts:
        if "payload" in pair:
            other = pair[1-pair.index("payload")]
            if other in ("bench", "destination") or other.startswith(("left_a_fin_", "left_b_fin_")):
                continue
        bus.unexpected.add("/".join(pair))
    goal = initial+[0., TRAVEL, -.001*drop]
    row = dict(number=number, seed=seed, level=level, shift=shift, drop=drop, fault=fault, reason=reason,
               events_ms=bus.events, unexpected=sorted(bus.unexpected), stopped=clean, stop_ms=stopped,
               stop_revoked=bool(revocations), revocations_ms=revocations, first_confirmed_ms=first_confirmed,
               stop_observed_ms=len(bus.stop_history), survey=control.survey, dock=control.dock, fits=control.fits,
               observed_move_mm=None if control.placement is None else (control.placement*1000).round(4).tolist())
    traces = dict(qpos=np.asarray(bus.states), samples=np.array(bus.records), initial=initial, goal=goal,
                  telemetry=np.array(timeline), stop_body=np.asarray(bus.stop_history))
    row["map_heights"] = control.map_heights
    row["stow_delta"] = stow_delta
    if durations:
        row["host_planning_ms"] = dict(p99=round(float(np.percentile([x for x, _ in durations],99)), 4),
                                        peak=round(max(durations)[0], 4), phase=max(durations)[1])
    row.update(approach=control.approach, approach_gap_m=approach_gap, encoder_gain=encoder_gain,
               encoder_scope=encoder_scope, registrations=control.registrations,
               payload=control.monitor.report(), injected_ms=bus.loss_ms, delay_ms=delay_ms,
               jobs=worker.metrics, map_update_ms=guard.update_ms)
    idx = [model.joint(name).qposadr[0] for name in
           ("base_x", "base_y", "base_heading", "lift", *lab.plant.arms.values())]
    traces["body"] = traces["qpos"][:, idx]
    # Replay passive TPU deflections as well as arm angles. No reach estimate
    # from this independent model is fed to the preflight or the controller.
    audit_data = mj.MjData(model)
    reach = []
    base = audit_data.body("base")
    tips = [audit_data.site(side+"_tip_"+fin) for side in ("left", "right") for fin in "ab"]
    for q in traces["qpos"]:
        audit_data.qpos[:] = q
        mj.mj_fwdPosition(model, audit_data)
        front = base.xmat.reshape(3, 3)[:, 0]
        reach.append(max(front@(t.xpos-base.xpos) for t in tips))
    traces["tip_x"] = np.asarray(reach)
    row.update(score(plan, row, traces))
    row.update(mission_score(row, traces))
    return row, traces


def mission_score(row, traces):
    """Require a complete return to stow in addition to the independent 1 ms grasp audit."""
    b, a, e = traces["body"], traces["samples"], row["events_ms"]
    if (b.shape != (len(a[::40]), 16) or not all(np.isfinite(x).all() for x in traces.values())):
        raise ValueError("invalid mobile history")
    faults = {"blind_survey": "inadequate support coverage", "lidar_loss": "lidar lease exhausted",
              "transit_loss": "lidar lease exhausted", "lost_verification": "no fresh stationary camera burst"}
    faults.update(payload_loss="payload support lost", approach_scan_loss="lidar lease exhausted",
                  missing_registration="missing cabinet edge", stalled_perception="stationary job timed out")
    fault = row["fault"]
    drift = np.ptp(b[-12:], axis=0)
    if "stop_body" in traces:
        # Keep the original second's rest check even when later feedback is
        # needed. Include every 1 ms physical sample from the second half of
        # that first second to the end. A later quiet patch cannot hide creep.
        history = traces["stop_body"]
        if history.shape != (row["stop_observed_ms"], 16) or len(history) < 1000:
            raise ValueError("missing post-brake physical measurements")
        drift = np.maximum(drift, np.ptp(history[500:], axis=0))
    quiet = bool((drift[:4] < [.0001, .0001, .001, .0001]).all() and max(drift[4:]) < .002)
    issues = list(row["issues"])
    if not quiet:
        issues.append("not_at_rest")
    cabinet = row.get("approach_gap_m") is not None
    home = np.linalg.norm(b[-1, :2]-(b[0, :2] if cabinet else HOME[:2]))*1000
    stow = np.max(abs(b[-1, 4:]-b[0, 4:]))
    stats = dict(home_error_mm=round(float(home), 4), stow_error_rad=round(float(stow), 6),
                 rest_verified=quiet)
    if "stop_body" in traces:
        stats.update(stop_base_span_mm=round(1000*float(np.linalg.norm(drift[:2])), 6),
                     stop_joint_span_rad=round(float(max(drift[4:])), 8))
    if not fault:
        phases = ("survey", "dock", "unfold", "view", "inspect", "close", "lift", "transfer",
                  "lower", "open", "retreat", "verify", "stow", "return", "stop")
        if not all(k in e for k in phases) or min(np.diff([e[k] for k in phases])) <= 0:
            issues.append("incomplete_route")
        else:
            dock, dest = b[e["unfold"]//40], b[e["lower"]//40]
            x = traces["tip_x"]
            if x.shape != (len(b),):
                raise ValueError("missing stow measurements")
            reach = max(x[:e["unfold"]//40].max(), x[(e["return"]+39)//40:].max())
            stats["stowed_max_x_mm"] = round(1000*float(reach), 3)
            if reach > STOW_MAX_X:
                issues.append("stow_overhang")
            measured = row["survey"]
            step = (dest[3]-dock[3])*1000
            park_x = b[e["survey"]//40, 0] if cabinet else 0.
            if (np.linalg.norm(dock[:2]-[park_x, 0.]) > .001 or abs(dock[3]-PICK) > .00035
                    or abs(dest[1]-dock[1]-TRAVEL) > .001 or abs(step+row["drop"]) > .5
                    or not measured or abs(1000*measured[1]+row["drop"]) > .5):
                issues.append("missed_dock")
            corridor = b[e["survey"]//40:e["back_out"]//40+1] if cabinet and "back_out" in e else b
            if cabinet:
                verified = ("localize", "approach_front", "park", "survey", "return", "back_out", "stop")
                approach = row.get("approach")
                if (not all(k in e for k in verified) or min(np.diff([e[k] for k in verified])) <= 0 or
                        not approach or not approach.get("points") or "final_gap_m" not in approach):
                    issues.append("incomplete_cabinet_route")
                else:
                    physical_gap = row["approach_gap_m"]-(park_x-b[0, 0])
                    stats["physical_park_gap_mm"] = round(physical_gap*1000, 4)
                    if abs(physical_gap-.060) > .020 or np.min(row["approach_gap_m"]-(b[:,0]-b[0,0])) < .030:
                        issues.append("missed_cabinet")
            if (home > 1 or stow > .010 or abs(b[-1, 3]-START) > .0021 or
                    np.max(abs(b[:, 2])) > .006 or np.max(abs(corridor[:, 0]-park_x)) > .003):
                issues.append("missed_return")
            stats.update(base_carry_mm=round(float((dest[1]-dock[1])*1000), 4),
                         lift_change_mm=round(float(step), 4),
                         survey_error_mm=round(abs(1000*measured[1]+row["drop"]), 4))
        return dict(**stats, issues=issues, expected=not issues, success=not issues)
    safe = (not row["success"] and quiet and row["stopped"] and not row["unexpected"]
            and row["reason"] == faults[fault] and not row["moved_before_close"])
    if fault == "payload_loss":
        loss = row["injected_ms"]
        safe = (safe and loss is not None and "lower" not in e and "open" not in e
                and 0 < e["stop"]-loss < 1000 and np.min(a[loss-30:loss-1, 5:7]) > .001
                and np.max(a[loss+2:, 5:7]) < .001)
        if loss is not None:
            stats["detection_ms"] = e["stop"]-loss
            stats["after_loss_mm"] = round(1000*float(np.linalg.norm(b[-1,:2]-b[loss//40,:2])), 3)
    elif fault == "missing_registration":
        safe = safe and "transfer" in e and "lower" not in e and "open" not in e
    elif fault == "stalled_perception":
        safe = safe and "dock" not in e and home < .1 and "unfold" not in e
    elif fault == "approach_scan_loss":
        safe = safe and "approach_front" in e and "park" not in e and "unfold" not in e
    elif fault == "transit_loss":
        held = a[e.get("hold", len(a)):]
        safe = (safe and "transfer" in e and "lower" not in e and len(held) >= 1000
                and np.min(held[:, 5:7]) > .001 and np.min(held[:, 3]) > .030
                and np.max(held[:, 7]) < .01 and 0 < e["stop"]-e["transfer"] <= 500)
    elif fault == "lost_verification":
        safe = safe and "verify" in e and "return" not in e and issues == ["incomplete"]
    else:
        safe = safe and "unfold" not in e and row["max_rise_mm"] < .1
        if fault == "blind_survey":
            safe = safe and "dock" not in e and home < .1
        else:
            safe = safe and "dock" in e and 0 < e["stop"]-e["dock"] <= 500
    return dict(**stats, issues=issues, expected=bool(safe), success=False)
