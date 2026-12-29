"""Closed-loop SIL fixture and independent 1 ms eraser transfer audit."""
import mujoco as mj
import numpy as np

from so101_arm_bridge.robot_runtime import RobotRuntime
from .eraser_pick import EraserPick, plan_pick
from .fingertip_calibration import load_fingertips
from .realism import Realism
from .realism_io import EffortBus, SensorDelivery
from .sim_collision import CollisionCheck
from .surface_bench import START_M, staged_lab
from .tape_grasp import _scene
from .vision_bench import BurstCamera, template

MASS_KG = .012
FRICTION = 1.


def make_model(folder, plan, shift_mm, friction=FRICTION):
    bounds = plan.bounds.copy()
    bounds[1, 2] += .001*shift_mm[2]
    model = _scene(folder, dict(cabinet_bounds_m=bounds,
                   object_center_m=plan.centre+np.asarray(shift_mm)*.001,
                   object_size_m=plan.size, object_yaw_rad=plan.yaw), MASS_KG, friction)
    model.geom("payload").rgba[:3] = [.90, .91, .95]
    return model


def references(folder, plan):
    from .tape_motion import Chain
    chain = Chain(load_fingertips(), "left")
    views = [plan, plan.inspection(chain)]
    if plan.side_view is not None:
        views.append(plan.inspection(chain, plan.side_view))
    return tuple(template(folder, view) for view in views)


class Audit(EffortBus):
    def __init__(self, profile):
        super().__init__(profile)
        self.phase = "view"
        self.records = []
        self.states = []
        self.events = {}
        self.unexpected = set()

    def prepare(self, plan, plant):
        super().prepare(plan, plant)
        capture = plant.capture_registers
        m, d = plant.model, plant.data
        obj, bench = m.geom("payload").id, m.geom("bench").id
        dest = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, "destination")
        tables = {bench} if dest < 0 else {bench, dest}
        force = np.empty(6)
        block = d.body("block")
        table_z = m.geom("bench").pos[2]+m.geom("bench").size[2]
        half = m.geom("payload").size
        if dest >= 0:
            second = m.geom(dest)
            boundary = second.pos[1]-second.size[1]
            second_z = second.pos[2]+second.size[2]

        def sample(substep):
            capture(substep)
            ms = len(self.records)
            self.events.setdefault(self.phase, ms)
            load = [0., 0.]
            support = 0.
            for i, c in enumerate(d.contact):
                if obj not in c.geom and not tables.intersection(c.geom):
                    continue
                mj.mj_contactForce(m, d, i, force)
                if force[0] < 1e-7:
                    continue
                if obj in c.geom:
                    other = c.geom1+c.geom2-obj
                    if other in tables:
                        support += force[0]
                        continue
                    name = m.geom(other).name
                    if name.startswith(("left_a_fin_", "left_b_fin_")):
                        load[int(name.startswith("left_b"))] += force[0]
                        continue
                self.unexpected.add(m.geom(c.geom1).name+"/"+m.geom(c.geom2).name)
            r = block.xmat.reshape(3, 3)
            # Use the higher surface until the entire footprint crosses the seam.
            z = table_z
            if dest >= 0 and block.xpos[1]-abs(r[1])@half >= boundary:
                z = second_z
            bottom = block.xpos[2]-z-abs(r[2])@half
            self.records.append((*block.xpos, bottom, r[2, 2], *load, support))
            if ms % 40 == 0:
                self.states.append(d.qpos.copy())
        plant.capture_registers = sample


def run_trial(folder, plan, refs, *, level, seed, shift_mm, fault=None, friction=FRICTION):
    profile = Realism.preset(level, seed)
    model = make_model(folder, plan, shift_mm, friction)
    controller = EraserPick(plan, refs)
    bus = Audit(profile)
    lab = staged_lab(model, plan.entry(controller.chain), profile, bus, plan.pan)
    camera = BurstCamera(lab.plant, profile, controller, fault)
    initial = lab.plant.data.body("block").xpos.copy()
    robot = RobotRuntime(lab, parity=True, sensors=SensorDelivery(camera, profile),
                         preflight=CollisionCheck(lab.plant), timeout_ms=120)
    timeline, independent = [], []
    reason = None
    d = lab.plant.data
    with robot:
        robot.initialize()
        obs = robot.arm()
        for k in range(1800):
            act = controller.update(obs)
            bus.phase = controller.phase
            if len(controller.fits) > len(independent):
                mid = (d.site("left_tip_a").xpos+d.site("left_tip_b").xpos)*.5
                src = initial-[0, 0, plan.size[2]*.5]
                independent.append(((mid-src)*1000).round(4).tolist())
            timeline.append((len(bus.records), obs.measured[6], obs.anchor[6], obs.motors[6].current,
                             *obs.measured[:6]))
            if act is None:
                reason = controller.error or "complete"
                break
            try:
                robot.submit_action(act)
                obs = robot.step()
            except ValueError as exc:
                if not str(exc).startswith("collision at "):
                    raise
                reason = str(exc)
                break
            if obs is None:
                reason = robot.reason
                break
        if not reason:
            raise RuntimeError("incomplete eraser request")
        bus.phase = "stop"
        if robot.is_running():
            robot.stop(reason)
        stopped, revoked = None, False
        for tick in range(1, 51):
            robot.poll_stop()
            if robot.state == "STOPPED" and lab.read().stop_confirmed:
                if stopped is None:
                    stopped = tick*20
            elif stopped is not None:
                revoked = True
        clean = bool(stopped and not revoked and robot._executor.stable_stop and not lab.read().queued
                     and not robot.remaining and not lab.first_failure() and not d.warning.number.any())
        if not clean:
            reason += " / "+str(robot.reason)
    a = np.array(bus.records)
    row = dict(name=plan.name, level=level, seed=seed, shift_mm=shift_mm, fault=fault,
               friction=friction, reason=reason, stopped=clean, stop_ms=stopped, stop_revoked=revoked,
               events_ms=bus.events, unexpected=sorted(bus.unexpected), fits=controller.fits,
               measured_offset_mm=independent,
               observed_move_mm=None if controller.placement is None else (controller.placement*1000).round(4).tolist(),
               jaw_current_mean=None if not controller.jaw_samples else round(float(np.mean(controller.jaw_samples)), 3))
    return row, dict(qpos=np.asarray(bus.states), samples=a, telemetry=np.array(timeline),
                     initial=initial, goal=initial+plan.transfer), camera.samples


def score(plan, result, traces):
    """Require a real, continuous two-fin lift and a stable, correctly oriented setdown."""
    a, initial, goal = (traces[k] for k in ("samples", "initial", "goal"))
    if (a.ndim != 2 or a.shape[1] != 8 or not len(a) or not np.isfinite(a).all()
            or not np.isfinite(traces["qpos"]).all()):
        raise ValueError("invalid eraser history")
    events = result["events_ms"]
    both = np.min(a[:, 5:7], axis=1) > .001
    free = np.max(a[:, 5:7], axis=1) < .001
    supported = a[:, 7] > .01
    tilt = np.rad2deg(np.arccos(a[:, 4].clip(-1., 1.)))
    end_error = np.linalg.norm(a[-1, :2]-goal[:2])*1000
    stop = events["stop"]
    # Entire footprint inside the table, for any yaw or tilt, using a
    # conservative circumscribed sphere about the free object's centre.
    edge = np.min(np.minimum(a[:, :2]-plan.bounds[0, :2], plan.bounds[1, :2]-a[:, :2]))
    margin = edge-np.linalg.norm(plan.size)*.5
    issues = []
    if result["reason"] != "complete" or result["observed_move_mm"] is None:
        issues.append("incomplete")
    if result["unexpected"] or margin <= 0:
        issues.append("contact_or_edge")
    if not result["stopped"] or len(a)-stop < 1000:
        issues.append("unconfirmed_stop")
    close = events.get("close", stop)
    if not free[:close].all() or np.linalg.norm(a[:close, :2]-initial[:2], axis=1).max(initial=0.) > .0005:
        issues.append("premature_contact")
    stats = {}
    stages = ("close", "lift", "hold", "transfer", "lower", "open", "retreat", "stop")
    if all(s in events for s in stages):
        t = [events[s] for s in stages]
        if min(np.diff(t)) <= 0:
            raise ValueError("invalid stage order")
        _, lift, hold, move, lower, opening, retreat, _ = t
        carrying = slice(hold, lower)
        clearance = float(a[carrying, 3].min())
        min_load = float(a[carrying, 5:7].min())
        if (move-hold < 500 or clearance <= .030 or supported[carrying].any()
                or not both[carrying].all() or not both[lift:lower].all()):
            issues.append("failed_lift_or_transfer")
        unheld = a[lift:retreat, 3][~both[lift:retreat]]
        unsupported = float(unheld.max(initial=0.))
        first_support = np.flatnonzero(supported[lower:retreat])
        first_release = np.flatnonzero(~both[lower:retreat])
        supported_first = bool(len(first_support) and len(first_release)
                               and first_support[0] <= first_release[0])
        if not supported_first or unsupported > .001 or not supported[opening:retreat].any():
            issues.append("dropped_before_setdown")
        if (not free[retreat:].all() or not supported[retreat:].all()
                or np.linalg.norm(a[stop:, :3]-a[stop, :3], axis=1).max() > .0001):
            issues.append("unstable_release")
        if tilt[-1000:].max() > 3. or end_error > 5. or abs(a[-1, 2]-goal[2]) > .0005:
            issues.append("missed_placement")
        stats.update(supported_before_release=supported_first,
                     carry_min_mm=round(clearance*1000, 4), min_fin_n=round(min_load, 5),
                     unsupported_gap_mm=round(unsupported*1000, 4),
                     peak_tilt_deg=round(float(tilt.max()), 3), hold_ms=move-hold)
    else:
        issues.append("missing_stages")
    return dict(success=not issues, issues=issues, final_error_mm=round(float(end_error), 4),
                final_tilt_deg=round(float(tilt[-1]), 3), min_edge_mm=round(float(margin*1000), 3),
                delta_mm=((a[-1, :3]-initial)*1000).round(4).tolist(),
                moved_before_close="premature_contact" in issues,
                max_rise_mm=round(float(a[:, 2].max()-initial[2])*1000, 4), **stats)
