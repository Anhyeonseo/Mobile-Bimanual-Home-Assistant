"""Guarded surface-search bench. Only the plant and independent audit know the plane."""
from dataclasses import dataclass, replace

import mujoco as mj
import numpy as np

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.robot_runtime import RobotRuntime
from so101_arm_bridge.surface_contact import PITCH, SurfaceProbe
from so101_arm_bridge.wire import ProtocolError
from .executor_timing import DelayedLab
from .feedback_bus import signed
from .fingertip_calibration import load_fingertips
from .realism import Realism
from .realism_io import EffortBus
from .sim_collision import CollisionCheck
from .sim_runtime import LAYOUT, PROFILE, ROOT
from .tape_collision import CollisionChecker
from .tape_grasp import _scene
from .tape_motion import Chain, errors, fit_path
from .upgrade_trials import CompliantPlant

LIBRARY = ROOT/"build/sil_surface/libwhole_body_sil.so"
START_M = .599
CLEARANCE_M = .020
PATCH_M = .005
# Reserve space for lateral fin flex and the quantized unloading stroke.
# Kept separate from the actual 5 mm footprint criterion.
EDGE_RESERVE_M = .0015


def contact_task(row):
    # One historical hover lacks the hover flag. Require explicit contact
    # intent AND a target consistent with the nominal top.
    return (row["task"] == "tape" and row.get("hover_above_target_m") == 0
            and abs(row["goal_tip_m"][2]-row["cabinet_bounds_m"][1, 2]) < .002)


@dataclass(frozen=True)
class Approach:
    q: np.ndarray
    width: np.ndarray
    pitch: tuple
    retreat: tuple
    xy: np.ndarray
    rotation: np.ndarray
    bounds: np.ndarray
    offset: np.ndarray


def approach(row, trace):
    if not contact_task(row):
        raise ValueError("not a surface contact task")
    chain = Chain(load_fingertips(), "left")
    rotation = trace["target_rotation"][-1, 0]
    tip = trace["probe_offset_m"]
    goal = trace["tape_xyz_m"]
    if (not np.allclose(goal[:2], row["target_fixed_tip_m"][:2])
            or not np.allclose(trace["cabinet_bounds_m"], row["cabinet_bounds_m"])):
        raise ValueError("surface archive mismatch")
    midpoint = goal - rotation @ tip + [0., 0., CLEARANCE_M]
    q, _, ok = fit_path(chain, midpoint[None], rotation[None], trace["q_rad"][-1, :1],
                        START_M, np.array([0.]))
    p, r, linear, axes = chain.forward(q, START_M)
    if not ok or np.linalg.norm(p[0]-midpoint) > .0001 or np.linalg.norm(errors(r, rotation[None])) > .001:
        raise ValueError("unreachable surface approach")
    jac = linear[0] + np.cross(axes[0], r[0] @ tip)
    seed = q + np.linalg.pinv(np.vstack((linear[0].T, axes[0].T)), rcond=.01)[:, 2]*.006
    up, _, ok = fit_path(chain, midpoint[None]+[0., 0., .006], rotation[None],
                         seed, START_M, np.array([0.]))
    pos, rot, _, _ = chain.forward(up, START_M)
    if (not ok or np.linalg.norm(pos[0]-midpoint-[0., 0., .006]) > .0001
            or np.linalg.norm(errors(rot, rotation[None])) > .001):
        raise ValueError("unreachable vertical retreat")
    return Approach(np.vstack([q, trace["q_rad"][-1, 1]]), trace["rack_width_m"][-1],
                    tuple(jac[list(PITCH), 2]), tuple(up[0]-q[0]), goal[:2], rotation,
                    row["cabinet_bounds_m"], tip)


def permitted(m, c, xy, *, radius=PATCH_M):
    table = m.geom("bench").id
    if table not in c.geom:
        return False
    other = c.geom2 if c.geom1 == table else c.geom1
    normal = c.frame[:3] if c.geom1 == table else -c.frame[:3]
    return (m.geom(other).name == "left_b_fin_tip" and normal[2] > .999
            and np.linalg.norm(c.pos[:2]-xy) <= radius and c.dist >= -.0025)


class ProbeCheck(CollisionCheck):
    """Independent SIL veto. No geometry readings enter the search controller.

    Unlike an arm position setpoint, a lift goal is a speed-loop reference.
    Check the reachable column travel over the short command lease, including
    delayed braking, instead of teleporting it to its lookahead setpoint.
    """
    def __init__(self, plant, xy, probe):
        super().__init__(plant)
        self.xy = xy
        self.probe = probe

    def _permitted(self, contact):
        if super()._permitted(contact):
            return True
        if self.probe.phase not in ("seek", "confirm", "hold", "retreat"):
            return False
        entering = self.probe.phase == "seek" and contact.dist > .0005
        radius = PATCH_M-EDGE_RESERVE_M if entering else PATCH_M
        return permitted(self._model, contact, self.xy, radius=radius)

    def _endpoint(self, row):
        joints, twist = super()._endpoint(row)
        h = self._plant.data.joint("lift").qpos[0]
        # 100 raw = 2.131 mm/s. 120 ms lease + 40 ms actuator delay.
        joints[0] = np.clip(joints[0], h-.0004, h+.0004)
        return joints, twist


def session(folder, plan, dz_mm, profile, bus, probe, vision=None):
    bounds = plan.bounds.copy()
    bounds[1, 2] += dz_mm*.001
    scene = dict(cabinet_bounds_m=bounds)
    if vision is not None:
        scene["tape_patches"] = vision.patches
    model = _scene(folder, scene, None, None)
    lab = staged_lab(model, plan, profile, bus, vision.pan_away if vision is not None else 0.)
    sensors = vision.camera(lab.plant, profile) if vision is not None else None
    return RobotRuntime(lab, parity=True, sensors=sensors,
                        preflight=ProbeCheck(lab.plant, plan.xy, probe), timeout_ms=120)


def staged_lab(model, plan, profile, bus, pan_away, *, start=START_M, library=LIBRARY, base=(0., 0., 0.)):
    """Seed both physical poses and outstanding servo holds at the high cabinet."""

    def factory(config, geometry):
        plant = CompliantPlant(config, geometry, model, bench=True, realism=profile, parity=True)
        d = plant.data
        motor = plant.motor_dynamics
        for i, name in plant.arms.items():
            q = plan.q[i//7, i%7] + (motor.zero_rad[i] if motor else 0.)
            if i == 0:
                q += pan_away
            d.joint(name).qpos[0] = d.actuator(name).ctrl[0] = q
        for side, width in zip(("left", "right"), plan.width):
            for k in "ab":
                d.joint(f"{side}_jaw_{k}").qpos[0] = width/2
            plant.drive_jaw(side, width/2)
        d.joint("lift").qpos[0] = start
        for name, value in zip(("base_x", "base_y", "base_heading"), base, strict=True):
            d.joint(name).qpos[0] = value
        mj.mj_forward(plant.model, d)
        plant._sense()
        if motor:
            motor.initialize_pose({i: int(plant.values[i]) for i in plant.arms},
                                  jaw_words={i: int(plant.values[i]) for i in (6, 13)})
        return plant

    return DelayedLab(load_profile(PROFILE), library, LAYOUT, motor_bus=bus, plant_factory=factory)


class AuditBus(EffortBus):
    """Perturb the STS replies upstream of C. Truth flows only to the scorer."""

    def __init__(self, profile, plan, fault, gain):
        super().__init__(profile)
        self.plan, self.fault, self.gain = plan, fault, gain
        self.phase = "zero"
        self.force = np.empty(6)
        self.peak = self.xy_mm = self.depth_mm = self.ms = 0
        self.touch_ms = self.last_contact_ms = None
        self.hold = []
        self.history = []
        self.other = set()
        self.first_height = self.after_mm = None

    def raw(self, plant, i, now):
        data = super().raw(plant, i, now)
        if i not in PITCH:
            return data
        word = int.from_bytes(data[13:], "little")
        value = (word & 32767) * (-1 if word & 32768 else 1)
        value = round(value*self.gain)
        if self.fault == "stuck_current":
            value = 0
        if 1600 <= now and self.fault == "single_axis" and i == PITCH[0]:
            value += 36
        if 1600 <= now < 1620 and self.fault == "spike":
            value += (48, -32, -16)[PITCH.index(i)]
        return data[:13]+signed(value).to_bytes(2, "little")

    def prepare(self, plan, plant):
        super().prepare(plan, plant)
        capture = plant.capture_registers
        m, d = plant.model, plant.data
        table = m.geom("bench").id

        def score(substep):
            capture(substep)
            self.ms += 1
            load = 0.
            for index, c in enumerate(d.contact):
                if table not in c.geom:
                    continue
                mj.mj_contactForce(m, d, index, self.force)
                if self.force[0] <= 1e-7:
                    continue
                if not permitted(m, c, self.plan.xy):
                    self.other.add(m.geom(c.geom1+c.geom2-table).name)
                    continue
                self.depth_mm = max(self.depth_mm, -c.dist*1000)
                self.xy_mm = max(self.xy_mm, float(np.linalg.norm(c.pos[:2]-self.plan.xy)*1000))
                load += float(self.force[0])
            if load > .01:
                if self.touch_ms is None:
                    self.touch_ms = self.ms
                    self.first_height = d.joint("lift").qpos[0]
                    self.after_mm = 0.
                self.after_mm = max(self.after_mm, float((self.first_height-d.joint("lift").qpos[0])*1000))
                self.last_contact_ms = self.ms
            if self.phase == "hold":
                self.hold.append(load)
            self.history.append(load)
            self.peak = max(self.peak, load)
        plant.capture_registers = score


def trial(folder, plan, *, name, dz_mm, level, seed, gain=1., fault=None, zero_sigma_deg=0.,
          vision=None):
    profile = Realism.preset(level, seed)
    if zero_sigma_deg is not None:
        profile = replace(profile, joint_zero_sigma_rad=float(np.deg2rad(zero_sigma_deg)))
    bus = AuditBus(profile, plan, fault, gain)
    probe = SurfaceProbe(plan.pitch, plan.retreat)
    bounds = plan.bounds.copy()
    bounds[1, 2] += dz_mm*.001
    events, timeline = {}, []
    clearance, angle, reason = np.inf, 0., None
    with session(folder, plan, dz_mm, profile, bus, probe, vision) as robot:
        plant = robot._lab.plant
        m, d = plant.model, plant.data
        checker = CollisionChecker(m)
        robot.initialize()
        obs = robot.arm()
        if abs(obs.measured[17]-START_M) > .0001 or m.opt.timestep != .001:
            raise RuntimeError("wrong surface fixture or timebase")
        for k in range(2600):
            if vision is not None and not vision.policy.aligned:
                action = vision.policy.update(obs)
                vision.audit(d, plan)
                bus.phase = vision.policy.phase
            else:
                action = probe.update(obs)
                bus.phase = probe.phase
            events.setdefault(bus.phase, bus.ms)
            timeline.append((bus.ms, bus.phase, obs.measured[17], probe.load_counts,
                             probe.deflection_ticks, *(obs.motors[i].current for i in PITCH)))
            if action is None:
                reason = probe.reason or "vision_rejected"
                break
            if fault == "drop" and k == 100:
                robot._lab.drop_reply = True
            if fault == "loss" and bus.phase == "hold" and bus.ms-events["hold"] == 100:
                # Unexpected loss of physical support while the policy is holding.
                m.geom("bench").contype[0] = m.geom("bench").conaffinity[0] = 0
            try:
                robot.submit_action(action)
                obs = robot.step()
            except ValueError as exc:
                if not str(exc).startswith("collision at "):
                    raise
                if vision is not None:
                    vision.veto = str(exc)
                reason = "collision_veto"
                break
            except ProtocolError as exc:
                if fault != "drop" or "telemetry response timeout" not in str(exc):
                    raise
                reason = "telemetry_timeout"
                robot._lab.drop_reply = False
                break
            if obs is None:
                reason = robot.reason
                break
            if bus.phase == "hold":
                r = d.site("left_tcp").xmat.reshape(3, 3)
                angle = max(angle, float(np.rad2deg(np.linalg.norm(errors(r[None], plan.rotation[None])))))
            if k % 5 == 0 or bus.phase in ("confirm", "hold", "retreat"):
                distances = checker.check(d, bounds)
                clearance = min(clearance, *(r["distance_m"] for key, r in distances.items()
                                             if key != "left_tip"))
        if not reason:
            raise RuntimeError("incomplete surface trial")
        bus.phase = "stop"
        if robot.is_running():
            robot.stop(reason)
        stop_ms = robot.now_ms
        for _ in range(50):
            if robot._executor.stable_stop and robot._lab.read().stop_confirmed:
                break
            robot.poll_stop()
        stop_ms = robot.now_ms-stop_ms
        held = len(bus.hold) >= probe.HOLD_MS and min(bus.hold) > .01
        released = bus.last_contact_ms is not None and bus.ms-bus.last_contact_ms >= 200
        # A safety veto, STOP without proof, a false confirmation or a brief
        # break in support can never become a successful contact trial.
        stationary = robot._executor.stable_stop and robot._lab.read().stop_confirmed
        clean = (stationary and clearance > 0 and not bus.other
                 and bus.peak < 1. and bus.depth_mm < 1.)
        success = (clean and robot.state == "STOPPED" and reason == "released" and held
                   and released and angle <= 5. and bus.touch_ms <= events["confirm"])
        descent = [1000*(START_M-h) for _, phase, h, *_ in timeline if phase == "hold"]
        return dict(name=name, dz_mm=dz_mm, level=level, seed=seed,
                    zero_sigma_deg=round(float(np.rad2deg(profile.joint_zero_sigma_rad)), 4),
                    gain=gain, fault=fault, reason=reason, events_ms=events,
                    first_contact_ms=bus.touch_ms, hold_ms=len(bus.hold),
                    hold_descent_mm=round(float(np.median(descent)), 4) if descent else None,
                    after_contact_mm=None if bus.after_mm is None else round(bus.after_mm, 4),
                    hold_min_n=round(min(bus.hold, default=0.), 5), peak_n=round(bus.peak, 5),
                    max_xy_mm=round(bus.xy_mm, 4), max_rotation_deg=round(angle, 4),
                    max_penetration_mm=round(bus.depth_mm, 4), clearance_mm=round(1000*clearance, 4),
                    unexpected=sorted(bus.other), released=released, stop=robot.state, stop_ms=stop_ms,
                    stationary=bool(stationary), clean=bool(clean), success=bool(success)), timeline, bus.history
