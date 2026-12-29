"""Carry one unrestrained, two-handled load with synchronized arm, lift and base commands."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from so101_arm_bridge.wire import ProtocolError
from .eraser_pick import translate
from .fingertip_calibration import load_fingertips
from .robust_bench import build_station
from .sim_runtime import Realism, create_simulator
from .step6_guard import MeasuredCollision
from .tape_motion import Chain
from .whole_body_validation import require


def fixture(scene, out):
    """An upright U-frame rests on a wide table with free handles 296 mm apart."""
    scene, out = Path(scene), Path(out)
    out.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(scene)
    tree.find("compiler").set("meshdir", str(scene.resolve().parent))
    world = tree.find("worldbody")
    world.find("geom[@name='bench']").attrib.update(pos=".555 0 .635", size=".133 .325 .02")
    for leg in world.findall("geom"):
        if leg.get("name", "").startswith("leg_"):
            x, y, z = leg.get("pos").split()
            leg.set("pos", f"{x} {-.29 if float(y) < .15 else .29} {z}")
    body = world.find("body[@name='block']")
    body.set("pos", ".447 .0086 .6852")
    handle = body.find("geom[@name='payload']")
    handle.attrib.update(pos=".018 .148 0", size=".033 .015 .03", mass=".024")
    ET.SubElement(body, "geom", dict(handle.attrib, name="payload_right", pos=".018 -.148 0"))
    ET.SubElement(body, "geom", dict(handle.attrib, name="payload_bridge", pos=".057 0 0",
                                     size=".006 .163 .03", mass=".012", rgba=".97 .60 .13 1"))
    src = out/"tray.xml"
    tree.write(src, encoding="utf-8", xml_declaration=True)
    return build_station(src)


def path(delta, start=None):
    cal = load_fingertips()
    if start is None:
        start = np.zeros((2, 6))
    return np.stack([translate(Chain(cal, side), q, np.asarray(delta), .2)
                     for side, q in zip(("left", "right"), start, strict=True)], axis=1)


def smooth(t):
    t = min(1., max(t, 0.))
    return t*t*(3-2*t)


def at(q, t):
    pos = smooth(t)*(len(q)-1)
    i = min(int(pos), len(q)-2)
    return q[i]+(q[i+1]-q[i])*(pos-i)


def command(q, grip=.044, vy=0., height=.2):
    return (*q[0], grip, *q[1], grip, 0., vy, 0., height)


def trajectory():
    """The policy sees only the current arm, lift and gripper encoder readings."""
    obs = yield
    ready = path([0., 0., .009])
    for i in range(64):
        obs = yield "ready", command(at(ready, (i+1)/40))
    q = ready[-1]
    for i in range(120):
        obs = yield "close", command(q, .044-.020*smooth((i+1)/95))
    up = path([0., 0., .034], q)
    for i in range(100):
        obs = yield "raise", command(at(up, (i+1)/80), .024)
    motion = path([0., 0., .014], up[-1])
    for i in range(220):
        s = i+1
        vy = .011*(smooth(s/35)-smooth((s-165)/35))
        obs = yield "carry", command(at(motion, s/165), .024, vy, .2+.005*smooth(s/35))
    # A slow column can still be moving when the wheels stop. Wait for
    # real feedback, then lower relative to the achieved column height.
    last = None
    stationary = 0
    for _ in range(160):
        lift = obs.motors[17]
        if (obs.base_at_rest and not lift.moving and not lift.speed and
                lift.position == last and abs(obs.measured[17]-.205) <= .002):
            stationary += 1
        else:
            stationary = 0
        last = lift.position
        if stationary >= 10:
            break
        obs = yield "settle", command(motion[-1], .024, height=.205)
    else:
        raise ValueError("unsettled carry")
    down = path([0., 0., -.048-(obs.measured[17]-.2)], motion[-1])
    for i in range(135):
        obs = yield "lower", command(at(down, (i+1)/105), .024, height=.205)
    for i in range(115):
        obs = yield "open", command(down[-1], .024+.020*smooth((i+1)/95), height=.205)

    retreat = path([0., 0., .056], down[-1])
    for i in range(135):
        obs = yield "retreat", command(at(retreat, (i+1)/110), height=.205)


def paired_feedback(phase, measured, applied):
    """Reject a split rack or asymmetric servo stall while carrying a shared load."""
    if not abs(measured[6]-measured[13]) <= .0015:
        raise ValueError("paired rack mismatch")
    if phase in ("raise", "carry", "settle", "lower"):
        if not max(abs(measured[i]-.024) for i in (6, 13)) <= .0015:
            raise ValueError("paired grip tracking lost")
        error = np.subtract(measured[:14], applied[:14])
        if not np.max(abs(error[:6]-error[7:13])) <= .025:
            raise ValueError("asymmetric arm tracking")


class _Audit:
    """Independent 1 ms sample stream. No scoring information reaches the policy."""
    def __init__(self, lab):
        plant = lab.plant
        self.phase = "ready"
        self.events = {}
        self.samples = []
        self.qpos = []
        self.unexpected = set()
        model, d = plant.model, plant.data
        handle_ids = [model.geom(n).id for n in ("payload", "payload_right", "payload_bridge")]
        self.ids = set(handle_ids)
        self.grips = {}
        for i in range(model.ngeom):
            name = model.geom(i).name
            for j, finger in enumerate(("left_a_", "left_b_", "right_a_", "right_b_")):
                if name.startswith(finger+"fin_"):
                    self.grips[tuple(sorted((handle_ids[j//2], i)))] = j
        self.table = model.geom("bench").id
        self.table_z = model.geom("bench").pos[2]+model.geom("bench").size[2]
        self.model, self.data = model, d
        self.block = d.body("block")
        self.initial = self.block.xpos.copy()
        self.f = np.empty(6)
        self.joints = [d.joint(n) for n in ("base_y", "lift", "left_elbow", "right_elbow")]
        self.sizes = model.geom_size[handle_ids]
        self.parts = [d.geom(i) for i in handle_ids]
        prepare = lab.motor_bus.prepare

        def attach(plan, plant):
            prepare(plan, plant)
            capture = plant.capture_registers

            def record(substep):
                capture(substep)
                self.sample()
            plant.capture_registers = record
        lab.motor_bus.prepare = attach

    def sample(self):
        d = self.data
        ms = len(self.samples)
        self.events.setdefault(self.phase, ms)
        if not ms % 40:
            self.qpos.append(d.qpos.copy())
        f = [0.]*5
        for i, contact in enumerate(d.contact):
            a, b = sorted(contact.geom)
            mj.mj_contactForce(self.model, d, i, self.f)
            if self.f[0] <= 1e-7:
                continue
            if (a, b) in self.grips:
                f[self.grips[a, b]] += self.f[0]
            elif self.table in (a, b) and (a in self.ids or b in self.ids):
                f[4] += self.f[0]
            else:
                self.unexpected.add(self.model.geom(a).name+"/"+self.model.geom(b).name)
        bottom = min(g.xpos[2]-abs(g.xmat[6:])@size for g, size in zip(self.parts, self.sizes))
        self.samples.append((*self.block.xpos, self.block.xmat[8], bottom-self.table_z, *f,
                             *(j.qpos[0] for j in self.joints)))


def score(samples, events, initial, *, interrupted):
    """Score actual motion and every payload contact, independently of the MCU verdict."""
    a = np.asarray(samples)
    if a.ndim != 2 or a.shape[1] != 14 or not np.isfinite(a).all():
        raise ValueError("invalid bimanual trace")
    start, carry, stop = (events[k] for k in ("raise", "carry", "stop"))
    end = events.get("lower", stop)
    if not events['close'] < start < carry < end <= stop < len(a):
        raise ValueError("invalid bimanual stage order")
    moving = a[carry:end]
    # Check physical displacement of all four mechanisms in the same 250 ms window.
    window = 250
    span = abs(moving[window:, 10:]-moving[:-window, 10:])
    overlap = (span > [.0015, .0001, .002, .002]).all(axis=1)
    all_fins = a[:, 5:9].min(axis=1) > .001
    support = a[:, 9] > .01
    tilt = np.rad2deg(np.arccos(a[:, 3].clip(-1., 1.)))
    delta = (a[-1, :3]-initial)*1000
    issues = []
    if not np.any(overlap):
        issues.append("no_concurrent_motion")
    if len(a)-stop < 1000 or not np.all(np.ptp(a[-500:, 10:], axis=0) < [.0001, .00005, .001, .001]):
        issues.append("physical_rest")
    if np.any(a[:events["close"], 5:9] > .001):
        issues.append("early_contact")
    if (not all_fins[start:end].all() or support[carry:end].any()
            or moving[:, 4].min() < .028 or tilt.max() > 3.):
        issues.append("incomplete_carry")
    if interrupted:
        if not all_fins[stop:].all() or support[stop:].any() or a[stop:, 4].min() < .028:
            issues.append("unheld_abort")
    else:
        opening, retreat = events["open"], events["retreat"]
        hit = np.flatnonzero(support[end:opening])
        first_free = np.flatnonzero(~all_fins[end:retreat])
        if (not len(hit) or not len(first_free) or hit[0] > first_free[0]
                or not support[end+first_free[0]] or a[end+first_free[0]:retreat, 4].max() > .001):
            issues.append("early_release")
        if ((a[retreat:, 5:9] > .001).any() or not support[retreat:].all() or
                np.linalg.norm(a[stop:, :3]-a[stop, :3], axis=1).max() > .0001):
            issues.append("unstable_release")
        if (np.linalg.norm(delta[:2]-[0., 36.3]) > 5. or abs(delta[2]) > .5
                or tilt[retreat:].max() > 1.):
            issues.append("missed_placement")
    return dict(issues=issues, concurrent_windows=int(overlap.sum()), window_ms=window,
                min_fin_n=round(float(moving[:, 5:9].min()), 4),
                min_gap_mm=round(float(moving[:, 4].min()*1000), 3),
                peak_tilt_deg=round(float(tilt.max()), 3),
                delta_mm=delta.round(3).tolist(),
                base_mm=round(float(a[-1, 10]*1000), 3),
                lift_travel_mm=round(float((a[-1, 11]-a[0, 11])*1000), 3),
                placement_error_mm=None if interrupted else
                round(float(np.linalg.norm(delta[:2]-[0., 36.3])), 3))


def trial(scene, model_path, out, mode, seed, fault):
    # This fixture starts at an aligned station with surveyed bench corners.
    # Keep motor delay, dead band and effort noise independent of controller state.
    profile = replace(Realism.preset(mode, seed), base_xy_sigma_m=0., base_yaw_sigma_rad=0.,
                      joint_zero_sigma_rad=0.)
    guard = MeasuredCollision(scene, boxes=[((.422, -.325, .5448), (.688, .325, .5848))])
    with create_simulator("mujoco", scene=model_path, bench=True, controller="parity",
                          realism=profile, measured_guard=guard) as robot:
        lab = robot._lab
        model = lab.plant.model
        require(model.joint('block_free').type[0] == mj.mjtJoint.mjJNT_FREE and
                np.isclose(model.body('block').mass[0], .060) and model.opt.timestep == .001,
                'expected a free 60 g load and 1 ms physics')
        audit = _Audit(lab)
        robot.initialize()
        obs = robot.arm()
        program = trajectory()
        next(program)
        changes = Counter()
        interrupted = fault == "right_loss"
        injected_ms = None
        error = None
        while True:
            try:
                phase, target = program.send(obs)
            except StopIteration:
                break
            paired_feedback(phase, obs.measured, obs.applied)
            audit.phase = phase
            admitted = robot.submit_action(obs.action("whole_body", [target]))
            changes.update(k for p in admitted for k in p.corrections)
            if (fault and injected_ms is None and phase == "carry" and phase in audit.events
                    and len(audit.samples) >= audit.events[phase]+1800):
                injected_ms = len(audit.samples)
                lab.motor_bus.inject[1, 11] = ["drop", "drop"] if interrupted else "drop"
            try:
                obs = robot.step()
            except ProtocolError as exc:
                if not interrupted or not injected_ms:
                    raise
                error = str(exc)
                break
            if obs is None:
                break
        audit.phase = "stop"
        if robot.is_running():
            robot.stop("bimanual_complete")
        confirmed = None
        revoked = False
        for tick in range(1, 51):
            try:
                robot.poll_stop()
            except ProtocolError:
                if not interrupted or robot.state != "FAULT" or lab.read().state != "FAULT":
                    raise
            if robot.state == "STOPPED" and lab.read().stop_confirmed:
                if confirmed is None:
                    confirmed = tick*20
            elif confirmed is not None:
                revoked = True
        cause = lab.first_failure()
        row = score(audit.samples, audit.events, audit.initial, interrupted=interrupted)
        issues = row["issues"]
        if audit.unexpected or any(lab.plant.data.warning.number):
            issues.append("unexpected_contact_or_warning")
        if (robot.remaining or lab.read().queued or any(lab.plant.last_speeds) or
                lab.motor_bus.inject or set(changes)-{"jaw_slew"}):
            issues.append("unclean_queue_or_clipping")
        if fault and (not injected_ms or lab.motor_bus.retry_transactions != 1):
            issues.append("missing_fault")
        if interrupted:
            if (robot.state != "FAULT" or lab.read().state != "FAULT" or confirmed or
                    not cause or cause["name"] != "right_elbow_roll" or cause["read_code"] != 2 or
                    audit.events["stop"]-injected_ms > 60):
                issues.append("unlatched_fault")
        elif not confirmed or revoked or cause or robot.state != "STOPPED":
            issues.append("stop_unconfirmed")
        label = f"{mode}-{seed}-{fault or 'nominal'}"
        row.update(label=label, level=mode, seed=seed, events_ms=audit.events, fault=fault,
                   injected_ms=injected_ms, state=robot.state, error=error,
                   stop_confirmed_ms=confirmed, cause=cause, corrections=dict(changes),
                   retry_transactions=lab.motor_bus.retry_transactions,
                   unexpected=sorted(audit.unexpected), success=not interrupted and not issues,
                   expected=not issues)
        np.savez_compressed(Path(out)/(label+".npz"), samples=audit.samples, qpos=audit.qpos,
                            initial=audit.initial)
        return row


def bimanual_suite(scene, out, workers=4):
    out = Path(out)
    model_path = fixture(scene, out)
    cases = (("ideal", 7000, None), ("typical", 7001, None),
             ("stress", 7002, "right_retry"), ("stress", 7002, "right_loss"))
    if workers == 1:
        trials = [trial(scene, model_path, out, *spec) for spec in cases]
    else:
        with ProcessPoolExecutor(max_workers=min(workers, len(cases))) as pool:
            jobs = [pool.submit(trial, scene, model_path, out, *spec) for spec in cases]
            trials = [job.result() for job in jobs]
    report = dict(trials=trials, passed=sum(t["expected"] for t in trials),
                  success=all(t["expected"] for t in trials), mass_g=60,
                  scene=model_path.name, calibrated_station=True,
                  hardware_connected=False, physical_validation_passed=False)
    (out/"results.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    return report
