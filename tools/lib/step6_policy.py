"""Policy interchange on one moving 18-axis robot, with a delayed C controller.

All predictors are synthetic interfaces, not checkpoints. Only the scorer reads
the plant or command log. The async worker is a real thread, with the fixture
gating its completion against the virtual clock (no wall-clock speed claims).
"""
from __future__ import annotations

from queue import Queue
from threading import Event

import numpy as np

from so101_arm_bridge.policy_worker import PolicyWorker

from .action_ik import OfflineIK
from .executor_validation import _cartesian
from .realism import Realism
from .sim_runtime import create_simulator
from .system_trials import example_action, usable_points
from .whole_body_validation import require

_AGES = {"rgbd": 400, "lidar": 500}
_TIMEOUT = 320
_SEED = 24601
_LATENCIES = (20, 60, 40, 80, 20, 60)


def _velocity(obs):
    """50 Hz velocity command including both elbow rolls, jaws, drive and lift."""
    require(len(obs.features) == 49 and tuple(obs.features[-18:]) == obs.applied,
            "proprioception or previous-action mismatch")
    row = [.080, -.055, .070, .050, .060, -.055, -.004,
           -.080, -.050, .070, -.050, .060, .055, -.004, .009, .003, .012, .007]
    return obs.action("velocity", [row])


def _cartesian_delta(obs, profile):
    """One 100 ms, base-frame TCP delta with observed visual input."""
    frame = obs.sensors["rgbd"].payload
    require(frame["rgb"].shape == (240, 320, 3) and frame["valid"].any(),
            "missing visual input")
    row = _cartesian(profile, obs.anchor, True)
    return obs.action("tcp_delta", [row], dt_ms=100)


def _chunk(obs):
    """An overlapping 20x14 chunk with absolute angles and normalized widths."""
    rows = []
    for i in range(1, 21):
        row = list(obs.anchor[:14])
        row[0] -= .002*i
        row[7] += .002*i
        row[6] = row[13] = .65
        rows.append(row)
    return obs.action("aloha", rows)


def _predict(obs):
    row = [0.]*18
    row[3], row[10] = .15, -.15
    return obs.action("velocity", [row]*4)


class _Session:
    """Keep policy inputs separate from retrospective physical measurements."""
    def __init__(self, robot):
        self.robot = robot
        self.trace = []
        robot.initialize()
        self.obs = robot.arm()
        self.start = self.obs.now_ms
        self.observe()

    def observe(self):
        o = self.obs
        require(o is not None, f"lost control stream {self.robot.state} {self.robot.reason}")
        for key, age in _AGES.items():
            frame = o.sensors[key]
            require(0 <= o.now_ms-frame.captured_ms < age and frame.payload["valid"].any(),
                    f"no fresh {key} observation")

    def switch(self):
        self.obs = self.robot.switch_policy()
        self.observe()
        require(not self.robot.remaining, "switch failed to discard local plan")

    def submit(self, action):
        count = usable_points(action, self.obs.now_ms, _TIMEOUT, 20)
        batch = self.robot.submit_action(action)
        require(0 < len(batch) == count, "incorrect deadline-limited trajectory")
        return batch

    def tick(self, kind):
        self.obs = o = self.robot.step()
        self.observe()
        # Only these measurements in the audit section use MuJoCo coordinates.
        p = self.robot._lab.plant
        q = [float(p.data.joint(p.arms[i]).qpos[0]) for i in (0, 7, 3, 10)]
        self.trace.append(dict(t_ms=o.now_ms-self.start, phase=kind, sample=o.ticket.sample,
                               applied_ms=o.applied_ms, applied=o.applied, arms_rad=q,
                               width_mm=[1000*o.measured[i] for i in (6, 13)],
                               x_mm=p.pose[0]*1000, height_mm=float(p.data.joint("lift").qpos[0]*1000)))
        return o


def _cycle(s, profile):
    """Run all formats, then three rate/horizon regimes without resetting poses."""
    rows = []
    formats = tuple(s.robot.formats)
    require(len(formats) == 12, "incomplete format matrix")
    planned = 0
    measured = [s.obs.measured]
    for index, kind in enumerate(formats):
        if index:
            s.switch()
        batch = s.submit(example_action(s.obs, kind, profile))
        planned += len(batch)
        for point in batch:
            require(s.tick("formats").anchor == point.target, f"{kind} command mismatch")
            measured.append(s.obs.measured)
    moving = int(np.count_nonzero(np.ptp(measured, axis=0) > .001))
    require(moving == 18, "a policy channel did not move")
    rows.append(dict(name="formats", formats=list(formats), admitted=planned, requested=120,
                     expired_tail=120-planned, moving_channels=moving))

    for name, predictor, calls, interval in (
        ("rl_50hz", _velocity, 50, 1),
        ("vla_10hz", lambda o: _cartesian_delta(o, profile), 12, 5),
        ("act_20x14", _chunk, 10, 5),
    ):
        s.switch()
        first = s.trace[-1]
        sent = requested = admitted = pending = 0
        for _ in range(calls):
            action = predictor(s.obs)
            pending += s.robot.remaining
            batch = s.submit(action)
            requested += len(action.rows)*action.dt_ms//20
            admitted += len(batch)
            require(len(batch) >= interval, f"{name} underflow")
            for point in batch[:interval]:
                require(s.tick(name).anchor == point.target, f"{name} packet changed")
                sent += 1
        pending += s.robot.remaining
        require(admitted == sent+pending, "superseded endpoints lost from accounting")
        last = s.trace[-1]
        pan = np.subtract(last["arms_rad"][:2], first["arms_rad"][:2])
        jaws = np.subtract(last["width_mm"], first["width_mm"])
        base = last["x_mm"] - first["x_mm"]
        lift = last["height_mm"] - first["height_mm"]
        sign = -1 if name == "act_20x14" else 1
        require(sign*pan[0] > .025 and -sign*pan[1] > .025,
                f"{name} did not physically move both arms in the expected directions {pan}")
        if name == "rl_50hz":
            require(base > 3 and lift > .25 and min(jaws) >= -4.25 and max(jaws) < -3.2,
                    f"no coordinated response {base}, {lift}, {jaws}")
        if name == "act_20x14":
            require(requested > admitted > sent and min(jaws) > 2.,
                    "missing ACT truncation, replacement or jaw movement")
        rows.append(dict(name=name, calls=calls, interval_ms=20*interval,
                         requested=requested, admitted=admitted, sent=sent,
                         expired_tail=requested-admitted, superseded=pending,
                         pan_rad=pan.tolist(), jaws_mm=jaws.tolist(), base_mm=base, lift_mm=lift))
    return rows


def _async(s):
    """Hold the actual inference thread until each virtual completion time."""
    robot = s.robot
    s.switch()
    s.submit(s.obs.action("left_arm", [s.obs.anchor[:7]]*4))
    s.tick("async")
    started, release = Queue(), Event()

    def predict(obs):
        started.put(obs.ticket)
        if not release.wait(15):
            raise RuntimeError("fixture failed to release inference")
        release.clear()
        return _predict(obs)

    before = s.trace[-1]["arms_rad"]
    accepted = robot.counts["admitted"]
    with PolicyWorker(predict) as worker:
        require(worker.offer(s.obs), "initial prediction rejected")
        require(started.get(timeout=10) == s.obs.ticket, "worker did not start")
        for delay in _LATENCIES:
            for _ in range(delay//20):
                require(worker.offer(s.tick("async")), "worker dropped a new observation")
            # Once the next prediction starts, the previous completion is
            # guaranteed to be ready. No polling race with wall-clock time.
            release.set()
            require(started.get(timeout=10) == s.obs.ticket, "worker accumulated old images")
            require(worker.drain(robot) and not worker.drain(robot), "async handoff failed")
        s.tick("async")
        require(robot.counts["admitted"] == accepted+len(_LATENCIES),
                "async result not admitted exactly once")
        # Exercise all three in-flight states at handoff: queued inference,
        # completed mail and a partly dispatched chunk. Keep MCU commitments.
        stale = _predict(s.obs)
        require(robot.post_action(stale), "could not enqueue stale-mail fixture")
        retired = robot._executor.last_sequence
        discarded = robot.remaining
        require(discarded and robot._lab.read().queued, "no outstanding trajectory at handoff")
        s.switch()
        require(worker.offer(s.obs), "replacement observation refused")
        release.set()
        require(started.get(timeout=10) == s.obs.ticket, "new policy not entered")
        require(not worker.drain(robot) and not robot.post_action(stale), "old action re-entered")
        release.set()
    held = s.obs.anchor
    # Leave a tick without a new producer. An old queued prediction cannot
    # fill this slot and increment the wrist, even if the new policy is late.
    require(s.tick("switch").anchor == held, "revoked command escaped handoff")
    require(robot.counts["admitted"] == accepted+len(_LATENCIES), "revoked result admitted")
    require(not any(e["event"] == "send" and e["sequence"] <= retired and
                    e["ms"] >= s.obs.now_ms-20 for e in robot._executor.events),
            "unsent suffix dispatched after switch")
    shift = np.subtract(s.trace[-1]["arms_rad"], before)
    require(shift[2] > .008 and shift[3] < -.008, f"no async roll response {shift}")
    return [dict(name="async", inference_ms=list(_LATENCIES), admitted=len(_LATENCIES),
                 elbow_roll_rad=shift[2:].tolist()),
            dict(name="handoff", revoked_points=discarded, stale_worker=False, stale_mail=False)]


def _reject(s):
    robot = s.robot
    plan = s.submit(s.obs.action("left_arm", [[s.obs.anchor[0]+.002*i, *s.obs.anchor[1:7]]
                                             for i in range(1, 10)]))
    s.tick("reject")
    snapshot = robot.remaining, robot._executor.last_sequence
    bad = list(s.obs.anchor[:7])
    bad[0] += .45
    try:
        s.submit(s.obs.action("left_arm", [s.obs.anchor[:7], bad]))
    except ValueError as error:
        require("discontinuous target" in str(error), str(error))
    else:
        raise RuntimeError("accepted a discontinuous chunk")
    require(snapshot == (robot.remaining, robot._executor.last_sequence), "old plan lost on rejection")
    stale = s.obs.action("right_arm", [s.obs.anchor[7:14]], ttl_ms=120)
    for idx in (1, 2):
        require(s.tick("reject").anchor == plan[idx].target, "rejection changed the safe plan")
    rejected = robot.counts["rejected"]
    require(robot.post_action(stale), "expired mail not staged for owner check")
    require(s.tick("reject").anchor == plan[3].target and robot.counts["rejected"] == rejected+1,
            "late prediction replaced a valid point")
    s.switch()
    deadline = s.obs.ticket.observed_ms+180
    s.submit(s.obs.action("base_velocity", [[.009, 0., 0.]]*4, ttl_ms=180))
    for _ in range(16):
        if not robot.is_running():
            break
        s.obs = robot.step()
        if s.obs is not None:
            s.observe()
    require(not robot.is_running() and robot.reason == "policy_timeout" and robot.now_ms < deadline,
            "silent producer did not stop before expiry")
    stopped = None
    for i in range(1, 51):
        robot.poll_stop()
        if robot.state == "STOPPED":
            stopped = stopped or 20*i
        elif stopped is not None:
            raise RuntimeError("stop proof revoked")
    require(stopped and not robot.remaining and not robot._lab.read().queued
            and not robot._lab.first_failure(), "unsafe stop or controller fault")
    return [dict(name="reject", rejected=2, previous_plan_preserved=True),
            dict(name="silence", reason=robot.reason, stop_ms=stopped)]


def _audit(events, trace):
    """Reconstruct all transmitted ticks, including holds, from an independent log."""
    lease, sent, received = {}, {}, []
    last_switch = -1
    arm_ms = None
    for e in events:
        if e["event"] == "arm":
            arm_ms = e["ms"]
        elif e["event"] == "discard":
            last_switch = max(lease, default=-1)
        elif e["event"] == "admit":
            lease[e["sequence"]] = e["valid_until_ms"]
        elif e["event"] == "send":
            at = e["at"]
            require(e["sequence"] > last_switch and at+20 < lease[e["sequence"]],
                    "revoked or expired point transmitted")
            # The send event is stamped after the ACK, up to 10 ms after
            # the start of the dispatch slot. Receipts use the MCU clock.
            require(arm_ms is not None and at == arm_ms+40+20*len(sent)
                    and 30 <= at-e["ms"] <= 40, "duplicated or mistimed send")
            sent[at] = e["target"]
        elif e["event"] == "feedback" and e["applied"]:
            received.append(e["applied"])
    require(sent and received == list(sent), "late, extra or missing application")
    for entry in trace:
        if entry["applied_ms"]:
            require(sent[entry["applied_ms"]] == entry["applied"], "command echo mismatch")
    return len(received)


def verify_policy(scene, *, library=None):
    """Verify the declared synthetic policy envelope against a prepared parity scene."""
    from .step6_guard import free_space_guard

    trials, trace, receipts = [], {}, {}
    for mode in ("typical", "stress"):
        guard = free_space_guard(scene)
        with create_simulator("mujoco", scene=scene, library=library, controller="parity",
                              sensors=True, required_sensors=_AGES, timeout_ms=_TIMEOUT,
                              measured_guard=guard, realism=Realism.preset(mode, _SEED)) as robot:
            s = _Session(robot)
            rows = _cycle(s, OfflineIK().profile) + _async(s) + _reject(s)
            receipts[mode] = _audit(robot._executor.events, s.trace)
            require(not robot._lab.plant.contacts - {("bench", "payload")}, "unexpected contact")
            trials.extend(dict(row, level=mode, expected=True) for row in rows)
            trace[mode] = s.trace
    return dict(passed=len(trials), trials=trials, trace=trace, receipts=receipts, seed=_SEED,
                model_weights=False, hardware_connected=False, preflight="measured + lidar")
