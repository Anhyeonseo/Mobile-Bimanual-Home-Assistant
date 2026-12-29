"""Counterfactual base-resistance tests on the free 40 g payload.

The friction budget and push are fixture inputs, never policy observations.
A stopped drive and a retained object are independent outcomes.
"""
from __future__ import annotations

import math

from .realism import Realism
from .whole_body_validation import require

# All resistance levels apply for the entire simulation, including approach.
# The last two cases apply the same external load at different STOP ages.
# Keys: resistance per translation axis (N), induce slip, start of push (ms).
CASES = {
    "free": (0., True, None),
    "weak": (.05, True, None),
    "resisted": (.5, True, None),
    "nominal": (.5, False, None),
    "push_at_stop": (.5, True, 0),
    "push_after_rest": (.5, True, 700),
}
PUSH_N = .9


def _forces(plant):
    """Separate contact and friction constraint forces using J transpose."""
    import mujoco as mj
    import numpy as np

    m, d = plant.model, plant.data
    idx = [m.joint(key).dofadr[0] for key in ("base_x", "base_y", "base_heading")]

    def project(mask):
        value = np.empty(m.nv)
        mj.mj_mulJacTVec(m, d, value, np.where(mask, d.efc_force, 0.))
        return value[idx]

    def vector(seq):
        return [round(float(x), 8) for x in seq]

    return dict(contact=vector(project(d.efc_type >= mj.mjtConstraint.mjCNSTR_CONTACT_FRICTIONLESS.value)),
                resistance=vector(project(d.efc_type == mj.mjtConstraint.mjCNSTR_FRICTION_DOF.value)),
                actuator=vector(d.qfrc_actuator[idx]), external=vector(d.qfrc_applied[idx]),
                velocity_m_s_rad_s=vector(d.qvel[idx]))


class StopProbe:
    """Inspect every 20 ms, including loss and reacquisition of confirmation."""

    horizon_ms = 5000

    def __init__(self, push_ms):
        self.push_ms = push_ms
        self.transitions = []
        self.samples = []
        self.last_position = None
        self.max_xy = 0.
        self.max_angle = 0.
        self.last_wheel_motion = None
        self.polls = 0

    def before_poll(self, plant, age):
        if age == self.push_ms:
            # Generalized force persists until the fixture is destroyed.
            plant.data.qfrc_applied[plant.model.joint("base_x").dofadr[0]] += PUSH_N

    def observe(self, robot, snap, row, sample):
        plant = robot._lab.plant
        dt = row["after_stop_ms"]
        self.polls += 1
        require(not any(plant.last_speeds) and not robot.remaining and not snap.status.queued,
                "motion command or queue survived STOP")
        names = [a.name for a in robot._lab.profile.axes]
        moving = [name for name, a in zip(names, snap.axes, strict=True) if a.moving or a.speed]
        positions = [a.position for a in snap.axes]
        changed = [] if self.last_position is None else [
            name for name, p, q in zip(names, positions, self.last_position, strict=True) if p != q]
        self.last_position = positions
        if robot.state == "STOPPED":
            require(snap.status.stop_confirmed and not moving, "host confirmed against motion")
        if any(row["speed_raw"]) or any(row["moving"]):
            self.last_wheel_motion = dt
        if not self.transitions or self.transitions[-1]["state"] != robot.state:
            self.transitions.append(dict(ms=dt, state=robot.state, moving=moving, changed=changed))
        x, y, heading = row["base_delta_mm_mrad"]
        self.max_xy = max(self.max_xy, math.hypot(x, y))
        self.max_angle = max(self.max_angle, abs(heading))
        if dt in (200, 500, 700, 740, 1000, 1500, 3000, self.horizon_ms):
            self.samples.append(dict(**row, **sample, state=robot.state, wrench_n_nm=_forces(plant)))


class HoldProbe(StopProbe):
    """Record post-STOP support without feeding contact truth back to the controller."""

    horizon_ms = 30_000

    def __init__(self, multiplier):
        super().__init__(None)
        self.multiplier = multiplier
        self.initial_ratio = None
        self.first_table = self.first_loss = None
        self.snapshots = []

    def before_poll(self, plant, age):
        if age == 0:
            # Change the solver only AFTER the same grasp and STOP. Keep
            # friction coefficients, commanded hold and all gates unchanged.
            self.initial_ratio = float(plant.model.opt.impratio)
            plant.model.opt.impratio = self.initial_ratio * self.multiplier

    def observe(self, robot, snap, row, sample):
        super().observe(robot, snap, row, sample)
        dt = row["after_stop_ms"]
        first = self.first_table is None and sample["on_table"]
        if first:
            self.first_table = dict(ms=dt, state=robot.state)
        if self.first_loss is None and not sample["suspended"]:
            self.first_loss = dt
        if first or dt in (20, 500, 1500) or dt % 5000 == 0:
            d = robot._lab.plant.data
            rack = sum(float(d.joint("left_jaw_" + side).qpos[0]) for side in "ab")
            self.snapshots.append(dict(ms=dt, state=robot.state, **sample,
                                       lift_mm=round(1000 * float(d.joint("lift").qpos[0]), 5),
                                       rack_mm=round(1000 * rack, 5)))


def hold_trial(scene, resistance, multiplier):
    from .parity_grasp_trials import grasp_trial

    probe = HoldProbe(multiplier)
    data = grasp_trial(scene, False, realism=Realism(base_resistance_n=resistance), stop_probe=probe)
    require(not data["error"] and data["controller_fault"] == "OK" and data["cancellation_ack"]
            and probe.polls * 20 == probe.horizon_ms and data["suspended_through_1500ms"]
            and data["injection_ms"] is None and data["alert_received_ms"] is None,
            "incomplete ordinary-friction hold trial")
    return dict(resistance_n=resistance, initial_impratio=probe.initial_ratio,
                hold_impratio=probe.initial_ratio * multiplier, polls=probe.polls,
                horizon_ms=probe.horizon_ms, at_stop=data["at_stop"], samples=probe.snapshots,
                retained_through_horizon=probe.first_loss is None,
                first_suspension_loss_ms=probe.first_loss, first_table_contact=probe.first_table,
                final_state=data["final_runtime"])


def stop_trial(scene, name):
    from .parity_grasp_trials import grasp_trial

    resistance, slip, push_ms = CASES[name]
    probe = StopProbe(push_ms)
    data = grasp_trial(scene, slip, realism=Realism(base_resistance_n=resistance), stop_probe=probe)
    require(not data["error"] and data["controller_fault"] == "OK" and data["cancellation_ack"]
            and probe.polls * 20 == probe.horizon_ms, f"incomplete STOP observation: {name}")
    if slip:
        require(data["before_injection"]["suspended"] and data["first_table_contact_after_injection_ms"]
                and data["alert_received_ms"] == data["stop_requested_ms"] and
                not data["suspended_through_1500ms"], "expected a real loss and STOP")
    else:
        require(data["suspended_through_1500ms"] and not data["alert_received_ms"],
                "unexpected loss or alarm at nominal friction")
    last = probe.transitions[-1]
    return dict(case=name, resistance_n=resistance, slip=slip, push_ms=push_ms,
                push_n=PUSH_N if push_ms is not None else 0., polls=probe.polls,
                horizon_ms=probe.horizon_ms, stop_requested_ms=data["stop_requested_ms"],
                contact_after_injection_ms=data["first_table_contact_after_injection_ms"],
                alert_ms=data["alert_received_ms"], first_confirmed_ms=data["first_host_confirmation_after_stop_ms"],
                last_confirmed_since_ms=last["ms"] if last["state"] == "STOPPED" else None,
                last_wheel_motion_ms=probe.last_wheel_motion,
                max_translation_mm=round(probe.max_xy, 6), max_yaw_mrad=probe.max_angle,
                final_state=data["final_runtime"], transitions=probe.transitions, samples=probe.samples)


def verify_stops(rows):
    """An expected refusal to confirm is a safety pass, never a physical stop."""
    cases = {row["case"]: row for row in rows}
    require(set(cases) == set(CASES) and len(rows) == len(CASES), "incomplete load matrix")
    for name, row in cases.items():
        require(row["polls"] * 20 == row["horizon_ms"] == StopProbe.horizon_ms,
                "incomplete observation window")
        if name in ("nominal", "resisted"):
            # Confirmed for the last second of a 5 s window. Earlier proof
            # revocations remain explicit; the first STOPPED is insufficient.
            since = row["last_confirmed_since_ms"]
            require(row["final_state"] == "STOPPED" and since is not None and
                    since <= row["horizon_ms"] - 1000 and row["max_translation_mm"] < .01
                    and row["max_yaw_mrad"] < .01, "unsettled resisted base: " + name)
            if name == "nominal":
                require(all(s["suspended"] for s in row["samples"]), "load lost after STOP")
        else:
            require(row["final_state"] == "UNCONFIRMED" and
                    row["last_wheel_motion_ms"] == row["horizon_ms"] and
                    row["max_translation_mm"] > .1, "missed continued drift: " + name)
            if name != "push_after_rest":
                require(row["first_confirmed_ms"] is None, "premature STOPPED: " + name)
            else:
                start = row["push_ms"]
                states = row["transitions"]
                require(len(states) >= 2 and states[-2]["state"] == "STOPPED" and
                        states[-2]["ms"] <= start < states[-1]["ms"] <= start + 60,
                        "failed to revoke a previously confirmed stop")
    # Reproduce the original contact chain, and verify that the resistant
    # fixture still sees the grounded load while opposing it.
    for name in ("free", "resisted"):
        t = next(s for s in cases[name]["samples"] if s["after_stop_ms"] == 1500)
        forces = t["wrench_n_nm"]
        require(t["on_table"] and min(t["finger_normal_n"]) > .001 and
                forces["contact"][0] > .05, "no grounded payload force: " + name)
        opposing = "actuator" if name == "free" else "resistance"
        require(forces[opposing][0] < -.05, "missing opposing force: " + name)
    return cases
