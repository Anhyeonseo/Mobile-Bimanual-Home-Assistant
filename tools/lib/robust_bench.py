"""Cross-check registered depth transfers, motor-only alarms and physical rest."""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import numpy as np

from .bench_vision import StationCamera
from .realism import Realism
from .robust_contact import CONTACT_VARIANTS, contact_scene
from .robust_drive import drive_scene
from .robust_pick import pick_cases, pick_trial
from .step4_stop import StopProbe
from .whole_body_validation import require


def build_station(scene, variant="primary", *, base_n=.5, lift_n=1.):
    """Apply physical assumptions before time zero, never in reaction to a fault."""
    scene = Path(scene)
    ratio, iterations = CONTACT_VARIANTS[variant]
    contact = contact_scene(scene, scene.with_name(f"contact-{variant}.xml"),
                            impratio=ratio, noslip_iterations=iterations)
    return drive_scene(contact, scene.with_name(f"station-{variant}-{base_n}-{lift_n}.xml"),
                       base_n=base_n, lift_n=lift_n)


def matrix():
    """Fixed regression cases plus out-of-grid cases from a separate random stream."""
    cases = pick_cases()
    for index, case in enumerate(cases):
        group = "extra" if case.get("holdout") else ("boundary" if case["boundary"] else "original")
        yield dict(case=case, group=group, seed=210 + index, mode="typical")
    rng = np.random.default_rng(783113)
    for name in ("tucked", "outward", "inward", "left_high", "right_low", "rolled"):
        for _ in range(2):
            xy = rng.uniform([-6., -10.], [8., 10.]).round(3).tolist()
            case = dict(start_pose=name, offset_mm=xy, boundary=True)
            yield dict(case=case, group="random", seed=int(rng.integers(10000, 90000)), mode="typical")
    for i in (0, 9, 18, 27, 28, 35, 36, 37, 38, 39, 40):
        yield dict(case=cases[i], group="stress", seed=210 + i, mode="stress")
    for i in (9, 18):
        yield dict(case=cases[i], group="stress", seed=71, mode="stress")
    for fault in ("blind", "replay", "range"):
        case = dict(cases[9], offset_mm=[0, 21 if fault == "range" else 0])
        yield dict(case=case, group="refusal", seed=24, mode="typical", fault=fault)


def transfer(scene, job, *, archive=None):
    """One measured transfer. Archive independent replay coordinates at 10 Hz."""
    from .upgrade_trials import contact_loads

    mode, seed = job["mode"], job["seed"]
    # The robot is parked at the surveyed datum. Encoder zeros are assumed
    # calibrated, independent of camera mounting error and motor response.
    noise = Realism.preset(mode, seed)
    actuation = replace(noise, base_xy_sigma_m=0., base_yaw_sigma_rad=0., joint_zero_sigma_rad=0.)
    camera = StationCamera(noise, fault=job.get("fault"))
    frames, track = [], []

    def record(robot, tick, phase):
        if tick % 5:
            return
        plant = robot._lab.plant
        d = plant.data
        if archive is not None:
            frames.append(d.qpos.copy())
        loads, table = contact_loads(plant.model, d)
        point = np.r_[d.body("block").xpos, d.site("left_tcp").xpos] * 1000
        track.append([tick * 20, phase, *point.round(3).tolist(),
                      round(min(loads), 4), bool(table)])

    try:
        row = pick_trial(scene, job["case"], camera, on_frame=record, actuation=actuation)
        if archive is not None:
            np.savez_compressed(archive, qpos=frames)
        estimate = row["estimate_mm"]
        error = None if estimate is None else float(np.linalg.norm(np.subtract(estimate, row["offset_mm"])))
        return dict(**row, group=job["group"], seed=seed, mode=mode, fault=job.get("fault"),
                    vision=camera.summary, localization_error_mm=None if error is None else round(error, 4),
                    track=track)
    finally:
        camera.close()


def audit_transfers(rows):
    jobs = list(matrix())
    require(len(rows) == len(jobs), "incomplete transfer matrix")
    for row, job in zip(rows, jobs, strict=True):
        require(all(row[k] == v for k, v in job["case"].items()) and
                all(row.get(k) == job.get(k) for k in ("mode", "seed", "fault", "group")),
                "missing or repeated transfer")
        require(row["state"] == "STOPPED" and row["confirmation_ms"], "unverified terminal state")
        if job.get("fault"):
            require(row["rejected"] and not row["approach_started"] and not row["success"]
                    and np.linalg.norm(row["shift_mm"]) < .1, "invalid observation led to motion")
        else:
            require(row["success"] and not row["issues"] and row["approach_started"]
                    and len(row["vision"]["frames"]) == 3, f"failed transfer {job}: {row['reason']}")
    return {group: sum(r["group"] == group for r in rows) for group in sorted({r["group"] for r in rows})}


def post_stop_loss(scene, injection_ms):
    """A STOP is already latched when friction changes. The guard may only report."""
    from .parity_grasp_trials import grasp_trial

    class Watch(StopProbe):
        horizon_ms = 10000
        alarm = table = None

        def before_poll(self, plant, age):
            if age == injection_ms:
                require(self.transitions[-1]["state"] == "STOPPED", "disturbance before motor rest")
                m = plant.model
                for i in range(m.ngeom):
                    if m.geom_group[i] == 3 and m.geom(i).name.startswith(("left_a_fin_", "left_b_fin_")):
                        m.geom_friction[i, 0] = .045

        def observe(self, robot, snap, row, sample):
            super().observe(robot, snap, row, sample)
            if self.table is None and sample["on_table"]:
                self.table = row["after_stop_ms"]
            if self.alarm is None and robot.payload_evidence == "alert":
                self.alarm = row["after_stop_ms"]
            if self.alarm is not None:
                require(robot.payload_evidence == "alert", "lost payload alarm")

    probe = Watch(None)
    trial = grasp_trial(scene, False, stop_probe=probe)
    require(trial["at_stop"]["suspended"] and not trial["error"] and trial["cancellation_ack"]
            and trial["controller_fault"] == "OK" and probe.polls * 20 == probe.horizon_ms,
            "invalid post-stop challenge")
    if injection_ms is None:
        require(probe.table is None and probe.alarm is None, "false post-stop alarm or loss")
    else:
        require(probe.table is not None and probe.alarm is not None and
                injection_ms < probe.table and injection_ms < probe.alarm <= injection_ms + 320,
                "missing or delayed post-stop loss alarm")
    return dict(injection_ms=injection_ms, table_ms=probe.table, alarm_ms=probe.alarm,
                evidence=trial["observer_after_stop"], final_state=trial["final_runtime"],
                transitions=probe.transitions, polls=probe.polls)
