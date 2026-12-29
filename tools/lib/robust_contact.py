"""Reproducible contact sensitivity checks on a free payload, offline only.

All contact options are chosen at model creation. They never depend on a
controller state, observed motion, collision pair or forthcoming time of slip.
"""
from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET


def contact_scene(scene, dest, *, impratio=1000., noslip_iterations=0):
    """Copy a fixture with different numerical regularization of friction.

    MuJoCo's elliptic cone lets tangential constraints be much less compliant
    than the normal constraint. This controls numerical creep without changing
    friction coefficients or modifying the force budget at any surface.
    The optional second-stage solver is an *independent* sensitivity check.
    """
    scene, dest = Path(scene), Path(dest)
    if scene.resolve() == dest.resolve() or scene.resolve().parent != dest.resolve().parent:
        raise ValueError("use a different sibling scene to preserve relative assets")
    if type(impratio) not in (float, int) or not math.isfinite(impratio) or impratio <= 0:
        raise ValueError("impratio must be finite and positive")
    if type(noslip_iterations) is not int or noslip_iterations < 0:
        raise ValueError("noslip_iterations must be a nonnegative integer")
    tree = ET.parse(scene)
    opt = tree.find("option")
    if opt is None or opt.get("cone") != "elliptic":
        raise ValueError("explicit elliptic contact cone required")
    opt.set("impratio", str(impratio))
    opt.set("noslip_iterations", str(noslip_iterations))
    if noslip_iterations:
        opt.set("noslip_tolerance", "1e-10")
    tree.write(dest, encoding="utf-8", xml_declaration=True)
    return dest


def _fork(plant):
    """Independent physics copy. No finer clock is passed to the STS scheduler."""
    from copy import copy
    import mujoco as mj
    import numpy as np

    m, d = plant.model, plant.data
    sub = copy(m)
    sub.opt.timestep = .5 * m.opt.timestep
    data = mj.MjData(sub)
    spec = mj.mjtState.mjSTATE_INTEGRATION
    state = np.empty(mj.mj_stateSize(m, spec))
    mj.mj_getState(m, d, state, spec)
    mj.mj_setState(sub, data, state, spec)
    return sub, data


def contact_trial(scene, *, slip=False, horizon_ms=60_000, realism=None, refine=False):
    """Observe a continuous hold or induced failure, keeping failures visible.

    For a timestep study, fork the state after 1.5 s of STOP, replay the held
    actuator input at half the numerical timestep and compare physical output.
    The second copy is scoring only. It cannot provide a stop acknowledgement.
    """
    import mujoco as mj
    import numpy as np
    from .parity_grasp_trials import grasp_trial
    from .step4_stop import StopProbe
    from .upgrade_trials import contact_loads
    from .whole_body_validation import require

    if type(horizon_ms) is not int or horizon_ms <= 1500 or horizon_ms % 20:
        raise ValueError("horizon_ms must be a multiple of 20 ms above 1500")
    if type(refine) is not bool:
        raise ValueError("expected a boolean timestep refinement flag")

    class Probe(StopProbe):
        def __init__(self):
            super().__init__(None)
            self.horizon_ms = horizon_ms
            self.trace = []
            self.first_table = self.first_gap = None
            self.min_rise = math.inf
            self.min_normal = math.inf
            self.refined = self.fine_gap = None
            self.max_error = 0.
            self.lift0 = self.arm0 = None
            self.max_arm = self.max_lift = 0.

        def before_poll(self, plant, age):
            if age == 0:
                self.setup = dict(impratio=float(plant.model.opt.impratio),
                                  noslip_iterations=int(plant.model.opt.noslip_iterations),
                                  timestep_ms=1000 * float(plant.model.opt.timestep))
            if age == 1500:
                self.static_targets = plant.data.ctrl.copy()
                self.lift0 = float(plant.data.joint("lift").qpos[0])
                self.arm0 = np.array([plant.data.joint(k).qpos[0] for k in plant.arms.values()])
                if refine:
                    self.refined = _fork(plant)

        def observe(self, robot, snap, row, sample):
            super().observe(robot, snap, row, sample)
            dt = row["after_stop_ms"]
            plant = robot._lab.plant
            d = plant.data
            if not sample["suspended"] and self.first_gap is None:
                self.first_gap = dt
            if sample["on_table"] and self.first_table is None:
                self.first_table = dt
            self.min_rise = min(self.min_rise, sample["rise_mm"])
            self.min_normal = min(self.min_normal, *sample["finger_normal_n"])
            lift = float(d.joint("lift").qpos[0])
            fine_error = None
            if self.arm0 is not None:
                require(np.array_equal(d.ctrl, self.static_targets), "actuator command changed during STOP hold")
                arm = np.array([d.joint(k).qpos[0] for k in plant.arms.values()])
                self.max_arm = max(self.max_arm, float(np.max(np.abs(arm - self.arm0))))
                self.max_lift = max(self.max_lift, abs(lift - self.lift0))
            if self.refined is not None:
                m, fine = self.refined
                mj.mj_step(m, fine, nstep=round(.020 / m.opt.timestep))
                require(abs(fine.time - d.time) < 1e-7 and not any(w.number for w in fine.warning)
                        and np.isfinite(fine.qpos).all(), "divergent refined hold simulation")
                fine_error = 1000 * float(fine.body("block").xpos[2] - d.body("block").xpos[2])
                self.max_error = max(self.max_error, abs(fine_error))
                loads, table = contact_loads(m, fine)
                if self.fine_gap is None and (table or min(loads) <= .001 or sample["rise_mm"] + fine_error <= 0):
                    self.fine_gap = dt
            if dt in (20, 200, 500, 1500, self.first_gap, self.first_table, horizon_ms) or dt % 1000 == 0:
                self.trace.append(dict(ms=dt, state=robot.state, **sample, lift_mm=round(1000*lift, 6),
                                       finer_z_delta_mm=None if fine_error is None else round(fine_error, 6)))

    probe = Probe()
    out = grasp_trial(scene, slip, realism=realism, stop_probe=probe)
    require(not out["error"] and out["controller_fault"] == "OK" and out["cancellation_ack"]
            and probe.polls * 20 == horizon_ms, "incomplete contact trial")
    return dict(**probe.setup, slip=slip, mass_g=out["mass_g"], polls=probe.polls, horizon_ms=horizon_ms,
                at_stop=out["at_stop"], stop_ms=out["stop_requested_ms"], source=out["stop_reason"],
                observer_at_stop=out["observer_at_stop"], observer_after_stop=out["observer_after_stop"],
                injection_ms=out["injection_ms"], before_injection=out["before_injection"],
                table_after_injection_ms=out["first_table_contact_after_injection_ms"],
                alert_ms=out["alert_received_ms"], first_gap_after_stop_ms=probe.first_gap,
                first_table_after_stop_ms=probe.first_table, min_rise_mm=probe.min_rise,
                min_fin_n=probe.min_normal, max_xy_mm=round(probe.max_xy, 6),
                max_lift_drift_after_1500ms_mm=round(1000 * probe.max_lift, 6),
                max_arm_drift_after_1500ms_mrad=round(1000 * probe.max_arm, 6),
                first_confirmed_ms=out["first_host_confirmation_after_stop_ms"],
                final_state=out["final_runtime"], transitions=probe.transitions, samples=probe.trace,
                refinement=None if not refine else dict(start_ms=1500,
                    timestep_ms=probe.setup["timestep_ms"] / 2,
                    first_gap_ms=probe.fine_gap, max_z_delta_mm=round(probe.max_error, 6)))


# A higher tangential impedance and a separate post-processing method probe
# finite-time solver bias. All use the same material, actuators, and controller.
CONTACT_VARIANTS = {"primary": (1000., 0), "stronger": (3000., 0), "postprocess": (10., 4)}


def verify_contacts(rows):
    """Pair every held load with an independent, genuinely slipping control.

    A nominal run must retain the load *and* the drive stop. During induced
    loss we still require an alert and canceled queues. A new movement must
    revoke stop confirmation, which is already checked at each poll. Report
    such revocations explicitly even if the last sample happened to be quiet.
    """
    from .whole_body_validation import require

    rows = list(rows)
    by_key = {(r["impratio"], r["noslip_iterations"], r["slip"]): r for r in rows}
    expected = {(*params, slip) for params in CONTACT_VARIANTS.values() for slip in (False, True)}
    require(set(by_key) == expected and len(rows) == len(expected), "incomplete contact matrix")
    warnings, summary, heights = [], {}, []
    for name, params in CONTACT_VARIANTS.items():
        hold, loss = (by_key[(*params, slip)] for slip in (False, True))
        for row in (hold, loss):
            require(row["polls"] * 20 == row["horizon_ms"] == row["samples"][-1]["ms"]
                    and row["mass_g"] == 40. and row["timestep_ms"] == 1.,
                    "incomplete or changed contact fixture: " + name)
        require(hold["horizon_ms"] >= 30_000 and hold["alert_ms"] is None
                and hold["injection_ms"] is None and hold["at_stop"]["suspended"]
                and hold["observer_after_stop"] != "alert"
                and hold["first_gap_after_stop_ms"] is None and hold["first_table_after_stop_ms"] is None
                and hold["min_fin_n"] > .001 and hold["min_rise_mm"] > 1.,
                "nominal payload retention failed: " + name)
        require(hold["final_state"] == "STOPPED" and hold["first_confirmed_ms"] is not None
                and hold["transitions"][-1]["ms"] <= hold["horizon_ms"] - 1000
                and hold["max_lift_drift_after_1500ms_mm"] < .01 and hold["max_xy_mm"] < .01,
                "nominal hold did not settle: " + name)
        if hold["observer_at_stop"] != "held" or hold["observer_after_stop"] != "held":
            warnings.append(name + "_hold_evidence_inconclusive")
        if hold["first_confirmed_ms"] != hold["transitions"][-1]["ms"]:
            warnings.append(name + "_hold_stop_revoked")
        refined = hold["refinement"]
        if name == "primary" or refined is not None:
            require(refined and refined["first_gap_ms"] is None and refined["start_ms"] == 1500
                    and refined["timestep_ms"] == .5 and refined["max_z_delta_mm"] < 1.,
                    "hold changed under half-step replay: " + name)
        require(loss["horizon_ms"] >= 5000 and loss["before_injection"] and
                loss["before_injection"]["suspended"] and loss["table_after_injection_ms"] is not None
                and loss["table_after_injection_ms"] >= loss["injection_ms"]
                and loss["first_gap_after_stop_ms"] is not None,
                "low-friction control did not lose support: " + name)
        require(loss["alert_ms"] is not None and loss["injection_ms"] <= loss["alert_ms"] == loss["stop_ms"]
                and loss["observer_at_stop"] == loss["observer_after_stop"] == "alert"
                and loss["stop_ms"] - loss["injection_ms"] <= 320,
                "missed or late grip alert: " + name)
        revocations = sum(a["state"] == "STOPPED" and b["state"] != "STOPPED"
                          for a, b in zip(loss["transitions"], loss["transitions"][1:]))
        if revocations:
            warnings.append(name + "_slip_stop_revoked")
        if loss["final_state"] != "STOPPED":
            warnings.append(name + "_slip_stop_unconfirmed")
        heights.append(hold["samples"][-1]["rise_mm"])
        summary[name] = dict(final_rise_mm=heights[-1], min_rise_mm=hold["min_rise_mm"],
                             hold_stable_since_ms=hold["transitions"][-1]["ms"],
                             hold_evidence=hold["observer_after_stop"],
                             slip_last_transition_ms=loss["transitions"][-1]["ms"],
                             alert_delay_ms=loss["alert_ms"] - loss["injection_ms"],
                             table_delay_ms=loss["table_after_injection_ms"] - loss["injection_ms"],
                             slip_stop_revocations=revocations, slip_final_state=loss["final_state"])
    # 1 mm is the original benchmark's threshold for an observable lift.
    require(len({r["horizon_ms"] for r in rows if not r["slip"]}) == 1
            and max(heights) - min(heights) < 1., "nominal solver spread exceeds 1 mm")
    return dict(trials=rows, summary=summary, warnings=warnings,
                final_rise_spread_mm=round(max(heights) - min(heights), 6))
