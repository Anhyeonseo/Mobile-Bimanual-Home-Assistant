"""Diagnose the nine exceptional post-carry runs from the original grasp bench.

Uses the original host C path and scripted trials. A scoped probe in each worker
observes the *actual* C state every tick and compares matched runs with only the
robot/block collision removed after the carry. No threshold or recovery edits.
"""
from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.whole_body_sil import FULL, TICK_MS, WholeBodyLab
from . import grasp_bench, physics_runtime
from .physics_runtime import pairs
from .physics_scene import PROFILE
from .upgrade_trials import prepare_upgrade
from .whole_body_validation import require

# Historical host observation time, in ms, and stop bit 200 ms later.
# These are regression references, not labels supplied to the controller.
_REFERENCE = {
    44: (6920, False), 51: (None, False), 72: (6880, False), 73: (7900, False),
    101: (6860, False), 102: (6860, False), 107: (None, False),
    128: (6860, False), 130: (6860, True),
}


def _isolate_payload(model):
    """Use an unused collision bit for the payload, preserving its table contact."""
    bit = 32
    require(not any((model.geom_contype | model.geom_conaffinity) & bit), "collision bit in use")
    obj, bench = model.geom("payload"), model.geom("bench")
    obj.contype[0] = obj.conaffinity[0] = bit
    model.body_contype[obj.bodyid[0]] = model.body_conaffinity[obj.bodyid[0]] = bit
    bench.conaffinity[0] |= bit
    model.body_conaffinity[bench.bodyid[0]] |= bit


def _stop_summary(samples, names):
    """A single confirmation can be withdrawn by the next encoder change."""
    flags = [s.stop_confirmed for s in samples]
    j = 200 // TICK_MS
    require(len(samples) == 1+1000//TICK_MS and samples[0].state in ("FAULT", "STOP_LATCHED") and all(
        s.now == samples[0].now + i*TICK_MS and s.present == FULL and s.age == 0
        and s.state == samples[0].state and not s.queued for i, s in enumerate(samples)),
        "post-stop latch, feedback or cadence changed")
    # The C guard requires two unchanged transitions AND zero wheel speed.
    at_200 = [s.measured for s in samples[j-2:j+1]]
    blockers = {}
    for i, name in enumerate(names):
        values = [v[i] for v in at_200]
        if len(set(values)) > 1 or (14 <= i < 17 and any(values)):
            blockers[name] = values
    require(flags[j] == (not blockers), "stop bit differs from the observed quiet window")
    lift0 = samples[0].measured[17]
    return dict(state=samples[0].state, reference_ms=samples[0].now, confirmed_200ms=flags[j],
                confirmed_continuously_200_to_1000ms=all(flags[j:]),
                confirmed_1000ms=flags[-1], blockers_190_195_200ms=blockers,
                first_confirmation_ms=next((i*TICK_MS for i,f in enumerate(flags) if f), None),
                revocations=sum(a and not b for a,b in zip(flags,flags[1:])),
                lift_drift_um_at_1000ms=samples[-1].measured[17]-lift0)


class _ProbeLab(WholeBodyLab):
    def __init__(self, *args, isolated=False, **kwargs):
        self.failure = self.contact_ms = None
        self.isolated = isolated
        self.drive = []
        self.stop_records = []
        super().__init__(*args, **kwargs)

    def stop(self):
        # Align with the original host observation, including any 5–15 ms
        # between a C fault and the host's next check of the returned state.
        status = super().stop()
        self.stop_records = [status]
        return status

    def batch(self, points, deadline):
        if self.now == grasp_bench.END_MS and self.isolated:
            _isolate_payload(self.plant.model)
        # This bench submits one target every 20 ms. Reconstruct the C target
        # before encoder rounding, using truncation toward zero as in wb_tick.
        require(len(points)==1 and points[0][0]==self.now+20, "unexpected bench cadence")
        target = self.plant.to_wire(points[0][1])
        self.previous = getattr(self, "target", tuple(self.plant.values))
        self.target, self.submitted_ms = target, self.now
        return super().batch(points, deadline)

    def feedback(self, mask=FULL):
        super().feedback(mask)
        if self.stop_records:
            require(not any(self.plant.last_speeds), "drive command after stop")
            self.stop_records.append(self.read())
            return
        if self.now <= grasp_bench.END_MS or self.failure is not None:
            return
        status = self.read()  # GET_STATE does not refresh the command watchdog.
        contacts = sorted(other if first=="payload" else first
                          for first,other in pairs(self.plant.model,self.plant.data)
                          if "payload" in (first,other))
        if self.isolated:
            require(contacts == ["bench"], "counterfactual must preserve payload support")
        if any(name != "bench" for name in contacts) and self.contact_ms is None:
            self.contact_ms = self.now
        elapsed = self.now-self.submitted_ms
        errors = [v - (a + int((b-a)*elapsed/20)) for v,a,b in
                  zip(status.measured,self.previous,self.target,strict=True)]
        self.drive.append(errors[14:17])
        if status.fault != "TRACKING":
            return
        # Guard thresholds here describe the existing C controller. The actual
        # transition is detected solely via its returned status.
        if abs(errors[6]) > 120000:
            axis, limit, unit = 6, 120000, "virtual_gripper_units"
        else:
            require(len(self.drive)>=4 and all(abs(row[2])>30 for row in self.drive[-4:]),
                    f"unexpected tracking cause at {self.now} ms")
            axis, limit, unit = 16, 30, "wheel_rate_raw"
        self.failure = dict(mcu_ms=self.now, axis=self.profile.axes[axis].name, unit=unit,
                            measured=status.measured[axis], target=status.measured[axis]-errors[axis],
                            measured_minus_target=errors[axis], absolute_guard=limit,
                            gap_error_mm=errors[6]/20000 if axis==6 else None,
                            wheel_errors_last_four_ticks=self.drive[-4:], payload_contacts=contacts)


def _trial(args):
    index, condition, scene, library, isolated = args
    probe = None

    def instrument(*args, **kwargs):
        nonlocal probe
        probe = _ProbeLab(*args, isolated=isolated, **kwargs)
        return probe

    # Only the worker-local lab constructor is intercepted. Original plant,
    # controller, collision settings through the carry and commands stay intact.
    with patch.object(physics_runtime, "WholeBodyLab", instrument):
        _, truth, post = grasp_bench.simulate(condition, scene, library)
    require(grasp_bench.label(truth)["state"]=="lost", "unexpected carry outcome")
    require(post["tracking_fault_ms"] is None if isolated else
            (post["tracking_fault_ms"],post["stop_confirmed"]) == _REFERENCE[index],
            f"postflight reference changed for trial {index}")
    end = post["tracking_fault_ms"] or 9600
    require(probe.now == end+200, "unexpected postflight time")
    require((probe.failure is None) == (post["tracking_fault_ms"] is None), "fault trace mismatch")
    probe.advance(800)
    stop = _stop_summary(probe.stop_records, [a.name for a in probe.profile.axes])
    require(stop["confirmed_200ms"] == post["stop_confirmed"], "stop bit mismatch")
    return dict(trial=index, first_robot_payload_contact_ms=probe.contact_ms,
                host_fault_ms=post["tracking_fault_ms"], fault=probe.failure, stop=stop)


def run(library, folder):
    """Replay historical exceptions and nine matched counterfactuals offline."""
    profile = load_profile(PROFILE)
    require(not profile.motion_enabled, "SIL profile required")
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    conditions = list(grasp_bench.plan())
    with TemporaryDirectory(dir=folder) as tmp:
        scene = Path(tmp)/"scene.xml"
        prepare_upgrade(profile, scene.parent)
        jobs = [(i,conditions[i],scene,Path(library),isolated)
                for isolated in (False,True) for i in _REFERENCE]
        with ProcessPoolExecutor(max_workers=min(6,os.cpu_count() or 1)) as pool:
            results = list(pool.map(_trial,jobs))
    baseline, control = results[:len(_REFERENCE)], results[len(_REFERENCE):]
    require(all(r["first_robot_payload_contact_ms"] is None and r["fault"] is None and
                r["stop"]["confirmed_continuously_200_to_1000ms"] for r in control),
            "counterfactual did not eliminate the contact-dependent exception")
    require(all(r["first_robot_payload_contact_ms"] is not None for r in baseline),
            "expected robot/payload re-contact after loss")
    return dict(host_c_simulation_only=True, physical_stop_verified=False,
                observed_tick_ms=TICK_MS, drive_zero_and_queue_empty_after_host_stop=True,
                post_carry_intervention_ms=grasp_bench.END_MS, trials=len(baseline),
                tracking_faults=sum(r["fault"] is not None for r in baseline),
                unconfirmed_at_200ms=sum(not r["stop"]["confirmed_200ms"] for r in baseline),
                sustained_200_to_1000ms=sum(r["stop"]["confirmed_continuously_200_to_1000ms"] for r in baseline),
                observed=baseline, robot_payload_contact_disabled=control)


def _repeat_registers(args):
    """Repeat the same commands on the packet path, including real collisions."""
    from .feedback_physics import PhysicsBus
    index, condition, scene, library = args
    lab = None

    def instrument(*args, **kwargs):
        nonlocal lab
        lab = WholeBodyLab(*args,motor_bus=PhysicsBus(),**kwargs)
        return lab

    with patch.object(physics_runtime, "WholeBodyLab", instrument):
        _, truth, post = grasp_bench.simulate(condition, scene, library)
    # A different controller/sampling path can change the physical outcome.
    # Report it as observed instead of assuming all previous failures persist.
    stop = []
    for i in range(41):
        if i:
            lab.advance(20)
        state = lab.snapshot().status
        require(not state.queued and not any(lab.plant.last_speeds) and
                state.state in ("STOP_LATCHED","FAULT"), "register stop released")
        stop.append(state.stop_confirmed)
    return dict(trial=index,carry=grasp_bench.label(truth)["state"],
                tracking_fault_ms=post["tracking_fault_ms"],fault=state.fault,
                confirmed_200ms=stop[0],confirmed_continuously_200_to_1000ms=all(stop),
                confirmed_1000ms=stop[-1],revocations=sum(a and not b for a,b in zip(stop,stop[1:])))


def repeat_registers(library, scene):
    conditions = list(grasp_bench.plan())
    jobs = [(i,conditions[i],scene,Path(library)) for i in _REFERENCE]
    with ProcessPoolExecutor(max_workers=min(6,os.cpu_count() or 1)) as pool:
        results = list(pool.map(_repeat_registers,jobs))
    return dict(trials=len(results),observed=results,
                tracking_faults=sum(r["fault"]=="TRACKING" for r in results),
                unconfirmed_at_200ms=sum(not r["confirmed_200ms"] for r in results),
                sustained_200_to_1000ms=sum(r["confirmed_continuously_200_to_1000ms"] for r in results))
