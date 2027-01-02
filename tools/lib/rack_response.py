"""Offline ParaFlex endpoint response, scored independently at 1 ms and 20 ms.

Run from the hardware-runtime simulation environment with
python3 -m tools.lib.rack_response --scene output/upgrade/scene.xml --workers 4.
The reference sequence is deterministic and never follows the controller's
admitted target. Changing the controller cannot silently change the test input.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import partial
import hashlib
import json
import math
from pathlib import Path
from statistics import mean
import xml.etree.ElementTree as ET

import so101_arm_bridge.policy_planning as planning

from so101_arm_bridge.wire import ProtocolError
from .realism import Realism
from .sim_runtime import PARITY_LIBRARY, create_simulator
from .whole_body_validation import require

# (left endpoint in mm, duration in 20 ms frames); right is mirrored about 25.
# During reversal the first leg is intentionally interrupted after 400 ms.
SCENARIOS = {
    "step": ((8, 105), (42, 155)),
    "ramp": ((8, 105), (42, 155)),
    "small": ((23, 60), (27, 60), (25, 60)),
    "reverse": ((8, 20), (42, 140)),
}
SIDES = ("left", "right")
LIMIT_STROKES = ((0, 145), (50, 220))
BAND_MM = .2
DWELL_MS = 200


def _record_substeps(lab):
    """Chain, never replace, the register sampler on each physical integration."""
    plant, bus = lab.plant, lab.motor_bus
    require(math.isclose(plant.model.opt.timestep, .001), "requires a 1 ms model")
    pairs = [(plant.data.joint(side + "_jaw_a").qpos,
              plant.data.joint(side + "_jaw_b").qpos) for side in SIDES]
    samples = []
    prepare = bus.prepare

    def instrument(plan, active):
        prepare(plan, active)
        original = active.capture_registers

        def capture(substep):
            original(substep)
            samples.append(tuple(float((a[0] + b[0]) * 1000) for a, b in pairs))

        active.capture_registers = capture

    bus.prepare = instrument
    return samples


def _score(samples, target, start, period):
    """First entry and sustained settling relative to start of this request."""
    direction = 1 if target > start else -1
    error = [(v - target) * direction for v in samples]
    require(all(map(math.isfinite, error)), "non-finite rack position")
    peak = max(error)
    outside = [i for i, v in enumerate(error) if abs(v) > BAND_MM]
    last = outside[-1] if outside else -1
    settled = (len(error) - last - 1) * period >= DWELL_MS
    return dict(overshoot_mm=round(max(0., peak), 5),
                peak_ms=(error.index(peak) + 1) * period if peak > 0 else None,
                first_entry_ms=next(((i+1)*period for i, v in enumerate(error)
                                     if abs(v) <= BAND_MM), None),
                settled_ms=(last + 2) * period if settled else None,
                final_mm=round(samples[-1], 5),
                opposite_excursion_mm=round(max(0., max(-direction*(v-start) for v in samples)), 5))


def rack_response_trial(scene, profile, scenario, *, seed=24, library=None):
    """Mirror fixed references on both hands. Ground truth is never a control input."""
    segments = LIMIT_STROKES if scenario == "limits" else SCENARIOS[scenario]
    case = dict(profile=profile, seed=seed, scenario=scenario, segments=[])
    with create_simulator("mujoco", scene=scene, realism=Realism.preset(profile, seed),
                          controller="parity", library=library) as robot:
        robot.initialize()
        obs = robot.arm()
        lab = robot._lab
        truth = _record_substeps(lab)
        previous = 25
        start_ms = lab.now
        lag = 0.
        try:
            for leg, (endpoint, ticks) in enumerate(segments):
                start = len(truth)
                initial = truth[-1] if truth else (25., 25.)
                measured = []
                for k in range(ticks):
                    request = endpoint
                    if scenario == "ramp":
                        request = previous + max(-k-1, min(k+1, endpoint-previous))
                    robot.submit_action(obs.action("gripper", [(request/1000, (50-request)/1000)]))
                    obs = robot.step()
                    if obs is None:
                        raise ProtocolError(robot.reason or "missing observation")
                    measured.append(tuple(1000 * obs.measured[i] for i in (6, 13)))
                    lag = max(lag, *(1000*abs(obs.measured[i] - obs.applied[i]) for i in (6, 13)))
                require(len(truth) - start == ticks * 20 == lab.now-start_ms-start,
                        "missing rack integration samples")
                for i, side in enumerate(SIDES):
                    target = (endpoint, 50-endpoint)[i]
                    case["segments"].append(dict(
                        side=side, leg=leg, target_mm=target, duration_ms=ticks*20,
                        interrupted=scenario == "reverse" and leg == 0,
                        rack=_score([v[i] for v in truth[start:]], target, initial[i], 1),
                        sts=_score([v[i] for v in measured], target, initial[i], 20)))
                previous = endpoint
            robot.stop("rack_test_complete")
            for poll in range(1, 51):
                robot.poll_stop()
                if robot.state == "STOPPED":
                    case["stop_confirmation_ms"] = poll * 20
                    break
        except ProtocolError as exc:
            case["error"] = str(exc)
            if robot.is_running():
                robot.stop("rack_test_failure")
        case.update(state=robot.state, reason=robot.reason, first_failure=lab.first_failure(),
                    peak_lag_mm=round(lag, 5), elapsed_ms=lab.now-start_ms)
    return case


def _job(job, *, scene, library):
    return rack_response_trial(scene, job[0], job[1], seed=job[2], library=library)


def rack_response_trials(scene, *, seeds=(24,), library=None, pool=None):
    """Run all four fixed inputs. An optional existing executor can distribute cases."""
    jobs = [(mode, name, seed) for mode in ("ideal", "typical", "stress")
            for name in SCENARIOS for seed in (seeds[:1] if mode == "ideal" else seeds)]
    execute = partial(_job, scene=scene, library=library)
    return list(map(execute, jobs) if pool is None else pool.map(execute, jobs))


def summarize_response(trials):
    """Score both directions. Interrupted legs are not requested to settle."""
    legs = [s for t in trials for s in t["segments"] if not s["interrupted"]]
    failures = [t for t in trials if t["state"] != "STOPPED" or t["first_failure"] or t.get("error")]
    entries = [s["rack"]["first_entry_ms"] for s in legs if s["rack"]["first_entry_ms"] is not None]
    settled = [s["rack"]["settled_ms"] for s in legs if s["rack"]["settled_ms"] is not None]
    return dict(trial_count=len(trials), failures=len(failures), complete_legs=len(legs),
                never_entered=len(legs)-len(entries),
                mean_first_entry_ms=round(mean(entries), 2) if entries else None,
                unsettled=len(legs)-len(settled),
                mean_settled_ms=round(mean(settled), 2) if settled else None,
                max_settled_ms=max(settled, default=None),
                mean_overshoot_mm=round(mean(s["rack"]["overshoot_mm"] for s in legs), 5)
                if legs else None,
                max_overshoot_mm=max((s["rack"]["overshoot_mm"] for s in legs), default=None),
                max_sts_overshoot_mm=max((s["sts"]["overshoot_mm"] for s in legs), default=None),
                max_opposite_excursion_mm=max((s["rack"]["opposite_excursion_mm"]
                                                for s in legs), default=None))


def verify_response(trials):
    """Gate on actual rack displacement, including peaks between STS samples."""
    result = summarize_response(trials)
    require(trials and not result["failures"], "rack motion failed or STOP not confirmed")
    require(result["complete_legs"] and not result["unsettled"],
            f"rack failed to stay within ±{BAND_MM} mm for {DWELL_MS} ms")
    require(result["max_overshoot_mm"] <= BAND_MM,
            f"rack overshoot {result['max_overshoot_mm']} mm exceeds {BAND_MM} mm")
    return dict(result, band_mm=BAND_MM, dwell_ms=DWELL_MS, trials=trials)


def _hash_files(paths):
    digest = hashlib.sha256()
    for path in paths:
        digest.update(path.name.encode("utf8") + b"\0")
        digest.update(hashlib.sha256(path.read_bytes()).digest())
    return digest.hexdigest()


def _fixture(scene, library):
    import mujoco
    files = sorted({scene.parent / e.get("file") for e in ET.parse(scene).iter() if e.get("file")})
    return dict(geometry_sha256=_hash_files([scene, *files]),
                mcu_sha256=hashlib.sha256((library or PARITY_LIBRARY).read_bytes()).hexdigest(),
                mujoco=mujoco.__version__, rack_sample_ms=1, sts_receipt_ms=20,
                band_mm=BAND_MM, dwell_ms=DWELL_MS, scenarios=SCENARIOS)


def _groups(trials):
    return dict(all=summarize_response(trials),
                **{name: summarize_response([t for t in trials if t["scenario"] == name])
                   for name in SCENARIOS})


def _pair(previous, result):
    def inputs(rows):
        return [(r["scenario"], r["profile"], r["seed"]) for r in rows]

    # JSON converts the tuples in the reference sequence to lists.
    require(previous["fixture"] == json.loads(json.dumps(result["fixture"])) and
            inputs(previous["trials"]) == inputs(result["trials"]),
            "changed fixture/controller, scenario, profile or seeds")
    return dict(before_host_sha256=previous["host_sha256"],
                before=_groups(previous["trials"]), after=_groups(result["trials"]))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--scene", type=Path, required=True)
    cli.add_argument("--library", type=Path)
    cli.add_argument("--seeds", type=int, nargs="+", default=[24])
    cli.add_argument("--workers", type=int, default=1)
    cli.add_argument("--baseline", type=Path)
    args = cli.parse_args()
    if len(set(args.seeds)) != len(args.seeds):
        cli.error("seeds must be distinct")
    host_sha = _hash_files(sorted(Path(planning.__file__).parent.glob("*.py")))
    fixture = _fixture(args.scene, args.library)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        trials = rack_response_trials(args.scene, seeds=args.seeds, library=args.library, pool=pool)
    result = dict(simulation_only=True, fixture=fixture, host_sha256=host_sha,
                  **summarize_response(trials), trials=trials)
    if args.baseline:
        result["comparison"] = _pair(json.loads(args.baseline.read_text()), result)
    print(json.dumps(result, allow_nan=False, indent=2))
    verify_response(trials)


if __name__ == "__main__":
    main()
