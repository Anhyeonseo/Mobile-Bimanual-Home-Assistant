#!/usr/bin/env python3
"""Rebuild the offline probe fixture and audit the five archived contact requests."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/"output/surface"
sys.path[:0] = [str(ROOT/p) for p in (".", "build/physics_deps", "build/sil_deps",
                                     "ros2_ws/src/so101_arm_bridge", "ros2_ws/src/home_robot_tasks")]
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = "1"

import mujoco as mj
import numpy as np
from so101_arm_bridge.hardware_profile import load_profile
from tools.lib.finray import Upgrade
from tools.lib.fingertip_calibration import build_fingertips, load_fingertips
from tools.lib.physics_scene import build_scene, PROFILE
from tools.lib.surface_bench import LIBRARY, START_M, approach, contact_task, trial
from tools.lib.tape_archive import load_paths
from tools.lib.tape_grasp import simulate_surface
from tools.lib.tape_replan import replan
from tools.lib.tape_replay import Replay


def prepare_scene():
    subprocess.run(["cmake", "-S", ROOT/"firmware/whole_body_sil", "-B", LIBRARY.parent,
                    "-DWB_PARITY=ON", f"-DCMAKE_C_FLAGS=-DWB_FIXTURE_HEIGHT_UM={round(START_M*1e6)}"],
                   check=True)
    subprocess.run(["cmake", "--build", LIBRARY.parent, "-j4"], check=True)
    build_scene(OUT, load_profile(PROFILE), upgrade=Upgrade())
    model = mj.MjModel.from_xml_path(str(OUT/"scene.xml"))
    cal = load_fingertips()
    if build_fingertips(model) != cal.record:
        raise ValueError("saved calibration and simulated tool do not match")
    return Replay(model, cal)


def prepare():
    sim = prepare_scene()
    plans, skipped = {}, []
    for row in load_paths():
        if not contact_task(row):
            skipped.append(row["name"])
            continue
        trace = replan(row, sim)
        plans[row["name"]] = approach(row, trace)
        np.savez_compressed(OUT/("replan-"+row["name"]+".npz"), **trace)
    if len(plans) != 5 or len(skipped) != 16:
        raise ValueError("unexpected archive selection")
    return plans, skipped, sim.cal.record["calibration_id"]


def cases(plans):
    for i, (name, plan) in enumerate(plans.items()):
        for j, dz in enumerate((-8, -4, 0, 4, 8)):
            for level in ("typical", "stress"):
                yield plan, "height", dict(name=name, dz_mm=dz, level=level, seed=1010+i*10+j)
        for j, gain in enumerate((.7, 1.3)):
            yield plan, "gain", dict(name=name, dz_mm=(-2.5, 6.5)[j], level="typical",
                                      seed=2020+i*10+j, gain=gain)
        for level in ("typical", "stress"):
            yield plan, "zero_error", dict(name=name, dz_mm=3, level=level,
                                            seed=3000+i, zero_sigma_deg=None)
        for j, dz in enumerate((-7.25, 5.75)):
            yield plan, "combined", dict(name=name, dz_mm=dz, level="stress", gain=(.85, 1.15)[j],
                                         seed=4000+i*10+j, zero_sigma_deg=.1)
    for fault in ("no_surface", "drop", "single_axis", "stuck_current", "spike", "loss"):
        yield plans["tape-04"], "fault", dict(name="tape-04", dz_mm=-30 if fault=="no_surface" else 8,
                                              level="typical", seed=3, fault=fault)


def expected(group, row):
    if not row["clean"]:
        return False
    if group == "zero_error":
        return row["success"] or (row["reason"] == "collision_veto" and
                                  row["first_contact_ms"] is None and not row["hold_ms"])
    if group != "fault" or row["fault"] == "spike":
        return row["success"]
    code = dict(no_surface="no_surface", drop="telemetry_timeout", single_axis="inconsistent",
                stuck_current="inconsistent", loss="lost")[row["fault"]]
    if row["fault"] == "loss":
        return row["reason"] == code and 100 <= row["hold_ms"] < 500 and row["released"]
    return (row["reason"] == code and not row["hold_ms"] and
            (row["fault"] == "stuck_current" or row["first_contact_ms"] is None))


def run(case):
    plan, group, spec = case
    row, timeline, force = trial(OUT, plan, **spec)
    row.update(group=group, expected=expected(group, row))
    label = "-".join(str(x) for x in (group, row["name"], row["level"], row["dz_mm"], row["fault"]))
    (OUT/(label+".json")).write_text(json.dumps(dict(result=row, trace=timeline), allow_nan=False))
    np.savez_compressed(OUT/(label+".npz"), normal_n=force)
    print(label, row["reason"], row["stop"], row["peak_n"], "OK" if row["expected"] else "FAIL", flush=True)
    return row


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=6)
    args = cli.parse_args()
    plans, skipped, cal = prepare()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        baseline = list(pool.map(simulate_surface, [OUT]*len(plans),
                                 ["replan-"+name for name in plans], [0]*len(plans)))
        rows = list(pool.map(run, cases(plans)))
    report = dict(calibration_id=cal, mujoco=mj.__version__, hardware_connected=False,
                  physical_validation_passed=False, motion_authorized=False,
                  mode="prealigned left probe, staged SIL lift, 1 ms dynamics, 20 ms TLM1",
                  skipped=skipped, reference=baseline, passed=sum(r["expected"] for r in rows),
                  trials=rows)
    (OUT/"results.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print("Expected outcomes", report["passed"], "/", len(rows))
    if not all(r["expected"] for r in rows):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
