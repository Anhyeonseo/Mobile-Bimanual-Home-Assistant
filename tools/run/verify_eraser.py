#!/usr/bin/env python3
"""Rebuild and score the eight D415-guided eraser transfers without device access."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/p) for p in (".", "build/physics_deps", "build/sil_deps",
                                     "ros2_ws/src/so101_arm_bridge", "ros2_ws/src/home_robot_tasks")]
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = "1"
os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.setdefault("LP_NUM_THREADS", "1")

import cv2
import mujoco as mj
import numpy as np

from tools.lib.d415_near import near_profile
from tools.lib.eraser_bench import MASS_KG, START_M, plan_pick, references, run_trial, score
from tools.lib.eraser_target import field_replay
from tools.lib.tape_archive import load_paths
from tools.run.verify_surface import OUT as SCENE, prepare_scene

OUT = ROOT/"output/eraser"


def cases(n, randomized=False):
    if randomized:
        # Independent placement and sensor seeds, with no rounding to the
        # reference poses or reuse of the fixed corner cases.
        rng = np.random.default_rng(73100+n)
        for i in range(2):
            shift = rng.uniform([-10, -10, -8], [10, 10, 8]).tolist()
            yield "random", "stress", 81000+10*n+i, shift, None
        return
    yield "paired", "typical", n, (0, 0, 0), None
    for idx, shift in enumerate(((10, -10, 8), (-10, 10, -8))):
        yield "shifted", "typical", 2000+10*n+idx, shift, None
    for idx, shift in enumerate(((-10, -10, 8), (10, 10, -8))):
        yield "stress", "stress", 3000+10*n+idx, shift, None
    shift = (10, -10, 8) if n in (33, 35, 38, 40) else (-10, 10, -8)
    yield "stress", "stress", 900+n, shift, None
    if n in (33, 36, 37, 39):
        fault = {33: "missing", 36: "camera_timeout", 37: "lost_depth", 39: "lost_verification"}[n]
        yield "fault", "typical", n, (0, 110, 0) if fault == "missing" else (0, 0, 0), fault


def expected(result):
    fault = result["fault"]
    if fault is None:
        return result["success"]
    if result["success"] or result["unexpected"] or not result["stopped"]:
        return False
    events = result["events_ms"]
    if fault == "lost_verification":
        return ("verify" in events and result["reason"] == "no fresh stationary camera burst"
                and result["issues"] == ["incomplete"])
    reason = {"missing": "expected one visible eraser", "camera_timeout": "no fresh stationary camera burst",
              "lost_depth": "missing wrist depth"}[fault]
    return (result["reason"] == reason and "close" not in events and "straddle" not in events
            and not result["moved_before_close"] and result["max_rise_mm"] < .1)


def run(row, randomized=False):
    cv2.setNumThreads(1)
    plan = plan_pick(row, START_M)
    refs = references(SCENE, plan)
    rows = []
    for group, level, seed, shift, fault in cases(int(plan.name.split("-")[1]), randomized):
        result, traces, _ = run_trial(SCENE, plan, refs, level=level, seed=seed, shift_mm=shift, fault=fault)
        label = f"{group}-{plan.name}-{seed}"
        result.update(score(plan, result, traces), group=group, label=label,
                      target_delta_mm=(plan.transfer*1000).tolist())
        result["expected"] = expected(result)
        np.savez_compressed(OUT/f"{label}.npz", **traces)
        (OUT/f"{label}.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
        print(label, result["reason"], result["final_error_mm"],
              "OK" if result["expected"] else f"FAIL {result['issues']}", flush=True)
        rows.append(result)
    return rows


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=6)
    cli.add_argument("--randomized", action="store_true",
                     help="run the separate 16-case interior placement check and write randomized.json")
    cli.add_argument("--field", type=Path, default=ROOT.parent/"home-assistant/output")
    args = cli.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    sim = prepare_scene()
    jobs = [r for r in load_paths() if r["task"] == "grasp"]
    if [r["name"] for r in jobs] != [f"grasp-{n}" for n in range(33, 41)]:
        raise ValueError("incomplete eraser archive")
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = [r for batch in pool.map(run, jobs, [args.randomized]*len(jobs)) for r in batch]
    field = field_replay(args.field) if args.field.is_dir() else None
    report = dict(calibration_id=sim.cal.record["calibration_id"], mujoco=mj.__version__,
                  mode="stationary high cabinet, D415 near, 50 Hz SIL, 1 ms free object",
                  near_camera=dict(near_profile()[0]), field_target_replay=field, mass_kg=MASS_KG,
                  hardware_connected=False, physical_validation_passed=False, motion_authorized=False,
                  passed=sum(r["expected"] for r in rows), trials=rows)
    file = "randomized.json" if args.randomized else "results.json"
    (OUT/file).write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print("Expected outcomes", report["passed"], "/", len(rows))
    if not all(r["expected"] for r in rows):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
