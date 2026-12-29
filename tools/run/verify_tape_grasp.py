#!/usr/bin/env python3
"""Supplement a completed verify_tape run with unattached payload dynamics."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/"output/tape"
sys.path[:0] = [str(ROOT/p) for p in (".", "build/physics_deps", "build/sil_deps",
                                     "ros2_ws/src/so101_arm_bridge", "ros2_ws/src/home_robot_tasks")]
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = "1"
from tools.lib.tape_grasp import simulate_grasp, simulate_surface
from tools.lib.tape_archive import load_paths
from tools.lib.fingertip_calibration import load_fingertips


def run(spec):
    name, mu = spec
    if "tape-" in name:
        return simulate_surface(OUT, name, mu)
    result = simulate_grasp(OUT, name, friction=mu)
    print(f"{name:18s} μ={mu} retained={result['retained']} end={result['end_rise_mm']:.1f} mm", flush=True)
    return result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=6)
    cli.add_argument("--surface", action="store_true", help="check tape contacts with a height perturbation")
    args = cli.parse_args()
    if args.surface:
        cases = [(prefix+r["name"], dz) for prefix, dz in (("",0.), ("replan-",0.), ("replan-",3.))
                 for r in load_paths() if r["task"]=="tape"]
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            results = list(pool.map(run, cases))
        report = dict(calibration_id=load_fingertips().record["calibration_id"],
                      mode="last 3 s and 0.5 s hold, neutral and raised surface",
                      hardware_connected=False, physical_validation_passed=False,
                      motion_authorized=False, trials=results)
        (OUT/"surface_physics.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
        return
    rows = [r["name"] for r in load_paths() if r["task"] == "grasp"]
    cases = [(prefix+name, mu) for prefix, mu in (("",1.), ("replan-",1.), ("replan-",.3))
             for name in rows]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = list(pool.map(run, cases))
    report = dict(calibration_id=load_fingertips().record["calibration_id"],
                  mode="pregrasp through lift, free box, 1 ms dynamics / 5 ms servo updates",
                  assumed_mass_g=12, assumed_effective_mpa=7, hardware_connected=False,
                  physical_validation_passed=False, motion_authorized=False, trials=results)
    (OUT/"grasp_physics.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
