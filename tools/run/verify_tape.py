#!/usr/bin/env python3
"""Replay original command paths offline with calibrated fingertip geometry."""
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
import numpy as np
import mujoco as mj
from tools.lib.fingertip_calibration import load_fingertips, build_fingertips
from tools.lib.tape_archive import load_paths
from tools.lib.tape_motion import track
from tools.lib.tape_replan import replan
from tools.lib.tape_replay import Replay, POSITION_MM, ANGLE_DEG, MAX_STEP_S


def initialize():
    global simulator
    model = mj.MjModel.from_xml_path(str(OUT/"scene.xml"))
    cal = load_fingertips()
    if build_fingertips(model) != cal.record:
        raise ValueError("scene does not match saved fingertip calibration")
    simulator = Replay(model, cal)


def run(row, alternative=False):
    fit = replan(row, simulator) if alternative else track(row, simulator.cal)
    result, trace = simulator.evaluate(row, fit)
    name = ("replan-" if alternative else "") + row["name"]
    np.savez_compressed(OUT/(name+".npz"), **trace)
    print(f"{name:16} {result['samples']:5d}  "
          f"goal {result['goal_position_mm']:6.2f} mm {result['goal_rotation_deg']:5.1f} deg  "
          f"min {result['min_clearance_mm']:6.2f} mm  pass={result['geometry_pass']}", flush=True)
    return result


def main():
    from so101_arm_bridge.hardware_profile import load_profile
    from tools.lib.finray import Upgrade
    from tools.lib.physics_scene import PROFILE, build_scene

    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=6)
    args = cli.parse_args()
    rows = load_paths()
    OUT.mkdir(exist_ok=True, parents=True)
    build_scene(OUT, load_profile(PROFILE), upgrade=Upgrade())
    with ProcessPoolExecutor(max_workers=args.workers, initializer=initialize) as pool:
        paths = list(pool.map(run, rows))
        alternatives = list(pool.map(run, rows, [True]*len(rows)))
    report = dict(calibration_id=load_fingertips().record["calibration_id"], mujoco=mj.__version__,
                  motion_authorized=False, hardware_connected=False, physical_validation_passed=False,
                  mode="offline commanded-path kinematics; neutral fins; static object through closure",
                  source_points_excluding_anchors=sum(len(r["offset_ms"])-1 for r in rows),
                  position_tolerance_mm=POSITION_MM, rotation_tolerance_deg=ANGLE_DEG,
                  max_sample_step_s=MAX_STEP_S, paths=paths, alternatives=alternatives)
    (OUT/"report.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print(f"Recorded {len(paths)} trials. Geometry passed {sum(r['geometry_pass'] for r in paths)}. "
          "Not a motion authorization.")


if __name__ == "__main__":
    main()
