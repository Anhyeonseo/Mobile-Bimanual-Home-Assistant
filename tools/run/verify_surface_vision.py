#!/usr/bin/env python3
"""Check camera-guided surface acquisition, including the original six vetoes."""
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
from tools.lib.tape_target import field_replay
from tools.lib.vision_bench import template, visual_trial
from tools.run.verify_surface import OUT as SCENE, prepare

OUT = ROOT/"output/surface-vision"


def cases(plans, baseline):
    if {r["name"] for r in baseline} != set(plans) or len(baseline) != 10:
        raise ValueError("missing paired baseline")
    for r in baseline:
        spec = {k: r[k] for k in ("name", "seed", "dz_mm", "level")}
        yield "paired", plans[r["name"]], spec
    for i, (name, plan) in enumerate(plans.items()):
        for j, (height, shift) in enumerate(((-8, (6, -4)), (0, (-5, -6)), (8, (-4, 5)))):
            yield "shifted", plan, dict(name=name, seed=5100+10*i+j, dz_mm=height,
                                        level="stress" if j == 1 else "typical", offset_mm=shift)
    for i, (name, plan) in enumerate(plans.items()):
        yield "edge", plan, dict(name=name, seed=7200+i, dz_mm=4, level="stress",
                                  offset_mm=(-3, 4), fault="edge_loss")
    for i, (name, plan) in enumerate(plans.items()):
        yield "bias", plan, dict(name=name, seed=8200+i, dz_mm=-3, level="typical",
                                  offset_mm=(3, 5), tip_bias_mm=(0., (-1)**i*.8, 0.))
    for fault in ("missing", "ambiguous", "lost_depth", "camera_timeout", "occluded"):
        yield "fault", plans["tape-04"], dict(name="tape-04", level="typical",
                                              seed=6100, dz_mm=3, fault=fault)


_REFERENCES = {}


def run(case):
    cv2.setNumThreads(1)
    group, plan, spec = case
    name = spec["name"]
    if name not in _REFERENCES:
        _REFERENCES[name] = template(SCENE, plan)
    result, trace, force, frames = visual_trial(SCENE, plan, _REFERENCES[name], **spec)
    if group == "fault":
        ok = (result["reason"] == "vision_rejected" and result["clean"] and result["stop"] == "STOPPED" and
              result["first_contact_ms"] is None and "seek" not in result["events_ms"])
    else:
        ok = (result["success"] and "aligned" in result["events_ms"] and
              result["max_xy_mm"] < 3. and np.linalg.norm(result["independent_xy_mm"][-1]) < 2.)
    result.update(group=group, expected=bool(ok))
    label = f"{group}-{name}-{spec['level']}-{spec['seed']}-{spec.get('fault','ok')}"
    if group == "paired" and name == "tape-13" and spec["level"] == "stress":
        for key, image in frames.items():
            if not cv2.imwrite(str(OUT/f"{label}-{key}.png"), image[:, :, ::-1]):
                raise OSError("failed to save D415 example")
    np.savez_compressed(OUT/(label+".npz"), normal_n=force)
    (OUT/(label+".json")).write_text(json.dumps(dict(result=result, trace=trace), allow_nan=False))
    print(label, result["reason"], result["error"], result["max_xy_mm"], "OK" if ok else "FAIL", flush=True)
    return result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=5)
    cli.add_argument("--field", type=Path, default=ROOT.parent/"home-assistant/output")
    args = cli.parse_args()
    OUT.mkdir(exist_ok=True, parents=True)
    plans, _, cal = prepare()
    reference = json.loads((ROOT/"data/g474-orin-sim/tape/surface_contact.json").read_text())
    if cal != reference["calibration_id"]:
        raise ValueError("baseline calibration differs")
    baseline = [r for r in reference["trials"] if r["group"] == "zero_error"]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(run, cases(plans, baseline)))
    for r in rows:
        if r["group"] == "paired":
            before, = (a for a in baseline if all(a[k] == r[k] for k in ("name","seed","level","dz_mm")))
            r["baseline"] = before["reason"]
    field = field_replay(args.field) if args.field.is_dir() else None
    report = dict(calibration_id=cal, mujoco=mj.__version__, hardware_connected=False,
                  physical_validation_passed=False, motion_authorized=False,
                  mode="D415 near, markerless rigid depth registration, 50 Hz SIL",
                  near_camera=dict(near_profile()[0]), field_target_replay=field,
                  passed=sum(r["expected"] for r in rows), trials=rows)
    (OUT/"results.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print("Expected outcomes", report["passed"], "/", len(rows))
    if not all(r["expected"] for r in rows):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
