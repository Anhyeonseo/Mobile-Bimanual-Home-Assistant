#!/usr/bin/env python3
"""STEP 6. Authorize the long simulation only after policy and coordinated-load checks."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
import multiprocessing as mp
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

from tools.lib.fingertip_calibration import load_fingertips
from tools.lib.step6_bench import OUT, prepare, trial
from tools.lib.step6_bimanual import bimanual_suite
from tools.lib.step6_policy import verify_policy
from tools.run.verify_runtime import boot_arm, build_sil


def cases():
    # Each tuple fixes scene perturbations and sensor/actuator noise only.
    for n, seed, shift, drop, level in (
        (36, 36, (0, 0, 0), 10, "typical"), (37, 37, (6, -5, 5), 12, "typical"),
        (33, 3330, (-10, -10, 8), 8, "stress"), (36, 3360, (-10, -10, 8), 8, "stress"),
        (37, 3370, (-10, -10, 8), 14, "stress"), (38, 3381, (10, 10, -8), 6, "stress"),
        (35, 2351, (-10, 10, -8), 16, "typical"), (39, 2390, (10, -10, 8), 10, "typical"),
    ):
        yield dict(number=n, seed=seed, shift=shift, drop=drop, level=level)
    random = np.random.default_rng(610601)
    for i, n in enumerate((34, 37, 36, 39)):
        yield dict(number=n, seed=9200+i, shift=random.uniform([-10, -10, -8], [10, 10, 8]).tolist(),
                   drop=float(random.uniform(6, 16)), level="stress", stow_delta=(.08 if i < 2 else -.08))
    for i, fault in enumerate(("lidar_loss", "blind_survey", "transit_loss", "lost_verification")):
        yield dict(number=36 if i < 2 else 37, seed=8200+i, fault=fault)


def save(path, result):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    temporary.replace(path)


def run(spec):
    cv2.setNumThreads(1)
    result, traces = trial(**spec)
    key = f"mobile-{result['number']}-{result['seed']}"
    result["label"] = key
    print(key, result["reason"], result["final_error_mm"],
          "OK" if result["expected"] else f"FAIL {result['issues']}", flush=True)
    np.savez_compressed(OUT/(key+".npz"), **traces)
    save(OUT/(key+".json"), result)
    return result


def compare_policy():
    """Repeat only the policy matrix in the M4 emulator, against an existing host run."""
    report = json.loads((OUT/"results.json").read_text())
    host = dict(report["policy"], trace=json.loads((OUT/"policy_trace.json").read_text()))
    build_sil("parity", arm=True)
    emulated = verify_policy(OUT/"scene.xml", library=boot_arm(parity=True))
    if host != json.loads(json.dumps(emulated, allow_nan=False)):
        raise RuntimeError("Cortex-M4 policy response or physical trace mismatch")
    digest = hashlib.sha256(json.dumps(host, sort_keys=True, allow_nan=False).encode()).hexdigest()
    save(OUT/"cortex.json", dict(policy_trace_sha256=digest, receipts=host["receipts"],
                                checks=host["passed"], equal=True, initial_lift_mm=200,
                                board_executed=False, mobile_mission_emulated=False))
    print("Host and emulated Cortex-M4 match", sum(host["receipts"].values()), "applications")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--compare-cortex", action="store_true",
                        help="repeat the existing host policy test on a Cortex-M4 emulator only")
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("workers must be positive")
    cv2.setNumThreads(1)
    if args.compare_cortex:
        compare_policy()
        return
    prepare()
    status = dict(mujoco=mj.__version__, calibration_id=load_fingertips().record["calibration_id"],
                  hardware_connected=False, physical_validation_passed=False, motion_authorized=False,
                  model_weights=False, passed=False, phase="prerequisites", trials=[])
    path = OUT/"results.json"
    save(path, status)
    status["sil"] = build_sil("parity")
    # Do not fork the process owning an EGL context after rendering camera frames.
    tray = bimanual_suite(OUT/"scene.xml", OUT/"tray", workers=args.workers)
    status["tray"] = tray
    save(path, status)
    print("Bimanual expected outcomes", tray["passed"], "/", len(tray["trials"]), flush=True)
    if not tray["success"]:
        raise SystemExit("bimanual precondition failed")
    policy = verify_policy(OUT/"scene.xml")
    save(OUT/"policy_trace.json", policy.pop("trace"))
    status["policy"] = policy
    print("Policy checks", policy["passed"], "/", len(policy["trials"]), flush=True)
    if not policy["trials"] or not all(r["expected"] for r in policy["trials"]):
        raise SystemExit("policy precondition failed")
    status["phase"] = "mobile"
    save(path, status)
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=mp.get_context("spawn")) as pool:
        rows = list(pool.map(run, cases()))
    passed = sum(t["expected"] for t in rows)
    status.update(phase="complete", trials=rows, passed=passed == len(rows),
                  expected_outcomes=passed, completed_transfers=sum(r["success"] for r in rows))
    save(path, status)
    print("Mobile expected outcomes", passed, "/", len(rows))
    if not status["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
