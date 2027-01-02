#!/usr/bin/env python3
"""Repeat the observed failures with unchanged physical placement and STOP scoring."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
import multiprocessing as mp
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.run.verify_step6 import cases, save
from tools.lib.cabinet_route import build_planner
from tools.lib.step6_bench import prepare, trial
import cv2
import numpy as np

OUT = ROOT/"output/cabinet-transfer"


def scenarios():
    baseline = list(cases())
    for i, spec in enumerate(baseline):
        yield f"original-{i:02}", spec
        if not spec.get("fault"):
            yield f"paired-{i:02}", dict(spec, seed=100000+spec["seed"])
    for i, gap in enumerate((.20, .225, .25, .20, .225, .25)):
        yield f"cabinet-{i}", dict(approach_gap=gap, seed=(36, 37, 36, 3360, 3381, 3370)[i],
                                    number=(36, 37, 36, 36, 38, 37)[i],
                                    level="typical" if i < 3 else "stress")
    for gain in (1.04, .96):
        yield f"cabinet-wheel-{gain}", dict(approach_gap=.225, number=36, seed=36, encoder_gain=gain)
    for scope in ("all", "transfer"):
        for gain in (1.04, .96):
            yield f"wheel-{scope}-{gain}", dict(encoder_scope=scope, encoder_gain=gain)
    for i, (number, seed, delay) in enumerate(((36,36,1000), (37,37,5000), (38,3381,1000), (37,3370,14000))):
        yield f"loss-{i}", dict(number=number, seed=seed, fault="payload_loss",
                               level="typical" if i < 2 else "stress", loss_after_ms=delay)
    yield "slow-vision", dict(delay_ms=350)
    yield "hung-vision", dict(fault="stalled_perception", delay_ms=1200)
    yield "blind-edge", dict(fault="missing_registration")
    yield "lost-front-scan", dict(fault="approach_scan_loss", approach_gap=.225)


def run(label, spec, planner):
    cv2.setNumThreads(1)
    result, trace = trial(**spec, planner=planner)
    result["label"] = label
    if label == "slow-vision" and not all(j["holds"] > 15 for j in result["jobs"]):
        raise RuntimeError("injected delay did not exercise asynchronous holds")
    if label.startswith("wheel-") and len(result["registrations"]) <= 3:
        raise RuntimeError("wheel error did not exercise visual correction")
    save(OUT/f"{label}.json", result)
    if label.startswith(("cabinet-", "wheel-", "loss-")):
        np.savez_compressed(OUT/f"{label}.npz", **trace)
    return result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=8)
    cli.add_argument("--only", nargs="+", help="run just the named cases without replacing the full report")
    args = cli.parse_args()
    specs = dict(scenarios())
    if args.workers < 1 or (args.only and not set(args.only).issubset(specs)):
        cli.error("positive workers and known scenario labels required")
    names = args.only or list(specs)
    cv2.setNumThreads(1)
    OUT.mkdir(exist_ok=True, parents=True)
    if not args.only:
        save(OUT/"results.json", dict(passed=False, phase="preparing"))
    prepare()
    planner = build_planner() if any("approach_gap" in specs[k] for k in names) else None
    rows = {}
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=mp.get_context("spawn")) as pool:
        # Launch the longest routes first, keeping the report in scenario order.
        queue = sorted(names, key=lambda k: "approach_gap" not in specs[k])
        jobs = {pool.submit(run, k, specs[k], planner): k for k in queue}
        for job in as_completed(jobs):
            try:
                r = job.result()
            except Exception as exc:
                print(jobs[job], "ERROR", repr(exc), file=sys.stderr, flush=True)
                for pending in jobs:
                    pending.cancel()
                raise
            rows[r["label"]] = r
            print(r["label"], "OK" if r["expected"] else "FAIL", r["reason"], r["issues"],
                  r["final_error_mm"], flush=True)
    passed = sum(r["expected"] for r in rows.values())
    report = dict(hardware_connected=False, motion_authorized=False, passed=passed == len(names),
                  phase="complete", expected_outcomes=passed, transfers=sum(r["success"] for r in rows.values()),
                  trials=[rows[k] for k in names])
    save(OUT/("partial.json" if args.only else "results.json"), report)
    print("Expected outcomes", passed, "/", len(names), "completed transfers", report["transfers"])
    if not report["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
