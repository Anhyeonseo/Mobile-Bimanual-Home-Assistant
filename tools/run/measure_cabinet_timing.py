#!/usr/bin/env python3
"""Replay the original map update and time one complete, single-worker simulation."""
import json
from pathlib import Path
from statistics import median
import sys
from time import perf_counter_ns

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.run.verify_cabinet_transfer import OUT, build_planner, prepare, save, scenarios, trial
from tools.lib.step6_bench import OUT as SCENE, task
from tools.lib.step6_guard import MeasuredCollision
from tools.lib.step6_mission import boxes, HOME
from so101_arm_bridge.observation_state import MOTOR_MAX_AGE_MS
from so101_arm_bridge.policy_planning import PERIOD
import cv2


def measure_map():
    previous = json.loads((ROOT/"data/g474-orin-sim/step6/results.json").read_text())
    row, = (r for r in previous["trials"] if r["label"] == "mobile-36-36")
    plan = task(row["number"])
    guard = MeasuredCollision(SCENE/"scene.xml", base_pose=HOME, boxes=[plan.bounds])
    samples = []
    for _ in range(5):
        for height in row["map_heights"]:
            surfaces = boxes(plan, height, row["survey"][1])
            start = perf_counter_ns()
            guard.set_boxes(surfaces)
            samples.append(round((perf_counter_ns()-start)*1e-6, 4))
    return dict(task=row["number"], seed=row["seed"], values_ms=samples,
                median_ms=median(samples), max_ms=max(samples), min_ms=min(samples))


def main():
    cv2.setNumThreads(1)
    OUT.mkdir(exist_ok=True, parents=True)
    prepare()
    planner = build_planner()
    label = "cabinet-5"
    timing = measure_map()
    result, _ = trial(**dict(scenarios())[label], planner=planner)
    result["label"] = label
    report = dict(hardware_connected=False, motion_authorized=False, host_only=True,
                  period_ms=PERIOD, motor_max_age_ms=MOTOR_MAX_AGE_MS, map=timing,
                  planning_interval="control.update to robot.submit_action, excluding robot.step",
                  simulation=result)
    save(OUT/"timing.json", report)
    print("Map update (ms)", timing, "host planning (ms)", result.get("host_planning_ms"))
    if not result["success"]:
        raise SystemExit("isolated transfer failed")


if __name__ == "__main__":
    main()
