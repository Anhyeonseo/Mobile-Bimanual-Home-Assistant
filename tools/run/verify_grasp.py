#!/usr/bin/env python3
"""Run or replay the ParaFlex motor-only observer bench, without device access."""
from __future__ import annotations

import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from functools import partial
import json
import os
from pathlib import Path
import sys
import subprocess
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/"output/grasp"
sys.path[:0] = list(map(str, (ROOT, ROOT/"build/physics_deps", ROOT/"build/sil_deps",
                              ROOT/"ros2_ws/src/so101_arm_bridge", ROOT/"ros2_ws/src/home_robot_tasks")))
os.environ.setdefault("MUJOCO_GL", "egl")
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = "1"


def run_physics(conditions, jobs):
    import mujoco
    import numpy as np
    from so101_arm_bridge.hardware_profile import load_profile
    from tools.lib.grasp_bench import simulate
    from tools.lib.physics_scene import PROFILE, FIXTURE
    from tools.lib.upgrade_trials import prepare_upgrade
    from tools.run.verify_runtime import build

    print(build("whole_body_sil", ROOT/"build/sil"), flush=True)
    profile = load_profile(PROFILE)
    if profile.motion_enabled:
        raise RuntimeError("simulation-only hardware profile required")
    with TemporaryDirectory() as directory:
        scene = Path(directory)/"scene.xml"
        _, geometry = prepare_upgrade(profile, scene.parent)
        run = partial(simulate, scene=scene, library=ROOT/"build/sil/libwhole_body_sil.so")
        samples = []
        with ProcessPoolExecutor(max_workers=jobs) as pool:
            for n, sample in enumerate(pool.map(run, conditions), 1):
                samples.append(sample)
                if n % 28 == 0 or n == len(conditions):
                    print(f"MuJoCo · {n}/{len(conditions)}", flush=True)
    motors, truth, post = zip(*samples)
    metadata = dict(conditions=[asdict(c) for c in conditions], post=post, geometry=geometry,
                    profile_crc32=profile.crc32, mujoco=mujoco.__version__,
                    printing=json.loads(FIXTURE.read_text())["printing"])
    np.savez_compressed(OUT/"physics.npz", motor=np.stack(motors), truth=np.stack(truth),
                        metadata=json.dumps(metadata, allow_nan=False))


def check_replay():
    # New interpreter, no site packages, reads only the register log.
    raw = subprocess.check_output([sys.executable, "-I", "-S", "-B",
                                   "tools/run/replay_grasp_registers.py"], cwd=ROOT, text=True)
    expected = json.loads((OUT/"trials.json").read_text())
    for row, trial in zip(csv.DictReader(raw.splitlines()), expected, strict=True):
        p = trial["predictions"]["nominal"]["combined"]
        if row != {"trial":str(trial["trial"]), **{k:"" if v is None else str(v) for k,v in p.items()}}:
            raise RuntimeError(f"register-only replay mismatch at trial {trial['trial']}")
    (OUT/"register_predictions.csv").write_text(raw)
    print(f"Register-only replay · {len(expected)} predictions and event times match")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--jobs", type=int, default=min(7, os.cpu_count() or 1))
    cli.add_argument("--replay", action="store_true", help="only rescore local physics.npz")
    cli.add_argument("--no-chart", action="store_true", help="skip the Korean PNG")
    args = cli.parse_args()
    if args.jobs < 1:
        cli.error("jobs must be positive")
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(sys.path),
           "PYTEST_DISABLE_PLUGIN_AUTOLOAD":"1", "PYTEST_ADDOPTS":""}
    subprocess.run([sys.executable, "-B", "-m", "pytest", "-q", "-p", "no:cacheprovider",
                    "-c", "config/pytest.ini", "--rootdir=.", "tests/test_grasp_observer.py"],
                   cwd=ROOT, env=env, check=True)
    from tools.lib.grasp_bench import plan
    conditions = list(plan())
    OUT.mkdir(parents=True, exist_ok=True)
    if not args.replay:
        run_physics(conditions, args.jobs)
    from tools.lib.grasp_report import report
    report(OUT, conditions, chart=not args.no_chart)
    check_replay()


if __name__ == "__main__":
    main()
