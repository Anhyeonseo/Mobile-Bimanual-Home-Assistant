#!/usr/bin/env python3
"""Offline stability suite. Uses the existing parity controller and measured perception."""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing as mp
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = list(map(str, (ROOT, ROOT / "build/physics_deps", ROOT / "build/sil_deps",
                             ROOT / "ros2_ws/src/so101_arm_bridge", ROOT / "ros2_ws/src/home_robot_tasks")))
os.environ.setdefault("MUJOCO_GL", "egl")
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = os.environ["LP_NUM_THREADS"] = "1"
OUT = ROOT / "output/robustness"


def _save(path, rows):
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(rows, allow_nan=False, ensure_ascii=False, indent=2) + "\n", encoding="utf8")
    tmp.replace(path)


def _physics(pool, scenes, folder):
    from tools.lib.robust_contact import contact_trial, verify_contacts
    from tools.lib.robust_drive import drive_trial
    from tools.lib.robust_bench import post_stop_loss, build_station
    from tools.lib.parity_trials import lift_trial
    from tools.lib.parity_base_trials import base_trial
    from tools.lib.realism_trials import MODES, SEEDS
    from tools.lib.safety_pick import raised_pick_trial
    from tools.lib.step4_stop import stop_trial
    from tools.lib.whole_body_validation import require

    main = scenes["primary"]
    contacts = [pool.submit(contact_trial, scene, slip=slip,
                            horizon_ms=30000 if slip else 60000, refine=name == "primary" and not slip)
                for slip in (False, True) for name, scene in scenes.items()]
    raised = pool.submit(raised_pick_trial, main)
    delayed = [pool.submit(post_stop_loss, scene, delay)
               for scene in scenes.values() for delay in (None, 1500, 3900)]
    drive = [pool.submit(drive_trial, main, disturbance=d) for d in ("none", "lift", "base")]
    # Repeat negative controls at the new solver setting, with no added floor resistance.
    free = build_station(folder / "scene.xml", base_n=0.)
    rolling = [pool.submit(stop_trial, free, name) for name in ("free", "weak")]
    lifts = [pool.submit(lift_trial, (main, mode, seed)) for mode in MODES
             for seed in (SEEDS[:1] if mode == "ideal" else SEEDS)]
    bases = [pool.submit(base_trial, main, seed) for seed in SEEDS]
    result = dict(contacts=verify_contacts([f.result() for f in contacts]),
                  late_loss=[dict(variant=name, **f.result()) for name, f in
                             zip([k for k in scenes for _ in range(3)], delayed, strict=True)],
                  drive=[f.result() for f in drive], free=[f.result() for f in rolling],
                  lift=[f.result()[0] for f in lifts], base=[f.result() for f in bases],
                  raised_pick=raised.result())
    for row in result["free"]:
        require(row["final_state"] == "UNCONFIRMED" and row["max_translation_mm"] > .1 and
                row["last_wheel_motion_ms"] == row["horizon_ms"], "missed motion under weak resistance")
    return result


def _transfers(pool, main, folder):
    from tools.lib.robust_bench import transfer, matrix, audit_transfers

    jobs = list(matrix())
    pending = [pool.submit(transfer, main, job, archive=folder / f"pose-{i}.npz")
               for i, job in enumerate(jobs)]
    rows = []
    for i, future in enumerate(pending):
        row = future.result()
        rows.append(row)
        if i % 10 == 9 or not row["success"] or i == len(jobs) - 1:
            print(f"  {i+1}/{len(jobs)}  {row['group']}  {row['start_pose']}  "
                  f"{row['reason'] or 'OK'}  {row['rejection_reason'] or ''}", flush=True)
    try:
        groups = audit_transfers(rows)
    except RuntimeError:
        _save(OUT / "rejected-matrix.json", rows)
        raise
    return dict(groups=groups, rows=rows,
                track_fields=["ms", "phase", "block_x_mm", "block_y_mm", "block_z_mm",
                              "tcp_x_mm", "tcp_y_mm", "tcp_z_mm", "min_fin_n", "on_table"])


def _compare_policy(scene, index, case):
    """Same reference solver and actuator timing on both sides of the pair."""
    from tools.lib.bench_vision import StationCamera
    from tools.lib.realism import Realism
    from tools.lib.robust_pick import pick_trial
    from tools.lib.step4_pick import pick_trial as reference_trial

    seed = 210 + index
    camera = StationCamera(Realism.preset("typical", seed))
    try:
        reference = reference_trial(scene, case)
        measured = pick_trial(scene, case, camera)
        return dict(index=index, seed=seed, reference=reference, measured=measured, vision=camera.summary)
    finally:
        camera.close()


def run(which, workers):
    import mujoco
    from so101_arm_bridge.hardware_profile import load_profile
    from tools.lib.sim_runtime import PROFILE, PARITY_LIBRARY
    from tools.lib.robust_contact import CONTACT_VARIANTS
    from tools.lib.robust_bench import build_station
    from tools.lib.upgrade_trials import prepare_upgrade
    from tools.lib.whole_body_validation import require
    from tools.run.verify_runtime import build_sil

    profile = load_profile(PROFILE)
    require(not profile.calibrated and not profile.motion_enabled, "simulation profile required")
    if not PARITY_LIBRARY.exists():
        build_sil("parity")
    OUT.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=OUT) as tmp:
        folder = Path(tmp)
        _, geom = prepare_upgrade(profile, folder)
        config = dict(simulation_only=True, hardware_release=False, profile_crc32=profile.crc32,
                      controller="parity", geometry=geom, mujoco=mujoco.__version__, period_ms=20,
                      base_resistance_n=.5, lift_resistance_n=1., calibrated_station_assumed=True)
        scenes = {name: build_station(folder / "scene.xml", name) for name in CONTACT_VARIANTS}
        with ProcessPoolExecutor(max_workers=workers, mp_context=mp.get_context("spawn")) as pool:
            if which in ("all", "physics"):
                print("접촉 모델 3종, 정지 후 하중, 리프트와 주행", flush=True)
                physics = _physics(pool, scenes, folder)
                _save(OUT / "physics.json", dict(**config, **physics))
                print("접촉과 구동 검증 완료", physics["contacts"]["warnings"], flush=True)
            if which in ("all", "comparison"):
                from tools.lib.step4_pick import pick_cases
                pairs = [pool.submit(_compare_policy, folder / "scene.xml", i, case)
                         for i, case in enumerate(pick_cases()) if case["boundary"]]
                rows = [f.result() for f in pairs]
                _save(OUT / "cross.json", rows)
                print("동일 물리 설정의 경계 시험", sum(r["reference"]["success"] for r in rows),
                      "→", sum(r["measured"]["success"] for r in rows), flush=True)
                require(len(rows) == 10 and all(r["measured"]["success"] for r in rows),
                        "measured transfer failed in reference dynamics")
            if which in ("all", "transfer"):
                print("세 프레임 위치 추정, 자세별 이송과 접근 거절", flush=True)
                traces = OUT / "traces"
                traces.mkdir(exist_ok=True)
                with TemporaryDirectory(dir=OUT) as capture:
                    records = _transfers(pool, scenes["primary"], Path(capture))
                    for p in Path(capture).glob("pose-*.npz"):
                        p.replace(traces / p.name)
                _save(OUT / "transfers.json", dict(**config, **records))
                print("이송 검증 완료", records["groups"], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--part", choices=("physics", "transfer", "comparison", "all"), default="all")
    parser.add_argument("--workers", type=int, choices=range(1, 17), default=6)
    args = parser.parse_args()
    run(args.part, args.workers)
