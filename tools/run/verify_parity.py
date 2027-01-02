#!/usr/bin/env python3
"""Compare with deployed controls on isolated virtual buses. No hardware IO."""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing as mp
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "output/parity"
sys.path[:0] = list(map(str, (
    ROOT, ROOT / "build/physics_deps", ROOT / "build/sil_deps",
    ROOT / "ros2_ws/src/so101_arm_bridge", ROOT / "ros2_ws/src/home_robot_tasks",
)))
os.environ.setdefault("MUJOCO_GL", "egl")
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = os.environ["LP_NUM_THREADS"] = "1"


def _run_python_tests():
    suites = (
        "parity_lift", "parity_base", "parity_runtime", "parity_rest", "parity_transport",
        "safety_host", "robot_runtime", "policy_executor",
        "runtime_components", "policy_planning", "policy_worker",
        "motion_limits", "simulate_robot", "sim_collision", "motor_dynamics", "system_replay",
        "step4_stop", "step4_pick", "step4_faults",
    )
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(sys.path),
           "PYTEST_DISABLE_PLUGIN_AUTOLOAD": "1", "PYTEST_ADDOPTS": ""}
    command = [
        sys.executable, "-B", "-m", "pytest", "-p", "no:cacheprovider", "-q",
        "-c", "config/pytest.ini", "--rootdir=.", "--color=no",
        *(f"tests/test_{suite}.py" for suite in suites),
    ]
    out = subprocess.run(command, cwd=ROOT, env=env, text=True,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    print(out.stdout, flush=True)
    out.check_returncode()
    tests = out.stdout.strip().splitlines()[-1].split(" in ")[0]
    if not tests.endswith(" passed") or "skipped" in tests:
        raise RuntimeError("all tests must execute")
    return tests


def prepare(args):
    from tools.run.verify_runtime import build_sil

    if args.full:
        subprocess.run(
            [sys.executable, "-B", "tools/run/verify_realism.py", "--full",
             "--workers", str(args.workers), *(["--fetch"] if args.fetch else [])],
            cwd=ROOT, check=True,
        )
    elif args.fetch:
        from tools.lib import elbow_assets, paraflex_assets
        elbow_assets.fetch()
        paraflex_assets.fetch()
    host = build_sil("parity")
    arm = build_sil("parity", arm=True)
    return dict(host=host, cortex_m4=arm, python=_run_python_tests())


def _verify_fault_replay(image):
    """Replay the full ordered fault matrix and compare every bus event."""
    from tools.lib.parity_trials import fault_trials
    from tools.lib.whole_body_validation import require

    native, arm = [], []
    faults = fault_trials(events=native)
    replay = fault_trials(library=image, events=arm)
    require(faults == replay and native == arm and native, "fault replays differ")
    return faults, len(native)


def _verify_transport(image):
    from tools.lib.safety_trials import transport_trials
    from tools.lib.whole_body_validation import require

    native, arm = [], []
    results = transport_trials(events=native)
    replay = transport_trials(library=image, events=arm)
    require(results == replay and native == arm and native, "paired-bus replays differ")
    return dict(**results, arm_identical=True, events=len(native))


def _grasp_warnings(grasps):
    from tools.lib.whole_body_validation import require

    nominal, slip = grasps
    require(all(not g["error"] and g["cancellation_ack"] and g["controller_fault"] == "OK"
                for g in grasps), "unexpected gripper control failure")
    require(nominal["suspended_through_1500ms"] and nominal["final_runtime"] == "STOPPED",
            "nominal load lost or stationary state not verified")
    require(slip["before_injection"] and slip["before_injection"]["suspended"] and
            slip["first_table_contact_after_injection_ms"] and
            slip["alert_received_ms"] and slip["alert_received_ms"] >= slip["injection_ms"] and
            not slip["suspended_through_1500ms"] and slip["final_runtime"] in ("UNCONFIRMED", "STOPPED"),
            "slip not observed")
    warnings = ["friction_drop_payload_loss"]
    if slip["final_runtime"] != "STOPPED":
        warnings.append("friction_drop_stop_unconfirmed_at_1500ms")
    return warnings


def _compound_replay(image):
    from tools.lib.step4_faults import compound_trials
    from tools.lib.whole_body_validation import require

    native, arm = [], []
    result = compound_trials(events=native)
    replay = compound_trials(library=image, events=arm)
    require(result == replay and native and native == arm, "compound fault replays differ")
    return dict(result, arm_identical=True, events=len(native))


def _mixed_trials(scene, seed, image):
    """Exercise each sensor profile on PC and replay the stress stream on ARM."""
    from tools.lib.realism_trials import MODES
    from tools.lib.sim_runtime import Realism
    from tools.lib.system_replay import capture
    from tools.lib.system_trials import stream
    from tools.lib.whole_body_validation import require

    results = {}
    for mode in MODES:
        events = []
        config = Realism.preset(mode, seed)
        result, trace, frames = stream(
            "mujoco", scene=scene, controller="parity", events=events, realism=config,
            capture=capture if mode == "stress" else None,
        )
        results[mode] = result
        if mode == "stress":
            replay = []
            check, other, _ = stream("mujoco", scene=scene, controller="parity", library=image,
                                     events=replay, realism=config)
            require(events == replay and events and result == check and trace == other,
                    "different MUJOCO traffic or observed motion on ARM")
            stress_trace, stress_frames, event_count = trace, frames, len(events)
    return dict(mixed=results, mixed_events=event_count, arm_identical=True,
                mixed_stress_trace=stress_trace), stress_frames


def _run_trials(scene, args, report):
    from tools.lib.parity_base_trials import base_trial
    from tools.lib.parity_grasp_trials import grasp_trial
    from tools.lib.parity_trials import lift_trial, travel_trial
    from tools.lib.rack_response import SCENARIOS, rack_response_trial, verify_response
    from tools.lib.safety_host_trials import free_rack_trials
    from tools.lib.safety_pick import raised_pick_trial
    from tools.lib.realism_trials import MODES, SEEDS
    from tools.lib.system_soak import soak
    from tools.lib.whole_body_validation import require
    from tools.run.verify_runtime import boot_arm

    seeds = SEEDS[:1] if args.quick else SEEDS
    jobs = [(scene, mode, seed) for mode in MODES
            for seed in (seeds[:1] if mode == "ideal" else seeds)]
    print("[2/5] 18축 장시간 운전, 리프트 상승과 유지, 베이스 정·역주행, 40 g 파지", flush=True)
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=mp.get_context("spawn")) as pool:
        minutes = 1 if args.quick else (60 if args.step4 else 30)
        soak_future = pool.submit(soak, minutes, controller="parity")
        pick = None if args.quick else pool.submit(raised_pick_trial, scene)
        racks = pool.submit(free_rack_trials, scene)
        grasps = [pool.submit(grasp_trial, scene, drop) for drop in (False, True)]
        drives = [pool.submit(base_trial, scene, seed) for seed in seeds[:3]]
        lifts = [pool.submit(lift_trial, job) for job in jobs]
        if args.step4:
            from tools.lib.step4_pick import pick_cases, pick_trial
            from tools.lib.step4_stop import CASES, hold_trial, stop_trial, verify_stops

            stops = [pool.submit(stop_trial, scene, name) for name in CASES]
            holds = [] if args.quick else [pool.submit(hold_trial, scene, force, scale)
                                           for force in (0., .5) for scale in (1, 5)]
            resisted = pool.submit(base_trial, scene, seeds[0], base_resistance_n=.5)
            transfers = [pool.submit(pick_trial, scene, case) for case in pick_cases(args.quick)]
        responses = [pool.submit(rack_response_trial, path, mode, name, seed=seed)
                     for path, mode, seed in jobs for name in (*SCENARIOS, "limits")]

        # Keep the emulator in the parent process. The same image runs both replays.
        print("[3/5] 고장 주입과 최초 오류 보존, ARM 바이트 비교", flush=True)
        image = boot_arm(parity=True)
        report["faults"], report["fault_events"] = _verify_fault_replay(image)
        report["transport_safety"] = _verify_transport(image)
        if args.step4:
            report["compound_faults"] = _compound_replay(image)

        # Collect in submission order so traces and report rows stay aligned.
        report["lift"], traces = [], []
        for i, future in enumerate(lifts, 1):
            row, trace = future.result()
            report["lift"].append(row)
            traces.append(trace)
            print(f"  MuJoCo {i}/{len(lifts)} · {row['mode']}", flush=True)
        report["drive"] = [future.result() for future in drives]
        report["grasp"] = [future.result() for future in grasps]
        report["warnings"] = _grasp_warnings(report["grasp"])
        if args.step4:
            report["loaded_stops"] = verify_stops([f.result() for f in stops])
            report["extended_hold"] = [f.result() for f in holds]
            for ordinary, sensitivity in zip(report["extended_hold"][::2], report["extended_hold"][1::2], strict=True):
                require(ordinary["at_stop"] == sensitivity["at_stop"], "hold comparison starts differ")
            if any(not r["retained_through_horizon"] for r in report["extended_hold"]):
                report["warnings"].append("extended_hold_retention_loss")
            report["resisted_drive"] = resisted.result()
            rows = [f.result() for f in transfers]
            report["pick_matrix"] = [r for r in rows if not r["boundary"]]
            report["pick_boundary"] = [r for r in rows if r["boundary"]]
            passed = sum(r["success"] for r in report["pick_boundary"])
            if passed < len(report["pick_boundary"]):
                report["warnings"].append("pick_boundary_incomplete")
            print(f"  STEP 4 · 기본 이송 {len(report['pick_matrix'])}건 통과 · "
                  f"경계 시험 {passed}/{len(report['pick_boundary'])}건 성공 · "
                  f"복합 고장 {report['compound_faults']['compound_count']}건", flush=True)
        report["free_racks"] = racks.result()
        report["rack_response"] = verify_response([job.result() for job in responses])
        if pick is not None:
            report["raised_pick"] = pick.result()

        print("[4/5] RGB-D와 라이다, 12가지 입력, 지연 조건별 추종과 정지", flush=True)
        report["travel_interlocks"] = [travel_trial(scene, blank=x) for x in (False, True)]
        mixed, frames = _mixed_trials(scene, seeds[0], image)
        report.update(mixed)
        report["soak"] = soak_future.result()
    return traces, frames


def _save_results(tmp, profile, report, traces, frames):
    from tools.lib.system_replay import write_replay

    stress = report["mixed"]["stress"]
    checks = [
        ("정책 형식", f"12종 · 18축 · 목표 {stress['applied']}개"),
        ("무부하 정지 확인", f"지연이 큰 조건에서 요청 후 {stress['stop_confirm_ms']} ms"),
        ("PC와 Cortex-M4 대조", f"정상 통신 {report['mixed_events']:,}건과 고장 주입 {report['fault_events']:,}건 일치"),
        ("장시간 운전", f"가상 모터 {report['soak']['cycles']:,}주기 · 실물 미연결"),
    ]
    replay = dict(
        checks=[dict(name=k, detail=v, passed=True) for k, v in checks],
        origin_ms=stress["origin_ms"], profile_crc32=profile.crc32,
        trace=report["mixed_stress_trace"],
        axis_names=[a.name for a in profile.axes[:14]] + ["base_vx", "base_vy", "base_yaw_rate", "lift"],
    )
    write_replay(tmp / "replay.html", replay, frames)
    for name, data in (("traces", traces), ("report", report)):
        text = json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2 if name == "report" else None)
        (tmp / (name + ".json")).write_text(text + "\n", encoding="utf8")
    for name in ("traces.json", "replay.html", "report.json"):
        (tmp / name).replace(OUT / name)


def run(args):
    from so101_arm_bridge.hardware_profile import load_profile
    from tools.lib.sim_runtime import PROFILE
    from tools.lib.upgrade_trials import prepare_upgrade
    from tools.lib.whole_body_validation import require

    profile = load_profile(PROFILE)
    require(not profile.calibrated and not profile.motion_enabled, "offline profile required")
    print("[1/5] PC 및 Cortex-M4 빌드, 안전 조건과 정책 인터페이스", flush=True)
    report = dict(simulation_only=True, hardware_connected=False, hardware_release=False,
                  profile_crc32=profile.crc32, builds=prepare(args), quick=args.quick,
                  includes_previous_suites=args.full, controller="parity", period_ms=20,
                  sensor_ages_measured_on_hardware=False)
    OUT.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=OUT) as base:
        tmp = Path(base)
        folder = tmp / "model"
        folder.mkdir()
        _, report["geometry"] = prepare_upgrade(profile, folder)
        traces, frames = _run_trials(folder / "scene.xml", args, report)
        print("[5/5] 재생 파일과 수치 기록 저장", flush=True)
        _save_results(tmp, profile, report, traces, frames)

    print("제어 시험 완료 · 실물 구동 잠금 유지 · 강제 미끄럼에서 물체 상실 · 최종 상태",
          report["grasp"][1]["final_runtime"])
    if args.step4:
        print("STEP 4 경고", ", ".join(report["warnings"]))
    print(OUT / "report.json", OUT / "replay.html", sep="\n")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    group = cli.add_mutually_exclusive_group()
    group.add_argument("--quick",action="store_true",help="one seed per profile and 1 min register soak")
    group.add_argument("--full",action="store_true",help="also repeat previous non-parity suites")
    cli.add_argument("--fetch",action="store_true",help="download missing pinned CAD")
    cli.add_argument("--step4", action="store_true",
                     help="add load/force controls, pick variation, compound faults and a 60 min soak (1 min with --quick)")
    cli.add_argument("--workers",type=int,default=4)
    args = cli.parse_args()
    if not 1<=args.workers<=16:
        cli.error("choose 1 to 16 workers")
    run(args)


if __name__=="__main__":
    main()
