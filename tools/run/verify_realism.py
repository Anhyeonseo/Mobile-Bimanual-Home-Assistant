#!/usr/bin/env python3
"""Hardware-free paired tests for sensor, mounting and delayed STS actuator errors."""
from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/"output/realism"
sys.path[:0] = list(map(str,(ROOT,ROOT/"build/physics_deps",ROOT/"build/sil_deps",
                             ROOT/"ros2_ws/src/so101_arm_bridge",ROOT/"ros2_ws/src/home_robot_tasks")))
os.environ.setdefault("MUJOCO_GL","egl")
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = os.environ["LP_NUM_THREADS"] = "1"


def prepare(args):
    from tools.run.verify_runtime import build_sil
    flags = ["--host-only"] if args.host_only else []
    if args.full:
        subprocess.run([sys.executable,"-B","tools/run/verify_system.py",*flags,
                        "--workers",str(args.workers),*(["--fetch"] if args.fetch else [])],
                       cwd=ROOT,check=True)
    else:
        subprocess.run([sys.executable,"-B","tools/run/verify_runtime.py","--through","2",*flags],
                       cwd=ROOT,check=True)
        if args.fetch:
            from tools.lib import elbow_assets,paraflex_assets
            elbow_assets.fetch()
            paraflex_assets.fetch()
    print(build_sil("damped"),flush=True)
    if not args.host_only:
        print(build_sil("damped", arm=True),flush=True)
    suites = ("realism","realism_io","motor_dynamics","sensor_realism","depth_reference",
              "realism_report","motion_limits","policy_executor","robot_runtime","sim_sensors",
              "sim_collision","simulate_robot","system_replay")
    env = {**os.environ,"PYTHONPATH":os.pathsep.join(sys.path),
           "PYTEST_DISABLE_PLUGIN_AUTOLOAD":"1","PYTEST_ADDOPTS":""}
    out = subprocess.run([sys.executable,"-B","-m","pytest","-p","no:cacheprovider","-q",
                          "-c","config/pytest.ini","--rootdir=.","--color=no",
                          *(f"tests/test_{s}.py" for s in suites)],cwd=ROOT,env=env,text=True,
                         stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    print(out.stdout,flush=True)
    out.check_returncode()
    tests = out.stdout.strip().splitlines()[-1].split(" in ")[0]
    if not tests.endswith(" passed") or "skipped" in tests:
        raise RuntimeError("expected all realism checks to run")
    return tests


def save(tmp,report,traces,replay,frames):
    from tools.lib.realism_report import write_comparison
    from tools.lib.system_replay import write_replay
    write_comparison(tmp/"comparison.html",report["cases"],traces)
    write_replay(tmp/"replay.html",dict(replay,trace=report["mixed_stress_trace"]),frames)
    for key,data in (("report",report),("traces",traces)):
        (tmp/(key+".json")).write_text(json.dumps(data,ensure_ascii=False,allow_nan=False,
                                                indent=2 if key=="report" else None)+"\n",encoding="utf-8")
    for name in ("traces.json","comparison.html","replay.html","report.json"):
        (tmp/name).replace(OUT/name)


def run(args):
    from so101_arm_bridge.hardware_profile import load_profile
    from tools.lib.realism import Realism
    from tools.lib.realism_trials import MODES,SEEDS,run_pairs,score,trial
    from tools.lib.sim_runtime import PROFILE
    from tools.lib.system_replay import capture
    from tools.lib.system_trials import stream
    from tools.lib.upgrade_trials import prepare_upgrade
    from tools.lib.whole_body_validation import require
    from tools.run.verify_runtime import boot_arm

    profile = load_profile(PROFILE)
    require(not profile.calibrated and not profile.motion_enabled,"simulation profile required")
    print("[1/4] 기존 제어기와 지연 대응 제어기 빌드 · 오차 모델 및 제어 시험",flush=True)
    tests = prepare(args)
    reference = json.loads((ROOT/"config/robot/depth_repeatability.json").read_text())
    require(reference["simulated_sigma_at_1m_m"]==Realism.preset("typical").depth_sigma_at_1m_m
            and all(v["simulated_within_pixel_iqr"] for v in reference["recordings"].values()),
            "inconsistent camera repeatability reference")
    seeds = SEEDS[:1] if args.quick else SEEDS
    report = dict(simulation_only=True,hardware_connected=False,hardware_release=False,
                  profile_crc32=profile.crc32,clock="virtual",learned_weights=False,
                  seed_list=seeds,tests=tests,previous_suite_executed=args.full,depth_reference=reference,
                  presets={m:asdict(Realism.preset(m)) for m in MODES},arm_replay=None,
                  lift_rms_window_ms="(800,1600]",motion_ms=2400,period_ms=20,
                  measured_sts_delay=False,controller_default="standard",
                  comparison=dict(lift_correction_ms=[20,65],wheel_step_20ms=[200,8]))
    OUT.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory(dir=OUT) as tmp:
        directory = Path(tmp)
        model = directory/"model"
        model.mkdir()
        _,report["geometry"] = prepare_upgrade(profile,model)
        scene = model/"scene.xml"
        print("[2/4] 동일 조건에서 위치 오차, 리프트 추종과 바퀴 급가속 비교",flush=True)
        rows,traces = run_pairs(scene,args.workers,seeds)
        report["cases"] = rows
        summary = report["summary"] = score(rows)
        print("[3/4] 잡음과 지연이 있는 18개 모터에 12가지 명령 형식 적용",flush=True)
        report["mixed"] = {}
        for mode in ("typical","stress"):
            result,trace,frames = stream("mujoco",scene=scene,controller="damped",
                                        realism=Realism.preset(mode,seeds[0]),
                                        capture=capture if mode=="stress" else None)
            report["mixed"][mode] = result
        report["mixed_stress_trace"] = trace
        print("[4/4] 가상 센서부터 C 모터 제어까지의 재현성 확인",flush=True)
        if not args.host_only:
            events,other = [],[]
            native = trial(scene,"stress","damped",seeds[0],events=events)
            emulated = trial(scene,"stress","damped",seeds[0],events=other,library=boot_arm(damped=True))
            idx = rows.index(native[0])
            require(native==emulated and native[1]==traces[idx] and events==other and events,
                    "different sensor trajectory, trial or controller traffic on replay")
            report["arm_replay"] = dict(identical=True,events=len(events),seed=seeds[0],
                                        mode="stress",controller="damped")
        checks = [
            ("큰 지연 조건 · 출력 형식",f"12종 · {result['applied']}개 목표 적용 · 시드 {seeds[0]}"),
            ("제어 주기와 센서 시각",f"20 ms 제어 · RGB-D {result['sensor_frames']['rgbd']}장 · 라이다 {result['sensor_frames']['lidar']}회"),
            ("무부하 정지 확인",f"STOP 응답 이후 {result['stop_confirm_ms']} ms · 실제 로봇의 정지 시간은 미측정"),
            ("지연 대응 제어기",f"동일 조건 비교 {len(rows)//2}회 · 원래 설정의 보호 정지는 비교표 참조"),
        ]
        if report["arm_replay"]:
            checks.append(("Cortex-M4 에뮬레이터",f"통신 기록 {len(events):,}건 일치"))
        replay = dict(checks=[dict(name=k,detail=v,passed=True) for k,v in checks],
                      origin_ms=result["origin_ms"],profile_crc32=profile.crc32,
                      axis_names=[a.name for a in profile.axes[:14]]+["base_vx","base_vy","base_yaw_rate","lift"])
        save(directory,report,traces,replay,frames)
    for mode,group in summary.items():
        for name,s in group.items():
            print(f"{mode} · {name} · 리프트 RMS 중앙값 {s['lift_rms_mm_median']:.3f} mm · "
                  f"추종 보호 정지 {s['tracking_faults']}/{s['trials']}")
    print("PASS · 가상 시험 완료 · 기존 제어기와 실물 잠금 유지")
    print(OUT/"comparison.html",OUT/"replay.html",OUT/"report.json",sep="\n")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--full",action="store_true",help="also run the entire previous system suite")
    cli.add_argument("--quick",action="store_true",help="use only the first paired seed")
    cli.add_argument("--host-only",action="store_true",help="skip ARM cross-build and emulation")
    cli.add_argument("--fetch",action="store_true",help="fetch missing pinned CAD")
    cli.add_argument("--workers",type=int,default=4,help="parallel MuJoCo workers, 1..16")
    args = cli.parse_args()
    if not 1<=args.workers<=16:
        cli.error("choose between 1 and 16 workers")
    run(args)


if __name__=="__main__":
    main()
