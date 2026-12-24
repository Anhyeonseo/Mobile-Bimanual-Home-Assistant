#!/usr/bin/env python3
"""Verify the offline policy-to-servo system, including sensor and collision faults."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/"output/system"
sys.path[:0] = list(map(str,(ROOT,ROOT/"build/physics_deps",ROOT/"build/sil_deps",
                             ROOT/"ros2_ws/src/so101_arm_bridge",ROOT/"ros2_ws/src/home_robot_tasks")))
os.environ.setdefault("MUJOCO_GL","egl")
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = "1"


def regressions(args):
    flags = ["--host-only"] if args.host_only else []
    if args.system_only:
        subprocess.run([sys.executable,"-B","tools/run/verify_runtime.py","--through","2",*flags],
                       cwd=ROOT,check=True)
        if args.fetch:
            from tools.lib import elbow_assets, paraflex_assets
            elbow_assets.fetch()
            paraflex_assets.fetch()
        tests = {}
    else:
        subprocess.run([sys.executable,"-B","tools/run/verify_recovery.py","--workers",str(args.workers),
                        *flags,*(["--fetch"] if args.fetch else [])],cwd=ROOT,check=True)
        tests = json.loads((ROOT/"output/recovery/report.json").read_text())["tests"]
    env = {**os.environ,"PYTHONPATH":os.pathsep.join(sys.path),
           "PYTEST_DISABLE_PLUGIN_AUTOLOAD":"1","PYTEST_ADDOPTS":""}
    suites = ("robot_runtime","policy_worker","sim_collision","sim_sensors","system_replay","simulate_robot")
    out = subprocess.run([sys.executable,"-B","-m","pytest","-p","no:cacheprovider","-q",
                          "-c","config/pytest.ini","--rootdir=.","--color=no",
                          *(f"tests/test_{s}.py" for s in suites)],cwd=ROOT,env=env,text=True,
                         stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    print(out.stdout,flush=True)
    out.check_returncode()
    tests["system"] = out.stdout.strip().splitlines()[-1].split(" in ")[0]
    if not tests["system"].endswith(" passed") or "skipped" in tests["system"]:
        raise RuntimeError("expected all system tests to run")
    return tests


def verify(args):
    from so101_arm_bridge.hardware_profile import load_profile
    from tools.lib.sim_runtime import PROFILE
    from tools.lib.system_trials import scene_faults, stream, transport_faults
    from tools.lib.system_replay import capture, write_replay
    from tools.lib.system_soak import soak
    from tools.lib.upgrade_trials import prepare_upgrade
    from tools.lib.whole_body_validation import require
    from tools.run.verify_runtime import boot_arm

    profile = load_profile(PROFILE)
    require(not profile.calibrated and not profile.motion_enabled,"simulation profile required")
    print("[1/4] G474RE 빌드와 회귀 시험",flush=True)
    tests = regressions(args)
    report = dict(simulation_only=True,hardware_connected=False,hardware_release=False,
                  learned_weights=False,clock="virtual",profile_crc32=profile.crc32,tests=tests,
                  full_regression=not args.system_only,arm_replay=None,action_ms=20,
                  axis_names=[a.name for a in profile.axes[:14]]+["base_vx","base_vy","base_yaw_rate","lift"])
    print("[2/4] 가상 모터 · 정책 전환과 통신 장애",flush=True)
    native = []
    faults = report["transport_faults"] = transport_faults(events=native)
    fast,fast_trace,_ = stream("registers",events=native)
    report["registers"] = fast
    if not args.host_only:
        image,arm = boot_arm(),[]
        arm_faults = transport_faults(image,arm)
        a,b,_ = stream("registers",library=image,events=arm)
        require((faults,fast,fast_trace,native)==(arm_faults,a,b,arm),"Cortex-M4 mismatch")
        report["arm_replay"] = dict(identical=True,events=len(arm),backend="registers")
    print("[3/4] MuJoCo · 양팔과 작업대 충돌, RGB-D와 라이다, 12가지 정책 형식",flush=True)
    OUT.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory(dir=OUT) as tmp:
        directory = Path(tmp)
        model = directory/"model"
        model.mkdir()
        _,report["geometry"] = prepare_upgrade(profile,model)
        scene = model/"scene.xml"
        physics,trace,frames = stream("mujoco",scene=scene,capture=capture)
        report["mujoco"] = physics
        require(physics["formats"]==fast["formats"] and physics["applied"]==fast["applied"] and
                [f["command"] for f in fast_trace]==[f["command"] for f in trace],
                "different commands across backends")
        report["scene_faults"] = scene_faults(scene)
        print(f"[4/4] 가상 모터 {args.minutes}분 연속 운전 · 5/10/25/50 Hz",flush=True)
        result = report["soak"] = soak(args.minutes)
        counts = physics["sensor_frames"]
        checks = [
            ("정책 명령과 적용 확인",f"두 환경에서 12개 형식 · {physics['applied']}개 목표점 일치"),
            ("관측과 정지",f"RGB-D {counts['rgbd']}장 · 라이다 {counts['lidar']}회 · 무부하 정지 확인 {physics['stop_confirm_ms']} ms"),
            ("경로 재검사","양팔 간섭과 작업대 접촉 경로를 거부하고 앞선 명령 유지"),
            ("장애 주입","센서 2종 중단 · 모터 무응답 · 통신 지연과 누락 · 이전 정책 결과"),
            ("가상 모터 연속 시험",f"{result['minutes']}분 · {result['cycles']:,}주기 · 정책 교체 {result['switches']}회"),
        ]
        if report["arm_replay"]:
            checks.append(("Cortex-M4 에뮬레이터",f"가상 모터 통신 기록 {len(native):,}건 일치"))
        report["checks"] = [dict(name=k,detail=v,passed=True) for k,v in checks]
        write_replay(directory/"replay.html",dict(report,trace=trace,origin_ms=physics["origin_ms"]),frames)
        for name,data in (("traces",dict(registers=fast_trace,mujoco=trace)),("report",report)):
            (directory/(name+".json")).write_text(json.dumps(data,ensure_ascii=False,allow_nan=False,
                                                  indent=2 if name=="report" else None)+"\n",encoding="utf-8")
        for name in ("traces.json","replay.html","report.json"):
            (directory/name).replace(OUT/name)
    print("PASS · 가상 시스템 검증 완료 · 실물 구동 잠금 유지",tests["system"])
    print(OUT/"report.json",OUT/"replay.html",sep="\n")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--host-only",action="store_true",help="skip Cortex-M4 build and emulation")
    cli.add_argument("--system-only",action="store_true",help="build firmware and run only the new suites")
    cli.add_argument("--workers",type=int,default=8,help="parallel processes for the STEP 3 suite")
    cli.add_argument("--minutes",type=int,default=30,help="virtual soak duration from 1 to 120")
    cli.add_argument("--fetch",action="store_true",help="fetch missing pinned CAD")
    args = cli.parse_args()
    if not 1<=args.minutes<=120 or not 1<=args.workers<=16:
        cli.error("expected minutes in 1..120 and workers in 1..16")
    verify(args)


if __name__=="__main__":
    main()
