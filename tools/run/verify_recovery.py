#!/usr/bin/env python3
"""STEP 3 · guarded recovery on the offline G474RE, Orin and compliant ParaFlex bench."""
from __future__ import annotations

import argparse
import gzip
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/"output/recovery"
sys.path[:0] = list(map(str,(ROOT,ROOT/"build/physics_deps",ROOT/"build/sil_deps",
                             ROOT/"ros2_ws/src/so101_arm_bridge",ROOT/"ros2_ws/src/home_robot_tasks")))
os.environ.setdefault("MUJOCO_GL","egl")
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = "1"


def regressions(args):
    subprocess.run([sys.executable,"-B","tools/run/verify_executor.py"]
                   + (["--host-only"] if args.host_only else [])
                   + (["--fetch"] if args.fetch else []),cwd=ROOT,check=True)
    env = {**os.environ,"PYTHONPATH":os.pathsep.join(sys.path),
           "PYTEST_DISABLE_PLUGIN_AUTOLOAD":"1","PYTEST_ADDOPTS":""}
    result = subprocess.run([sys.executable,"-B","-m","pytest","-p","no:cacheprovider","-q",
                             "-c","config/pytest.ini","--rootdir=.","--color=no",
                             *(f"tests/test_recovery_{name}.py" for name in
                               ("policy","executor","replay","bench"))],env=env,cwd=ROOT,
                            stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    print(result.stdout,flush=True)
    result.check_returncode()
    step2 = json.loads((ROOT/"output/executor/report.json").read_text())
    step2["tests"]["recovery"] = result.stdout.strip().splitlines()[-1].split(" in ")[0]
    return step2


def save(folder,report,traces):
    from tools.lib.recovery_replay import write_replay
    # Put the paired HF pilot cases first, including both success and loss.
    display = sorted(traces,key=lambda p:not p["name"].startswith("40 g · HF"))
    write_replay(folder/"replay.html",display)
    compact = json.dumps(traces,ensure_ascii=False,allow_nan=False,separators=(",",":"))
    (folder/"traces.json.gz").write_bytes(gzip.compress(compact.encode(),compresslevel=6,mtime=0))
    (folder/"report.json").write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+"\n",
                                      encoding="utf-8")
    for file in ("traces.json.gz","replay.html","report.json"):
        (folder/file).replace(OUT/file)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--host-only",action="store_true",help="skip ARM cross-build and emulation")
    cli.add_argument("--fetch",action="store_true",help="fetch missing pinned CAD")
    cli.add_argument("--workers",type=int,default=8,help="concurrent MuJoCo processes (1 to 16)")
    args = cli.parse_args()
    if not 1<=args.workers<=16:
        cli.error("workers must be 1 to 16")
    from so101_arm_bridge.hardware_profile import load_profile
    from tools.lib import recovery_bench
    from tools.lib.physics_scene import PROFILE
    from tools.lib.upgrade_trials import prepare_upgrade
    from tools.lib.whole_body_validation import require
    from tools.run.verify_runtime import boot_arm

    profile = load_profile(PROFILE)
    require(not profile.calibrated and not profile.motion_enabled,"simulation profile required")
    print("STEP 3 · 1/3 · STEP 1과 2, 복구 규칙·실행기·채점 회귀 시험",flush=True)
    previous = regressions(args)
    library = ROOT/"build/sil/libwhole_body_sil.so"
    OUT.mkdir(exist_ok=True,parents=True)
    report = dict(simulation_only=True,hardware_connected=False,learned_weights=False,
                  profile_crc32=profile.crc32,tests=previous["tests"],arm_cases=None,
                  clock="virtual",arm_replay_equal=None,terminal_window_ms=500,
                  script_end_ms=9600,measurement_period_ms=20)
    with TemporaryDirectory(dir=OUT) as tmp:
        folder = Path(tmp)
        model = folder/"model"
        model.mkdir()
        _,report["geometry"] = prepare_upgrade(profile,model)
        print("STEP 3 · 2/3 · STEP 2 즉시 정지와 규칙 복구의 동일 조건 비교",flush=True)
        results,traces = recovery_bench.run(library,model/"scene.xml",workers=args.workers)
        report.update(results)
        report["acceptance"] = recovery_bench.check(results,previous["physics"])
        if not args.host_only:
            print("STEP 3 · 3/3 · 실제 C 경로와 Cortex-M4 에뮬레이터 대조",flush=True)
            arm = recovery_bench.compare_arm(library,boot_arm(),model/"scene.xml")
            report["arm_cases"],report["arm_replay_equal"] = arm,True
            print(f"  PASS · 복구 통신 기록 {sum(r['events'] for r in arm):,}건과 판정 일치")
        else:
            print("STEP 3 · 3/3 · ARM 생략")
        save(folder,report,traces)
    print("PASS · 입력 동등성, 정지 및 복구 제어 계약 검증")
    for name,group in results["groups"].items():
        b,r = group["baseline"],group["recovery"]
        print(f"{name} · {r['trials']}쌍 중 최종 지지·분리·정지 "
              f"{b['supported_clear_stopped']} → {r['supported_clear_stopped']}건"
              f" · 규칙 실행 중 운반 구간 파지 상실 {r['lost_during_carry']}건")
    print("실물 구동 잠금 유지 · 분리 확인과 자동 재파지 미승인")
    print(OUT/"report.json",OUT/"replay.html",sep="\n")


if __name__=="__main__":
    main()
