#!/usr/bin/env python3
"""Offline 18-motor TLM1 acceptance, cross-build comparison and stop diagnostics."""
from __future__ import annotations

import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/"output/feedback"
sys.path[:0] = list(map(str, (ROOT,ROOT/"build/physics_deps",ROOT/"build/sil_deps",
                             ROOT/"ros2_ws/src/so101_arm_bridge",ROOT/"ros2_ws/src/home_robot_tasks")))
os.environ.setdefault("MUJOCO_GL","egl")
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = "1"


def save(folder, report):
    episode = report["validation"]["episode"]
    with (folder/"motor_trace.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow("t_ms,sweep,bus,id,age_us,position,speed,load,current,voltage_v,temp_c,status,moving,code".split(","))
        for sample in episode.pop("trace"):
            for axis in sample["axes"]:
                w.writerow([sample["t_ms"],sample["sweep"],*axis])
    for case in report["validation"]["physical"]:
        name = "loss" if case["dropped"] else "carry"
        with (folder/(name+".csv")).open("w",newline="") as f:
            w = csv.writer(f)
            w.writerow("t_ms,sample_ms,q6,q2,q3,q4,i6,i2,i3,i4,estimate,block_rise_mm,min_contact_n".split(","))
            w.writerows(case.pop("trace"))
    (folder/"report.json").write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+"\n")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--host-only",action="store_true",help="omit Cortex-M4 replay")
    cli.add_argument("--fetch",action="store_true",help="fetch missing pinned model sources")
    args = cli.parse_args()
    from so101_arm_bridge.hardware_profile import load_profile
    from tools.lib import feedback_budget, feedback_postflight, feedback_validation
    from tools.lib.physics_scene import PROFILE, LAYOUT
    from tools.lib.upgrade_trials import prepare_upgrade
    from tools.lib.whole_body_validation import require
    from tools.run.verify_runtime import boot_arm
    print("1/5 · 기존 제어 경로, 교차 빌드와 회귀 시험",flush=True)
    subprocess.run([sys.executable,"-B","tools/run/verify_runtime.py"]+
                   (["--host-only"] if args.host_only else []),cwd=ROOT,check=True)
    if args.fetch:
        from tools.lib import elbow_assets, paraflex_assets
        elbow_assets.fetch()
        paraflex_assets.fetch()
    env = {**os.environ,"PYTHONPATH":os.pathsep.join(sys.path),
           "PYTEST_DISABLE_PLUGIN_AUTOLOAD":"1","PYTEST_ADDOPTS":""}
    suite = ["motor_feedback","feedback_budget","feedback_timing","feedback_postflight",
             "register_safety","grasp_observer","elbow_paraflex","upgrade_calibration",
             "upgrade_ik","calibration_observations"]
    tests = subprocess.run([sys.executable,"-B","-m","pytest","-p","no:cacheprovider","-q",
                            "-c","config/pytest.ini","--rootdir=.",
                            *(f"tests/test_{name}.py" for name in suite)],
                           env=env,cwd=ROOT,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    print(tests.stdout,flush=True)
    tests.check_returncode()
    profile = load_profile(PROFILE)
    require(not profile.motion_enabled and not profile.calibrated,"simulation-only profile required")
    lib = ROOT/"build/sil/libwhole_body_sil.so"
    print("2/5 · 전송 시간 예산과 응답 지연 경계",flush=True)
    budget = feedback_budget.calculate(profile)
    require(budget["fits"] and not feedback_budget.calculate(profile,answer_delay_us=601)["fits"],
            "unexpected servo slot deadline")
    report = dict(simulation_only=True, hardware_connected=False, motion_enabled=False,
                  profile_crc32=profile.crc32, budget=budget,arm_replay_equal=None,
                  integration_tests=tests.stdout.strip().splitlines()[-1])
    OUT.mkdir(exist_ok=True,parents=True)
    with TemporaryDirectory(dir=OUT) as tmp:
        folder = Path(tmp)
        scene_dir = folder/"model"
        scene_dir.mkdir()
        _,report["geometry"] = prepare_upgrade(profile,scene_dir)
        print("3/5 · 18모터 읽기, 지연, 고장 주입 및 MuJoCo 파지",flush=True)
        host,events = feedback_validation.validate(profile,lib,LAYOUT,scene_dir/"scene.xml")
        report["validation"] = host
        print("4/5 · Cortex-M4 바이트 대조",flush=True)
        if not args.host_only:
            arm,arm_events = feedback_validation.validate(profile,boot_arm(),LAYOUT,scene_dir/"scene.xml")
            require(arm==host and events==arm_events,"host and Cortex-M4 register paths disagree")
            report["arm_replay_equal"] = True
            print(f"  PASS · {len(events):,}개 통신 기록과 측정·판정 결과 일치",flush=True)
        else:
            print("  SKIP · 호스트 전용 실행",flush=True)
        print("5/5 · 이전 예외 9건 재현, 접촉 대조 9건, 새 피드백 재시험 9건",flush=True)
        report["legacy_postflight"] = feedback_postflight.run(lib,folder)
        report["register_postflight"] = feedback_postflight.repeat_registers(lib,scene_dir/"scene.xml")
        report["loaded_stop_confirmed_200ms"] = host["physical"][0]["stop_200ms"]
        report["acceptance"] = dict(feedback_transport=True,hardware_release=False,
                                    postflight_clean=not report["register_postflight"]["tracking_faults"]
                                    and report["register_postflight"]["sustained_200_to_1000ms"]==9)
        save(folder,report)
        for name in ("motor_trace.csv","carry.csv","loss.csv","report.json"):
            (folder/name).replace(OUT/name)
    print(f"PASS · 피드백 경로 검증 · 모터 오류 주입 {len(host['faults']['axis_faults'])}건")
    if not report["loaded_stop_confirmed_200ms"]:
        print("주의 · 하중 유지 시험에서 200 ms 후 정지 미확인. 실물 구동 불가.")
    post = report["register_postflight"]
    print(f"후속 동작 9건 · 추종 오류 {post['tracking_faults']}건 · 200 ms 정지 미확인 {post['unconfirmed_at_200ms']}건")
    print(OUT/"report.json")


if __name__=="__main__":
    main()
