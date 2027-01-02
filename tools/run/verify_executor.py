#!/usr/bin/env python3
"""STEP 2 · offline policy execution, Cortex-M4 equivalence and stop outcomes."""
from __future__ import annotations

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/"output/executor"
sys.path[:0] = list(map(str,(ROOT,ROOT/"build/physics_deps",ROOT/"build/sil_deps",
                             ROOT/"ros2_ws/src/so101_arm_bridge",ROOT/"ros2_ws/src/home_robot_tasks")))
os.environ.setdefault("MUJOCO_GL","egl")
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = "1"


def suites(args):
    subprocess.run([sys.executable,"-B","tools/run/verify_feedback.py"]
                   + (["--host-only"] if args.host_only else [])
                   + (["--fetch"] if args.fetch else []),cwd=ROOT,check=True)
    env = {**os.environ,"PYTHONPATH":os.pathsep.join(sys.path),
           "PYTEST_DISABLE_PLUGIN_AUTOLOAD":"1","PYTEST_ADDOPTS":""}
    names = ("action_adapter","motion_limits","policy_executor","executor_guards","executor_physics")
    result = subprocess.run([sys.executable,"-B","-m","pytest","-p","no:cacheprovider","-q",
                             "-c","config/pytest.ini","--rootdir=.","--color=no",
                             *(f"tests/test_{n}.py" for n in names)],env=env,cwd=ROOT,
                            stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    print(result.stdout,flush=True)
    result.check_returncode()
    runtime = json.loads((ROOT/"output/runtime/report.json").read_text())
    feedback = json.loads((ROOT/"output/feedback/report.json").read_text())
    return dict(runtime=runtime["builds"]["pytest"].split(" in ")[0],
                feedback=feedback["integration_tests"].split(" in ")[0],
                executor=result.stdout.strip().splitlines()[-1].split(" in ")[0],
                native=runtime["builds"]["host"],legacy=runtime["builds"]["legacy"])


def save(folder,report,profile):
    from tools.lib.runtime_replay import write_replay

    def write(name,data):
        (folder/name).write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+"\n",
                                 encoding="utf-8")
    bench = report["physics"]
    normal,guarded = bench["normal_lift"],bench["guarded"]
    runs = report["execution"]
    timed = runs["timed"]
    checks = [
        dict(name="지연을 모사한 18축 명령",passed=True,
             detail=f"9개 형식 · {timed['applied']}개 적용 · 가장 오래된 모터 값 {timed['oldest_us']/1000:.1f} ms"),
        dict(name="정책 교체와 중단",passed=True,
             detail=f"보내기 전 목표 {timed['replaced_unsent']}개 교체 · 예외 {len(runs['interruptions'])}종 확인"),
        dict(name="무부하 정지",passed=timed["stop_state"]=="STOPPED",
             detail=f"{timed['confirmed_after_ms']} ms 후 확인 · 정지 구간 점선은 마지막 적용 목표"),
        dict(name="파지 경보 후 잔여 명령 취소",passed=report["acceptance"]["alert_cancellation"],
             detail=f"별도 MuJoCo 시험 · 선택한 {guarded['trials']}건 중 재접촉 {guarded['post_carry_contacts']}건, 파지 상실 {guarded['dropped']}건"),
        dict(name="40 g 하중 유지 중 1초 시점 정지",passed=report["acceptance"]["loaded_stop_1000ms"],
             detail=f"별도 MuJoCo 시험 · {normal['supervisor_at_1000ms']} · 실물 구동 잠금"),
        dict(name="TPU 95A HF 마찰 급락 후 물체와 분리",
             passed=not report["acceptance"]["hf_sudden_contact_after_4700ms"],
             detail=f"별도 40 g 시험 · 두 강성 중 {report['acceptance']['hf_sudden_contact_after_4700ms']}개에서 4.7초 이후 접촉 관측"),
    ]
    if report["arm_replay_equal"] is not None:
        checks.insert(1,dict(name="Cortex-M4 에뮬레이터 대조",passed=report["arm_replay_equal"],
                             detail=f"통신 기록 {runs['communication_records']:,}건과 실행 판정 비교"))
    names = [a.name for a in profile.axes[:14]]+["base_vx","base_vy","base_yaw_rate","lift"]
    write_replay(folder/"replay.html",dict(profile_crc32=profile.crc32,axis_names=names,
                                           checks=checks,trace=timed["trace"]))
    write("traces.json",{key:{field:runs[key].pop(field) for field in ("trace","events")}
                         for key in ("immediate","timed")})
    write("report.json",report)
    for name in ("replay.html","traces.json","report.json"):
        (folder/name).replace(OUT/name)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--host-only",action="store_true",help="omit Cortex-M4 emulation")
    cli.add_argument("--fetch",action="store_true",help="fetch missing pinned model sources")
    args = cli.parse_args()
    from so101_arm_bridge.hardware_profile import load_profile
    from tools.lib import executor_physics, executor_validation
    from tools.lib.physics_scene import PROFILE, LAYOUT
    from tools.lib.upgrade_trials import prepare_upgrade
    from tools.lib.whole_body_validation import require
    from tools.run.verify_runtime import boot_arm

    print("STEP 2 · 1/4 · 기존 제어기, STEP 1, 정책 인터페이스와 중단 회귀 시험",flush=True)
    tests = suites(args)
    profile = load_profile(PROFILE)
    require(not profile.calibrated and not profile.motion_enabled,"simulation-only profile required")
    lib = ROOT/"build/sil/libwhole_body_sil.so"
    print("STEP 2 · 2/4 · 정책 교체, 지연, 중단과 새 세션 검사",flush=True)
    host,events = executor_validation.run(profile,lib,LAYOUT)
    report = dict(simulation_only=True,hardware_connected=False,motion_enabled=False,
                  learned_weights=False,clock="virtual",tests=tests,profile_crc32=profile.crc32,
                  arm_replay_equal=None,execution=host,
                  communication_types=dict(Counter(e[0] for e in events)))
    if not args.host_only:
        print("STEP 2 · 3/4 · PC와 Cortex-M4 통신 및 판정 대조",flush=True)
        arm,arm_events = executor_validation.run(profile,boot_arm(),LAYOUT)
        require(arm==host and events==arm_events,"PC and Cortex-M4 disagree")
        report["arm_replay_equal"] = True
        print(f"  PASS · 통신 기록 {len(events):,}건 일치",flush=True)
    else:
        print("STEP 2 · 3/4 · 호스트 전용 실행으로 ARM 비교 생략",flush=True)
    print("STEP 2 · 4/4 · MuJoCo 대조 9쌍, 정상 파지 1건, TPU 95A HF 민감도 4건",flush=True)
    OUT.mkdir(exist_ok=True,parents=True)
    with TemporaryDirectory(dir=OUT) as tmp:
        folder = Path(tmp)
        scene = folder/"model"
        scene.mkdir()
        _,report["geometry"] = prepare_upgrade(profile,scene)
        bench = executor_physics.run(lib,scene/"scene.xml")
        report["physics"] = bench
        passive,guarded = bench["passive"],bench["guarded"]
        normal = bench["normal_lift"]
        require(bench["identical_prefix_pairs"]==passive["trials"]==guarded["trials"]==9
                and passive["alerts"]==passive["descent"]==passive["dropped"]==9
                and passive["post_carry_contacts"]==passive["recontacts_after_alert"]==9,
                "selected failures were not reproduced in the control arm")
        cancelled = (guarded["alerts"]==9 and not guarded["descent"] and
                     not guarded["post_carry_contacts"] and not guarded["recontacts_after_alert"]
                     and not guarded["tracking_faults"])
        require(cancelled,"guard did not prevent secondary motion")
        hf = bench["hf_sensitivity"]
        require(all(set(cases)=={"dry","sudden"} for cases in hf.values()),"incomplete HF tests")
        report["acceptance"] = dict(policy_execution=True,alert_cancellation=cancelled,
            hf_sudden_contact_after_4700ms=sum(c["sudden"]["post_carry_contact_windows"]>0 for c in hf.values()),
            drop_prevented_in_all_selected_cases=not guarded["dropped"],
            loaded_stop_1000ms=normal["supervisor_at_1000ms"]=="STOPPED",
            hardware_release=False)
        save(folder,report,profile)
    print(f"PASS · 지연 포함 {host['timed']['applied']}개 목표 적용 · 이전 예외 9건의 재접촉 "
          f"{passive['post_carry_contacts']} → {guarded['post_carry_contacts']}건")
    print(f"주의 · 경보 후에도 파지 상실 {guarded['dropped']}건 · 200 ms 정지 미확인 "
          f"{guarded['unconfirmed_200ms']}건 · 40 g 하중 1초 판정 {normal['supervisor_at_1000ms']}")
    print(f"TPU 95A HF · 마찰 급락 2건 중 4.7초 이후 접촉 "
          f"{report['acceptance']['hf_sudden_contact_after_4700ms']}건 · 실물 구동 잠금")
    print(OUT/"report.json",OUT/"replay.html",sep="\n")


if __name__=="__main__":
    main()
