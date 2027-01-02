#!/usr/bin/env python3
"""Run the SO-101 elbow roll and compliant ParaFlex bench without device I/O."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
from zipfile import ZipFile, ZIP_DEFLATED

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/"output/upgrade"
sys.path[:0]=list(map(str,(ROOT,ROOT/"build/physics_deps",ROOT/"build/sil_deps",
                          ROOT/"ros2_ws/src/so101_arm_bridge",ROOT/"ros2_ws/src/home_robot_tasks")))
os.environ.setdefault("MUJOCO_GL","egl")


def pack(folder):
    with ZipFile(folder/"robot_models.zip","w",compression=ZIP_DEFLATED) as z:
        for name in ("scene.xml","neutral.xml","robot.urdf","report.json",
                     "observations.template.json","calibration_checks.json","fingertip_checks.json"):
            z.write(folder/name,name)
        for path in sorted((folder/"meshes").rglob("*")):
            if path.is_file():
                z.write(path,path.relative_to(folder))
        for path,name in (("config/home_assistant/official_sources/LICENSE","LICENSE-APACHE-2.0"),
                          ("tools/diagnostics/s2_viewer/README.md","MESH_SOURCES.md"),
                          ("config/robot/physics_fixture.json","physics_fixture.json"),
                          ("config/robot/g474_orin.json","g474_orin.json"),
                          ("config/robot/elbow_paraflex.calibration.json","elbow_paraflex.calibration.json"),
                          ("config/robot/elbow_paraflex.fingertips.json","elbow_paraflex.fingertips.json"),
                          ("data/g474-orin-sim/fingertip_anchors.json","fingertip_anchors.json"),
                          ("docs/ELBOW_CALIBRATION.md","ELBOW_CALIBRATION.md"),
                          ("docs/ELBOW_PARAFLEX.md","README.md")):
            z.write(ROOT/path,name)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--host-only",action="store_true",help="omit ARM emulation")
    cli.add_argument("--no-video",action="store_true",help="skip EGL and FFmpeg")
    cli.add_argument("--fetch",action="store_true",help="fetch missing pinned upstream assets")
    args=cli.parse_args()
    print("[1/5] 제어 소프트웨어와 버스 배치 검증",flush=True)
    subprocess.run([sys.executable,"-B","tools/run/verify_runtime.py"]+
                   (["--host-only"] if args.host_only else []),cwd=ROOT,check=True)

    import mujoco as mj
    from so101_arm_bridge.hardware_profile import load_profile
    from tools.lib import elbow_assets, paraflex_assets
    from tools.lib.elbow_check import verify_cad
    from tools.lib.upgrade_calibration import load_calibration
    from tools.lib.calibration_checks import verify_model
    from tools.lib.fingertip_checks import verify_fingertips
    from tools.lib.calibration_observations import template
    from tools.lib.physics_scene import FIXTURE,PROFILE
    from tools.lib.physics_validation import BENCH_ONLY, save
    from tools.lib.upgrade_trials import check_grasp, prepare_upgrade, sweep, trial, variants, wrist_trial
    from tools.lib.whole_body_validation import require

    print("[2/5] 조립 STL 대조, 양팔 12축과 손목 체결부, TPU 모델, 충돌 검증",flush=True)
    if args.fetch:
        elbow_assets.fetch()
        paraflex_assets.fetch()
    env={**os.environ,"PYTHONPATH":os.pathsep.join(sys.path),
         "PYTEST_DISABLE_PLUGIN_AUTOLOAD":"1","PYTEST_ADDOPTS":""}
    subprocess.run([sys.executable,"-B","-m","pytest","-p","no:cacheprovider","-q",
                    "-c","config/pytest.ini","--rootdir=.","tests/test_elbow_paraflex.py",
                    "tests/test_upgrade_calibration.py","tests/test_upgrade_ik.py",
                    "tests/test_calibration_observations.py","tests/test_fingertip_calibration.py"],
                   env=env,cwd=ROOT,check=True)
    profile=load_profile(PROFILE)
    lib=ROOT/"build/sil/libwhole_body_sil.so"
    model,geometry=prepare_upgrade(profile,OUT)
    calibration=verify_model(model)
    tips=verify_fingertips(model)
    save(OUT/"fingertip_checks.json",tips)
    calibration["fingertips"]={k:v for k,v in tips.items() if k!="samples"}
    print(f"  PASS · 손끝 좌표 {tips['site_checks']}건, 기존 시작 위치 {tips['positions_checked']}건과 "
          f"왼팔 목표 {tips['left_plan_goals_checked']}건 "
          f"재현 최대 오차 {tips['max_position_error_mm']:.4f} mm (모델 기준)",flush=True)
    save(OUT/"calibration_checks.json",calibration)
    save(OUT/"observations.template.json",template(load_calibration()))
    print(f"  PASS · 카메라 투영 {calibration['camera_projection_checks']}건, "
          f"양팔 순·역기구학 {calibration['arms_checked']}건",flush=True)
    spec=json.loads(FIXTURE.read_text())
    report=dict(hardware_connected=False,calibrated=False,motion_enabled=profile.motion_enabled,
                learned_weights=False,profile_crc32=profile.crc32,mujoco=mj.__version__,
                elbow_revision=elbow_assets.REVISION,paraflex_revision=paraflex_assets.REVISION,
                calibration={k:v for k,v in calibration.items() if k!="samples"},
                printing=spec["printing"],effective_mpa=7.,step_ms=1000*model.opt.timestep,
                geometry=geometry,cad=verify_cad(model),elbow_roll=sweep(profile,model))
    print("[3/5] 팔꿈치 롤, 손목 피치·롤, 전신 복합 동작",flush=True)
    movement,rows=wrist_trial(profile,lib,model)
    require(movement["excited_channels"]==18 and movement["stop_confirmed"]
            and set(movement["contacts"])==BENCH_ONLY,"whole-body sweep or stop failed")
    report["motion"]=movement
    save(OUT/"wrist.json",rows)

    print("[4/5] 파지와 열린 그리퍼 대조, 제어기 재실행 비교",flush=True)
    nominal,trace=trial(profile,lib,model)
    check_grasp(nominal,grip=True)
    negative,opened=trial(profile,lib,model,grip=False)
    check_grasp(negative,grip=False)
    report["contact"]=dict(nominal=nominal,open_control=negative,frames=len(trace),
                           duration_ms=trace[-1]["t_ms"],arm_replay_equal=None)
    if not args.host_only:
        from tools.lib.arm_sil import ArmImage
        image=ArmImage(ROOT/"build/sil_arm/g474re_sil.elf")
        metrics,repeated=trial(profile,image,model)
        require(metrics==nominal and repeated==trace,"PC and Cortex-M4 grasp traces disagree")
        report["contact"]["arm_replay_equal"]=True
        print(f"  PASS · PC와 Cortex-M4 에뮬레이터 {len(trace)}개 물리 표본 일치",flush=True)
    save(OUT/"trace.json",trace)
    save(OUT/"open.json",opened)
    print(f"  PASS · 상승 {nominal['peak_rise_mm']:.1f} mm, 횡이동 {nominal['shift_y_mm']:.1f} mm")
    print("[5/5] 유효 강성, 물체 질량과 마찰 변화 시험",flush=True)
    report["sensitivity"]=variants(profile,lib,OUT,nominal)
    for row in report["sensitivity"]:
        outcome="성공" if row["transfer"] else "실패"
        print(f"  {row['effective_mpa']:4.1f} MPa   {row['mass_g']:3d} g   μ={row['friction']:.1f}"
              f"   이송 {outcome}   최대 상승 {row['peak_rise_mm']:.1f} mm",flush=True)
    report["video_rendered"]=False
    save(OUT/"report.json",report)
    if not args.no_video:
        from tools.lib.upgrade_video import render_upgrade
        from tools.lib.physics_video import render_comparison
        print("  팔꿈치·손목, TPU 파지, 마찰 비교 영상 렌더링",flush=True)
        render_upgrade(OUT)
        render_comparison(OUT,grams=40,surface="TPU")
        report["video_rendered"]=True
        save(OUT/"report.json",report)
    pack(OUT)
    print(f"PASS · 기준 시험 완료 · 조건별 이송 실패는 별도 기록\n{OUT}")


if __name__=="__main__":
    try:
        main()
    except (OSError,ImportError,ValueError,RuntimeError,subprocess.CalledProcessError) as exc:
        sys.exit(f"FAIL · {exc}")
