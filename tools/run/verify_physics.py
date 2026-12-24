#!/usr/bin/env python3
"""Build and validate the upgraded mobile robot in MuJoCo. No device access."""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
from zipfile import ZipFile, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parents[2]
EXTRA = [ROOT, ROOT/"build/physics_deps", ROOT/"build/sil_deps",
         ROOT/"ros2_ws/src/so101_arm_bridge", ROOT/"ros2_ws/src/home_robot_tasks"]
sys.path[:0] = list(map(str, EXTRA))
os.environ.setdefault("MUJOCO_GL", "egl")
OUT = ROOT/"output/physics"


def pack(folder):
    """Include both descriptions, the visual assets and their source notices."""
    sources = ROOT/"config/home_assistant/official_sources"
    with ZipFile(folder/"robot_models.zip", "w", compression=ZIP_DEFLATED) as archive:
        for name in ("scene.xml", "robot.urdf", "report.json"):
            archive.write(folder/name, name)
        for obj in sorted((folder/"meshes").glob("*.obj")):
            archive.write(obj, "meshes/"+obj.name)
        for path, name in (
            (sources/"LICENSE","LICENSE-APACHE-2.0"),
            (ROOT/"tools/diagnostics/s2_viewer/README.md","MESH_SOURCES.md"),
            (ROOT/"config/robot/physics_fixture.json","physics_fixture.json"),
            (ROOT/"docs/WHOLE_BODY_PHYSICS.md","README.md"),
        ):
            archive.write(path,name)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--through", type=int, choices=range(1,5), default=4,
                     help="1 SIL, 2 robot model, 3 whole-body motion, 4 contact experiments")
    cli.add_argument("--host-only",action="store_true",help="skip ARM compilation and execution")
    cli.add_argument("--no-video",action="store_true",help="skip EGL and FFmpeg export")
    args=cli.parse_args()
    python=[sys.executable,"-B"]
    print("[1/4] 기존 제어기와 통신 검증",flush=True)
    subprocess.run([*python,"tools/run/verify_runtime.py"]+(["--host-only"] if args.host_only else []),
                   cwd=ROOT,check=True)
    if args.through==1:
        return
    print("[2/4] MJCF·URDF 생성, 양팔 좌표와 관절 한계·충돌 검증",flush=True)
    import mujoco
    from so101_arm_bridge.hardware_profile import load_profile
    from tools.lib.physics_scene import PROFILE
    from tools.lib.physics_validation import (
        prepare, check_boundaries, check_motion, contact_checks, sensitivity, save,
    )
    profile=load_profile(PROFILE)
    library=ROOT/"build/sil/libwhole_body_sil.so"
    model, geometry=prepare(OUT,profile)
    report=dict(mujoco=mujoco.__version__, profile_crc32=profile.crc32,
                hardware_connected=False, calibrated=False, learned_weights=False,
                step_ms=1000*model.opt.timestep, model=geometry,
                limits=check_boundaries(profile,model))
    print("  PASS · 좌우 TCP 6건, 상하한 24건, 의도한 양팔 충돌 검출",flush=True)
    # Preserve any externally installed, isolated dependencies for test workers.
    paths = [*map(str, EXTRA)]
    if os.environ.get("PYTHONPATH"):
        paths.append(os.environ["PYTHONPATH"])
    env={**os.environ,"PYTHONPATH":os.pathsep.join(paths),
         "PYTEST_DISABLE_PLUGIN_AUTOLOAD":"1","PYTEST_ADDOPTS":""}
    subprocess.run([*python,"-m","pytest","-p","no:cacheprovider","-q","-c","config/pytest.ini",
                    "--rootdir=.","tests/test_whole_body_physics.py"],env=env,cwd=ROOT,check=True)
    if args.through==2:
        return
    print("[3/4] 18개 제어값과 세 가지 정책 형식의 동적 추종 검증",flush=True)
    report["motion"],motion=check_motion(profile,library,model)
    save(OUT/"whole_body.json",motion)
    print(f"  PASS · 400개 명령, 관절 최대 오차 {report['motion']['peak_joint_error_rad']*1000:.2f} mrad")
    if args.through==3:
        return
    print("[4/4] 파지·이송·놓기, 열린 그리퍼 대조 시험 및 마찰·질량 비교",flush=True)
    image=None
    if not args.host_only:
        from tools.lib.arm_sil import ArmImage
        image=ArmImage(ROOT/"build/sil_arm/g474re_sil.elf")
    contact=contact_checks(profile,library,model,OUT,image)
    report["contact"]=contact
    result=contact["nominal"]
    print(f"  PASS · 블록 상승 {result['peak_rise_mm']:.1f} mm, 횡이동 {result['shift_y_mm']:.1f} mm")
    print("  PASS · 열린 그리퍼 대조 시험" + (" 및 Cortex-M4 재실행 비교" if image else ""))
    report["sensitivity"]=sensitivity(profile,library,OUT)
    for row in report["sensitivity"]:
        outcome="이송 성공" if row["transfer"] else "이송 실패"
        print(f"  {row['grams']:3d} g   μ={row['friction']:.1f}   {outcome}   최대 상승 {row['peak_rise_mm']:.1f} mm")
    report["video_rendered"]=False
    save(OUT/"report.json",report)
    if not args.no_video:
        print("  두 시점 영상 렌더링",flush=True)
        if not shutil.which("ffmpeg"):
            raise RuntimeError("ffmpeg required for video · use --no-video for numeric checks")
        from tools.lib.physics_video import render_video, render_comparison
        render_video(OUT)
        render_comparison(OUT)
        report["video_rendered"]=True
        save(OUT/"report.json",report)
    pack(OUT)
    print(f"PASS · 기준 시험 완료 · 민감도 비교 결과는 개별 기록\n{OUT}")


if __name__=="__main__":
    try:
        main()
    except (OSError,ModuleNotFoundError,RuntimeError,ValueError,subprocess.CalledProcessError) as exc:
        sys.exit(f"FAIL · {exc}")
