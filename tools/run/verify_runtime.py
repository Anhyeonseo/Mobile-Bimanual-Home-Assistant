#!/usr/bin/env python3
"""Build and exercise the whole-body stack offline, without any device access."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "ros2_ws/src/so101_arm_bridge"),
                str(ROOT / "ros2_ws/src/home_robot_tasks")]
from tools.lib.sil_build import ControllerMode

TESTS = (
    "device_inventory", "unified_commissioning", "stream_protocol_v2_contract",
    "bimanual_stream_adapter", "unified_arm_adapter", "hardware_profile",
    "policy_runtime", "runtime_replay", "whole_body_sil", "actuator_protocol",
    "stm32_buffered_apply_lateness_contract", "stm32_link_check", "stm32_main_loop_blocking_budget",
    "stm32_servo_bus_recovery_contract", "stm32_servo_uart_circular_dma_contract",
    "stm32_torque_limit_contract", "stream_bulk_receive", "stream_timing_diagnostics",
    "stream_write_confirmation",
)
OUTPUT = ROOT / "output/runtime"
TOOLCHAIN = ROOT / "firmware/stm32_g474_single_arm/cmake/arm-none-eabi.cmake"


def run(*cmd):
    result = subprocess.run(cmd, cwd=ROOT, text=True, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, env={**os.environ,
                            "PYTHONDONTWRITEBYTECODE": "1", "PYTEST_DISABLE_PLUGIN_AUTOLOAD": "1",
                            "PYTEST_ADDOPTS": ""})
    if result.returncode:
        print(result.stdout, file=sys.stderr)
        raise RuntimeError(f"exit {result.returncode} · {' '.join(map(str, cmd))}")
    return result.stdout.strip()


def build(source, directory, *, arm=False, damped=False, parity=False):
    options = [f"-DCMAKE_TOOLCHAIN_FILE={TOOLCHAIN}"] if arm else []
    if source=="whole_body_sil":
        options.append("-DWB_PARITY="+("ON" if parity else "OFF"))
        options.append("-DWB_DAMPED_LIFT="+("ON" if damped else "OFF"))
    run("cmake", "-S", "firmware/" + source, "-B", directory, *options)
    run("cmake", "--build", directory, "--parallel", "4")
    if arm:
        elf = directory / "g474re_sil.elf"
        if "ARM" not in run("arm-none-eabi-readelf", "-h", elf):
            raise RuntimeError("Unexpected target machine")
        return run("arm-none-eabi-size", elf).replace(str(elf), elf.name)
    result = run("ctest", "--test-dir", directory, "--output-on-failure", "--no-tests=error")
    return next(line for line in result.splitlines() if "100% tests passed" in line)


def build_sil(mode="standard", *, arm=False):
    variant = ControllerMode(mode)
    return build("whole_body_sil", variant.directory(arm=arm), arm=arm,
                 damped=variant.damped, parity=variant.parity)


def boot_arm(*, damped=False, parity=False):
    sys.path.insert(0, str(ROOT / "build/sil_deps"))
    try:
        from tools.lib.arm_sil import ArmImage
    except ModuleNotFoundError as exc:
        raise RuntimeError("ARM 에뮬레이터 설치 명령 · python3 -m pip install "
                           "--target build/sil_deps -r requirements/whole-body-sil.txt "
                           "또는 --host-only 옵션을 사용하세요") from exc
    mode = ControllerMode.STANDARD
    if parity:
        mode = ControllerMode.PARITY
    elif damped:
        mode = ControllerMode.DAMPED
    return ArmImage(mode.image)


def acceptance(builds, image):
    from so101_arm_bridge.hardware_profile import load_profile
    from tools.lib.runtime_replay import write_replay
    from tools.lib.whole_body_validation import validate

    profile = load_profile(ROOT / "config/robot/g474_orin.json")
    geometry = ROOT / "config/home_assistant/s4_base.nominal.json"
    native_events = []
    report = validate(profile, ControllerMode.STANDARD.library, geometry,
                      events=native_events)
    if image is not None:
        arm_events = []
        emulated = validate(profile, image, geometry, events=arm_events)
        same_bytes = native_events == arm_events
        match = same_bytes and report == emulated and all(c["passed"] for c in emulated["checks"])
        report["transport"] = dict(identical=same_bytes, events=len(native_events),
                                   sts_cycles=sum(e[0] == "sts" for e in native_events))
        detail = (f"{len(report['trace'])}개 표본 · 통신 기록 {len(native_events):,}건 일치" if match
                  else "결과 불일치 또는 시험 실패 · report.json의 arm_checks 확인")
        report["checks"].append(dict(name="PC와 Cortex-M4 에뮬레이터 비교",
                                     passed=match, detail=detail))
        report["arm_checks"] = emulated["checks"]
        if not match:
            report["arm_trace"] = emulated["trace"]
    report.update(builds=builds, clock="virtual", tick_ms=5, action_ms=20,
                  cortex_m4_emulated=image is not None, board_executed=False)
    for check in report["checks"]:
        print("  ", "PASS" if check["passed"] else "FAIL", check["name"], "·", check["detail"])
    OUTPUT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=OUTPUT) as temp:
        path = Path(temp) / "report.json"
        path.write_text(json.dumps(report, ensure_ascii=False, allow_nan=False,
                                   separators=(",", ":")) + "\n", encoding="utf-8")
        replay = Path(temp) / "replay.html"
        write_replay(replay, json.loads(path.read_text(encoding="utf-8")))
        path.replace(OUTPUT / path.name)
        replay.replace(OUTPUT / replay.name)
    print(OUTPUT / "report.json", OUTPUT / "replay.html", sep="\n")
    if not report["checks"] or not all(c["passed"] for c in report["checks"]):
        raise RuntimeError("통합 시험 실패 · 위의 실패 항목을 확인하세요")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--through", type=int, choices=range(1, 5), default=4,
                        help="마지막 실행 단계 (1 프로필, 2 빌드, 3 회귀, 4 통합)")
    parser.add_argument("--host-only", action="store_true", help="ARM 교차 빌드 생략")
    args = parser.parse_args()
    print("[1/4] 모터 배치와 생성된 C 헤더 대조", flush=True)
    print(run(sys.executable, "tools/setup/generate_hardware_profile.py", "--check"))
    if args.through == 1:
        return
    print("[2/4] PC 제어기 자체 시험 및 STM32G474RE 링크 검사", flush=True)
    builds = {"host": build_sil(), "arm": None}
    print(builds["host"])
    image = None
    if not args.host_only:
        builds["arm"] = build_sil(arm=True)
        image = boot_arm()
        print("PASS · Cortex-M4 에뮬레이터에서 리셋 벡터와 C 자체 시험 실행")
    print(builds["arm"] or "SKIP · ARM 교차 빌드 생략")
    if args.through == 2:
        return
    print("[3/4] 기존 C 제어기 및 Python 계약·통합 회귀 시험", flush=True)
    builds["legacy"] = build("stm32_actuator", ROOT / "build/legacy")
    print(builds["legacy"])
    tests = run(sys.executable, "-B", "-m", "pytest", "-p", "no:cacheprovider",
                "-c", "config/pytest.ini", "--rootdir=.", "-q", "--color=no",
                *(f"tests/test_{name}.py" for name in TESTS))
    builds["pytest"] = tests.splitlines()[-1]
    print(builds["pytest"])
    if args.through == 3:
        return
    print("[4/4] 고장 주입과 전신 제어 리플레이", flush=True)
    acceptance(builds, image)
    print("PASS · 오프라인 검증 완료" + (" (호스트 전용)" if args.host_only else ""))


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, StopIteration) as exc:
        sys.exit(f"FAIL · {exc}")
