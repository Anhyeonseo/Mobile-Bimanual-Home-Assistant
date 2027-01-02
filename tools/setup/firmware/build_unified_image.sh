#!/usr/bin/env bash
# Rebuild the installed S4 unified 0x24930 image with a chosen mobile profile.
# 2026-12-02: with config/home_assistant/firmware-profiles/base-e13e22ff this
# reproduces wheel-thermal-d614c03a468f byte for byte; wheel-raw200 / -raw400
# differ only in the three wheel max_velocity_raw entries.
# Usage: build_unified_image.sh <profile dir> <new build dir>
set -euo pipefail
root="$(cd "$(dirname "$0")/../../.." && pwd)"
profile="$(cd "$1" && pwd)/mobile_profile.h"
build="$2"
test -f "$profile"; test ! -e "$build"
fw="$root/firmware/stm32_g474_single_arm"
cmake -S "$fw" -B "$build" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE="$fw/cmake/arm-none-eabi.cmake" -DACTUATOR_MOBILE_FIRST_ID=7 \
  -DBIMANUAL_GRIPPER_TERMINAL_SETTLE_CANDIDATE=ON -DS3_STATIONARY_PICK_CANDIDATE=ON -DS4_UNIFIED_CANDIDATE=ON \
  -DMOBILE_BOARD_PROFILE_HEADER="$profile" \
  -DS1_ARM_RANGE_PROFILE_HEADER="$fw/Core/Inc/generated_s1_arm_ranges.h" >/dev/null
cmake --build "$build" -j"$(nproc)" >/dev/null
sha256sum "$build/stm32_g474_single_arm.hex"
python3 "$root/tools/setup/firmware/profile_crc.py" "$build/stm32_g474_single_arm.elf"
