#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${ROOT}/.build"
mkdir -p "${BUILD_DIR}"

COMMON_FLAGS=(-std=c99 -O2 -I"${ROOT}" -Wall -Wextra -Werror -Wpedantic -Wshadow)
SANITIZER_FLAGS=(-fsanitize=address,undefined -fno-omit-frame-pointer)
TESTS=(
  test_tesla_can
  test_tesla_nag
  test_coop_steering
  test_hybrid_fsm
  test_host_isolation
  test_fault_injection
  test_firmware_bridge
  test_bxcan
  test_ambient
  test_speed_wheel
  test_black_panda
  test_settings_store
  test_relay_hal
)

echo "==> [1/7] Host GCC build & run (ASan + UBSan)"
for t in "${TESTS[@]}"; do
  gcc "${COMMON_FLAGS[@]}" "${SANITIZER_FLAGS[@]}" \
    "${ROOT}/tests/${t}.c" -o "${BUILD_DIR}/${t}_gcc" -lm
  "${BUILD_DIR}/${t}_gcc"
done
gcc "${COMMON_FLAGS[@]}" "${SANITIZER_FLAGS[@]}" -DFSD_BLACK_PANDA=1 \
  "${ROOT}/tests/test_firmware_bridge.c" -o "${BUILD_DIR}/test_firmware_bridge_black"
"${BUILD_DIR}/test_firmware_bridge_black"

if command -v clang >/dev/null 2>&1; then
  echo "==> [2/7] Host Clang strict check"
  for t in "${TESTS[@]}"; do
    clang "${COMMON_FLAGS[@]}" "${ROOT}/tests/${t}.c" -o "${BUILD_DIR}/${t}_clang" -lm
    "${BUILD_DIR}/${t}_clang"
  done
else
  echo "==> [2/7] Clang not found, skipping"
fi

if command -v arm-none-eabi-gcc >/dev/null 2>&1; then
  echo "==> [3/7] ARM Cortex-M4F (C3 Dos / STM32F4) cross-compile check"
  arm-none-eabi-gcc -std=c99 -O2 -I"${ROOT}" \
    -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
    -ffreestanding -Wall -Wextra -Werror -Wpedantic -Wshadow -Wdouble-promotion \
    -c "${ROOT}/tests/arm_compile_check.c" -o "${BUILD_DIR}/arm_m4f.o"

  echo "==> [4/7] ARM Cortex-M7 (C3X Tres / STM32H7) cross-compile check"
  arm-none-eabi-gcc -std=c99 -O2 -I"${ROOT}" \
    -mcpu=cortex-m7 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard \
    -ffreestanding -Wall -Wextra -Werror -Wpedantic -Wshadow -Wdouble-promotion \
    -c "${ROOT}/tests/arm_compile_check.c" -o "${BUILD_DIR}/arm_m7.o"
else
  echo "==> [3/7 & 4/7] arm-none-eabi-gcc not found, skipping ARM checks"
fi

echo "==> [5/7] M1 replay FFI shared library & offline CAN replay tests"
gcc "${COMMON_FLAGS[@]}" -fPIC -shared "${ROOT}/tools/hybrid_ffi.c" -o "${BUILD_DIR}/libfsd_hybrid.so" -lm
(cd "${ROOT}" && python3 -m unittest tests/test_rlog_replay.py -v)

if command -v arm-none-eabi-gcc >/dev/null 2>&1; then
  echo "==> [6/7] Bare-metal firmware: Dos (STM32F413) + Tres (STM32H725) ELF/BIN/signed BIN"
  fw_log="${BUILD_DIR}/firmware_build.log"
  make -C "${ROOT}/firmware" clean all 2>&1 | tee "${fw_log}"
  if grep -qi "warning" "${fw_log}"; then
    echo "firmware build emitted warnings"; exit 1
  fi
  for fw in fsd_hybrid_black_f4 fsd_hybrid_dos_f4 fsd_hybrid_tres_h7; do
    test -s "${ROOT}/firmware/build/${fw}.elf"
    test -s "${ROOT}/firmware/build/${fw}.bin"
    test -s "${ROOT}/firmware/build/${fw}.bin.signed"
  done
  # Exact bootstub.c acceptance rules against the debug key (app base = .isr_vector address)
  python3 "${ROOT}/firmware/tools/verify_signed.py" --pubkey "${ROOT}/firmware/tools/certs/debug.pub" \
    --base 0x08004000 --raw "${ROOT}/firmware/build/fsd_hybrid_dos_f4.bin" \
    "${ROOT}/firmware/build/fsd_hybrid_dos_f4.bin.signed"
  python3 "${ROOT}/firmware/tools/verify_signed.py" --pubkey "${ROOT}/firmware/tools/certs/debug.pub" \
    --base 0x08020000 --raw "${ROOT}/firmware/build/fsd_hybrid_tres_h7.bin" \
    "${ROOT}/firmware/build/fsd_hybrid_tres_h7.bin.signed"
else
  echo "==> [6/7] arm-none-eabi-gcc not found, skipping firmware build"
fi

echo "==> [7/7] M2b host tools (stdlib-only monitor, web UI, video recorder, flasher) + deploy scripts"
(cd "${ROOT}" && python3 -m unittest tests/test_host_tools.py tests/test_black_flash.py tests/test_assist_sync.py tests/test_web_assist.py tests/test_screen_assist.py -v)
for sh in "${ROOT}"/host/scripts/*.sh; do bash -n "${sh}"; done

echo "==> All checks passed."
