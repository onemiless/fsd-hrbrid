#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${ROOT}/.build"
mkdir -p "${BUILD_DIR}"

COMMON_FLAGS=(-std=c99 -O2 -I"${ROOT}" -Wall -Wextra -Werror -Wpedantic -Wshadow)
SANITIZER_FLAGS=(-fsanitize=address,undefined -fno-omit-frame-pointer)
TESTS=(
  test_tesla_can
  test_coop_steering
  test_hybrid_fsm
  test_host_isolation
  test_fault_injection
)

echo "==> [1/4] Host GCC build & run (ASan + UBSan)"
for t in "${TESTS[@]}"; do
  gcc "${COMMON_FLAGS[@]}" "${SANITIZER_FLAGS[@]}" \
    "${ROOT}/tests/${t}.c" -o "${BUILD_DIR}/${t}_gcc" -lm
  "${BUILD_DIR}/${t}_gcc"
done

if command -v clang >/dev/null 2>&1; then
  echo "==> [2/4] Host Clang strict check"
  for t in "${TESTS[@]}"; do
    clang "${COMMON_FLAGS[@]}" "${ROOT}/tests/${t}.c" -o "${BUILD_DIR}/${t}_clang" -lm
    "${BUILD_DIR}/${t}_clang"
  done
else
  echo "==> [2/4] Clang not found, skipping"
fi

if command -v arm-none-eabi-gcc >/dev/null 2>&1; then
  echo "==> [3/4] ARM Cortex-M4F (C3 Dos / STM32F4) cross-compile check"
  arm-none-eabi-gcc -std=c99 -O2 -I"${ROOT}" \
    -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
    -ffreestanding -Wall -Wextra -Werror -Wpedantic -Wshadow -Wdouble-promotion \
    -c "${ROOT}/tests/arm_compile_check.c" -o "${BUILD_DIR}/arm_m4f.o"

  echo "==> [4/4] ARM Cortex-M7 (C3X Tres / STM32H7) cross-compile check"
  arm-none-eabi-gcc -std=c99 -O2 -I"${ROOT}" \
    -mcpu=cortex-m7 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard \
    -ffreestanding -Wall -Wextra -Werror -Wpedantic -Wshadow -Wdouble-promotion \
    -c "${ROOT}/tests/arm_compile_check.c" -o "${BUILD_DIR}/arm_m7.o"
else
  echo "==> [3/4 & 4/4] arm-none-eabi-gcc not found, skipping ARM checks"
fi

echo "==> All checks passed."
