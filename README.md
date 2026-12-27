# fsd-hrbrid

**forpanda · Black Panda (0x03)** — [固件下载](dist/fsd_hybrid_black_f4.bin.signed) · [触摸开关、构建与台架刷写](docs/black-panda.md)。下方为原 C3 项目说明。

**Standalone Panda (STM32) Tesla FSD Human-in-the-Loop Hybrid Control + Isolated C3 Snapdragon 845 Monitor & Video Recorder.**

Completely independent of `openpilot` / `sunnypilot`.

## Core Architecture

- **Real-time Control Domain (C3 Internal Panda: Dos STM32F4 & Tres STM32H7)**
  - Runs 100% standalone on the MCU with zero dependency on Snapdragon 845 heartbeats.
  - Inline `Modify-on-Forward` on Tesla Party CAN (`Bus 0` vehicle actuators ↔ `Bus 2` HW4 FSD 14+ computer).
  - First milestone scope (M0–M3): **lateral human-in-the-loop cooperative steering** on `0x488` (`DAS_steeringControl`) only; `0x2B9` (longitudinal), `0x27D` (`APS_eacMonitor`), and `0x370` (`EPAS3S_sysStatus`) remain strictly pass-through.
  - Fail-safe hardware relay immediately restores physical direct pass-through on power loss, watchdog reset, CAN timeout, speed mismatch, or OEM fault.
  - Driving-time **Read-Only Host Gate**: blocks 845 CAN TX, mode switches, resets, DFU, and Flash writes whenever the car is awake or out of Park.

- **Monitoring & Video Domain (C3 Snapdragon 845 Linux)**
  - Zero `openpilot` / `pandad` processes.
  - Read-only Panda telemetry & CAN monitor with live/replay plotting for lateral, longitudinal, and detected ADAS signals.
  - Standalone hardware-accelerated dashcam video recording aligned to the CAN telemetry monotonic clock.

## Directory Layout

- `core/` — Zero-dependency pure C99 library shared across host tests, replay tools, and STM32F4/H7 Panda firmware.
- `tests/` — Host unit, protocol, host-isolation, and fault-injection test suites (built with `-Wall -Wextra -Werror` + ASan/UBSan).
- `tools/` — Verification script (`tools/check.sh`) validating host GCC/Clang tests and ARM Cortex-M4F (Dos) / Cortex-M7 (Tres) cross-compilation.
- `docs/` — Architecture specification ([docs/architecture.md](docs/architecture.md)) and safety envelope / FMEA ([docs/safety-envelope.md](docs/safety-envelope.md)).
- `firmware/` *(M2)* — Standalone stripped Panda STM32F4/H7 firmware.
- `host/` *(M2)* — Standalone 845 monitor/plotter and video recorder.

## Quick Verification

```bash
./tools/check.sh
```
