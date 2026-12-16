#!/usr/bin/env python3
"""Offline CAN replay harness for the FSD hybrid core (Milestone M1).

Feeds a recorded (or synthetic) Tesla CAN log through the real C99 core via
`tools/hybrid_ffi.c` (ctypes), drives the 10 Hz supervisor tick from log time,
and checks safety invariants on every forwarded frame. Pure Python 3 stdlib,
zero openpilot dependencies.

Input formats (auto-detected by extension, or --format):

  CSV     (.csv)    header `ts_us,bus,addr,data_hex`; addr decimal or 0x-hex,
                    data_hex e.g. `3f9c840b` (no spaces).
  JSONL   (.jsonl)  one object per line:
                    {"ts_us": 1000, "bus": 2, "addr": 1160, "data": "3f9c840b"}
                    addr may be an int or a decimal/0x-hex string.
  CANLOG  (.canlog) compact little-endian binary:
                    8-byte magic b"FSDCANL1", then fixed 16-byte records
                    struct "<IBHB8s": ts_us u32, bus u8, addr u16, len u8,
                    data[8] (zero-padded past len). Classic CAN only (len <= 8).

Timestamps are microseconds on any epoch; they are passed to the core modulo
2^32. The supervisor tick runs every 100 ms of log time with harness_ready=1.

Optional synthetic driver torque (--inject-torque-nm, left-positive Nm) rewrites
EPAS3S torsion torque in Bus 0 0x370 inside [--inject-start-s, --inject-end-s)
(seconds from the first frame) and recomputes the 0x370 checksum, so a real
zero-torque drive can be stress-tested with simulated driver input.

Prints a JSON summary to stdout. Exit status 0 when every invariant holds,
1 when any is violated, 2 on usage/input errors.
"""

import argparse
import csv
import ctypes
import json
import math
import os
import struct
import subprocess
import sys
import zlib
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FFI_SRC = ROOT / "tools" / "hybrid_ffi.c"
DEFAULT_LIB = ROOT / ".build" / "libfsd_hybrid.so"
CFLAGS = ["-std=c99", "-O2", "-fPIC", "-shared", "-Wall", "-Wextra", "-Werror", "-Wpedantic", "-Wshadow"]

CANLOG_MAGIC = b"FSDCANL1"
CANLOG_REC = struct.Struct("<IBHB8s")

TICK_US = 100_000
U32 = 0xFFFFFFFF
ISO_TOL_DEG = 0.15  # matches fsd_iso_verify_angle_deg CAN quantization tolerance
V_WINDOW_LEN = 6    # FSD_SAMPLE_WINDOW_LEN

ID_DI_AUTONOMY_HEALTH = 0x054
ID_ESP_STATUS = 0x145
ID_DI_SPEED = 0x257
ID_DAS_CONTROL = 0x2B9
ID_EPAS_SYS_STATUS = 0x370
ID_DAS_STATUS = 0x39B
ID_DAS_STEERING_CTRL = 0x488
ID_DAS_REDUNDANT_BRK = 0x489

STATE_NAMES = {
    0: "BOOT_BYPASS",
    1: "ARMING_WAIT",
    2: "PASSTHROUGH",
    3: "COOP_ACTIVE",
    4: "COOP_RETURNING",
    5: "FAULT_BYPASS",
}
AUTOPARK_ACC_STATES = {5, 6, 9, 11}
AP_FAULT_STATES = {14, 15}
ELK_CTRL_TYPE = 3


class Telemetry(ctypes.Structure):
    """Mirror of FsdTelemetryV1 (core/telemetry.h); size checked against the C side at load."""

    _fields_ = [
        ("magic", ctypes.c_uint16),
        ("version", ctypes.c_uint8),
        ("state", ctypes.c_uint8),
        ("seq", ctypes.c_uint32),
        ("ts_us", ctypes.c_uint32),
        ("fault_mask", ctypes.c_uint32),
        ("flags", ctypes.c_uint16),
        ("steer_proto", ctypes.c_uint8),
        ("steer_ctrl_type", ctypes.c_uint8),
        ("fsd_angle_deg", ctypes.c_float),
        ("out_angle_deg", ctypes.c_float),
        ("override_angle_deg", ctypes.c_float),
        ("meas_angle_deg", ctypes.c_float),
        ("driver_torque_nm", ctypes.c_float),
        ("v_ego_mps", ctypes.c_float),
        ("v_esp_mps", ctypes.c_float),
        ("das_set_speed_kph", ctypes.c_float),
        ("das_accel_min_mps2", ctypes.c_float),
        ("das_accel_max_mps2", ctypes.c_float),
        ("das_autopilot_state", ctypes.c_uint8),
        ("das_alc_state", ctypes.c_uint8),
        ("das_hands_on_state", ctypes.c_uint8),
        ("das_acc_state", ctypes.c_uint8),
        ("das_aeb_event", ctypes.c_uint8),
        ("epas_hands_on_level", ctypes.c_uint8),
        ("epas_eac_status", ctypes.c_uint8),
        ("epas_eac_error", ctypes.c_uint8),
        ("gear", ctypes.c_uint8),
        ("blinkers", ctypes.c_uint8),
        ("blindspot", ctypes.c_uint8),
        ("fused_speed_limit_kph", ctypes.c_uint8),
        ("voltage_mv", ctypes.c_uint16),
        ("reserved", ctypes.c_uint16),
        ("rx_invalid_cnt", ctypes.c_uint32),
        ("host_rejected_cnt", ctypes.c_uint32),
        ("host_overflow_cnt", ctypes.c_uint32),
        ("crc32", ctypes.c_uint32),
    ]


TELEM_CSV_FIELDS = [name for name, _ in Telemetry._fields_ if name not in ("magic", "version", "reserved")]


# --------------------------------------------------------------------------- build / load

def build_lib(out=DEFAULT_LIB):
    """Compile tools/hybrid_ffi.c to `out` when missing or older than any source."""
    out = Path(out)
    deps = [FFI_SRC, *sorted((ROOT / "core").glob("*.h"))]
    newest = max(p.stat().st_mtime for p in deps)
    if out.exists() and out.stat().st_mtime >= newest:
        return out
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_name(f"{out.name}.{os.getpid()}.tmp")
    cc = os.environ.get("CC", "gcc")
    subprocess.run([cc, *CFLAGS, f"-I{ROOT}", str(FFI_SRC), "-o", str(tmp), "-lm"], check=True)
    os.replace(tmp, out)
    return out


def load_lib(path):
    lib = ctypes.CDLL(str(path))
    vp = ctypes.c_void_p
    sig = {
        "fsd_ffi_ctx_size": (ctypes.c_uint32, []),
        "fsd_ffi_telemetry_size": (ctypes.c_uint32, []),
        "fsd_ffi_telemetry_crc_offset": (ctypes.c_uint32, []),
        "fsd_ffi_create": (vp, [ctypes.c_int]),
        "fsd_ffi_destroy": (None, [vp]),
        "fsd_ffi_set_config": (ctypes.c_int, [vp, vp]),
        "fsd_ffi_process_frame": (ctypes.c_int, [vp, ctypes.c_uint32, ctypes.c_uint8, ctypes.c_uint16,
                                                 ctypes.c_uint8, ctypes.POINTER(ctypes.c_uint8),
                                                 ctypes.POINTER(ctypes.c_int)]),
        "fsd_ffi_tick_10hz": (None, [vp, ctypes.c_uint32, ctypes.c_int, ctypes.c_uint16]),
        "fsd_ffi_pop_telemetry": (ctypes.c_int, [vp, ctypes.POINTER(Telemetry)]),
        "fsd_ffi_telemetry_verify": (ctypes.c_int, [ctypes.POINTER(Telemetry)]),
        "fsd_ffi_get_state": (ctypes.c_int, [vp]),
        "fsd_ffi_get_fault_mask": (ctypes.c_uint32, [vp]),
        "fsd_ffi_want_relay": (ctypes.c_int, [vp]),
        "fsd_ffi_get_override_deg": (ctypes.c_float, [vp]),
        "fsd_ffi_iso_bounds": (None, [ctypes.c_float, ctypes.POINTER(ctypes.c_float),
                                      ctypes.POINTER(ctypes.c_float)]),
    }
    for name, (res, args) in sig.items():
        fn = getattr(lib, name)
        fn.restype = res
        fn.argtypes = args
    if lib.fsd_ffi_telemetry_size() != ctypes.sizeof(Telemetry):
        raise RuntimeError(f"FsdTelemetryV1 size mismatch: C={lib.fsd_ffi_telemetry_size()} "
                           f"ctypes={ctypes.sizeof(Telemetry)}")
    if lib.fsd_ffi_telemetry_crc_offset() != Telemetry.crc32.offset:
        raise RuntimeError("FsdTelemetryV1 crc32 offset mismatch between C and ctypes")
    return lib


# --------------------------------------------------------------------------- log I/O

def _frame(ts, bus, addr, data):
    ts, bus, addr = int(ts), int(bus), int(addr)
    if len(data) > 8 or not (0 <= bus <= 255) or not (0 <= addr <= 0x7FF) or ts < 0:
        raise ValueError(f"invalid CAN frame ts={ts} bus={bus} addr={addr:#x} len={len(data)}")
    return ts, bus, addr, bytes(data)


def _parse_addr(v):
    return int(v, 0) if isinstance(v, str) else int(v)


def read_frames(path, fmt="auto"):
    """Yield (ts_us, bus, addr, data_bytes) tuples from a CSV / JSONL / CANLOG file."""
    path = Path(path)
    if fmt == "auto":
        fmt = {".csv": "csv", ".jsonl": "jsonl", ".canlog": "canlog"}.get(path.suffix.lower())
        if fmt is None:
            raise ValueError(f"cannot infer log format from {path.name}; pass --format")
    if fmt == "csv":
        with open(path, newline="") as f:
            for row in csv.DictReader(f):
                yield _frame(row["ts_us"], row["bus"], _parse_addr(row["addr"]), bytes.fromhex(row["data_hex"]))
    elif fmt == "jsonl":
        with open(path) as f:
            for line in f:
                if line.strip():
                    o = json.loads(line)
                    yield _frame(o["ts_us"], o["bus"], _parse_addr(o["addr"]), bytes.fromhex(o["data"]))
    elif fmt == "canlog":
        with open(path, "rb") as f:
            if f.read(len(CANLOG_MAGIC)) != CANLOG_MAGIC:
                raise ValueError(f"{path.name}: bad CANLOG magic")
            while True:
                rec = f.read(CANLOG_REC.size)
                if not rec:
                    break
                if len(rec) != CANLOG_REC.size:
                    raise ValueError(f"{path.name}: truncated CANLOG record")
                ts, bus, addr, ln, data = CANLOG_REC.unpack(rec)
                if ln > 8:
                    raise ValueError(f"{path.name}: CANLOG len {ln} > 8")
                yield _frame(ts, bus, addr, data[:ln])
    else:
        raise ValueError(f"unknown format {fmt}")


def write_canlog(path, frames):
    with open(path, "wb") as f:
        f.write(CANLOG_MAGIC)
        for ts, bus, addr, data in frames:
            f.write(CANLOG_REC.pack(ts & U32, bus, addr, len(data), bytes(data).ljust(8, b"\0")))


# --------------------------------------------------------------------------- Tesla helpers

CHECKSUM_BYTE = {0x370: 7, 0x2B9: 7, 0x155: 7, 0x39B: 7, 0x221: 7, 0x488: 3, 0x27D: 2,
                 0x257: 0, 0x145: 0, 0x286: 0, 0x311: 0, 0x118: 0}


def tesla_checksum(addr, data):
    cb = CHECKSUM_BYTE[addr]
    s = (addr & 0xFF) + ((addr >> 8) & 0xFF)
    s += sum(b for i, b in enumerate(data) if i != cb)
    return s & 0xFF


def checksum_ok(addr, data):
    cb = CHECKSUM_BYTE.get(addr)
    return cb is not None and cb < len(data) and data[cb] == tesla_checksum(addr, data)


def inject_epas_torque(data, torque_nm):
    """Rewrite EPAS3S_torsionBarTorque (left-positive Nm) in a 0x370 payload and fix its checksum."""
    raw = max(0, min(0xFFF, 2050 - int(round(torque_nm * 100.0))))
    d = bytearray(data)
    d[2] = (d[2] & 0xF0) | ((raw >> 8) & 0x0F)
    d[3] = raw & 0xFF
    d[7] = tesla_checksum(ID_EPAS_SYS_STATUS, d)
    return bytes(d)


def steer_angle_deg(data):
    raw = ((data[0] & 0x7F) << 8) | data[1]
    return -0.1 * (raw - 16384)


# --------------------------------------------------------------------------- replay

def replay(frames, lib, enabled_m3=True, inject=None, out_csv=None, voltage_mv=12000):
    """Replay frames through the core; return the invariant summary dict.

    inject: optional (torque_nm, start_s, end_s).
    """
    ctx = lib.fsd_ffi_create(1 if enabled_m3 else 0)
    if not ctx:
        raise MemoryError("fsd_ffi_create failed")

    s = {
        "mode": "m3" if enabled_m3 else "passthrough_only",
        "frames": 0, "duration_s": 0.0,
        "x488_total": 0, "x488_bit_exact": 0, "x488_modified": 0,
        "x488_modified_bad_checksum": 0, "x488_modified_counter_changed": 0,
        "x488_modified_ctrl_changed": 0,  # ctrl_type bits or haptic bit
        "x2b9_total": 0, "x2b9_bit_exact": 0, "non_x488_modified": 0,
        "injected_frames": 0, "guard_frames": 0, "guard_violations": 0, "guard_violation_samples": [],
        "iso_violations": 0, "max_override_deg": 0.0, "max_applied_override_deg": 0.0,
        "max_delta_out_deg": 0.0, "telemetry_count": 0, "telemetry_crc_failures": 0,
        "transitions": [],
    }
    trk = {"three_bit": False, "aeb": False, "autopark": False, "brake": False, "ap_fault": False}
    v_window = deque(maxlen=V_WINDOW_LEN)
    prev_out_deg = None
    last_state = None
    max_a, max_d = ctypes.c_float(), ctypes.c_float()
    telem = Telemetry()
    buf = (ctypes.c_uint8 * 8)()
    modified = ctypes.c_int(0)

    csv_file = open(out_csv, "w", newline="") if out_csv else None
    writer = csv.writer(csv_file) if csv_file else None
    if writer:
        writer.writerow(TELEM_CSV_FIELDS + ["crc_ok"])

    def note_state():
        nonlocal last_state
        st = lib.fsd_ffi_get_state(ctx)
        if st != last_state:
            s["transitions"].append(STATE_NAMES.get(st, str(st)))
            last_state = st

    def drain_telemetry():
        while lib.fsd_ffi_pop_telemetry(ctx, ctypes.byref(telem)):
            raw = bytes(telem)
            crc_py = zlib.crc32(raw[:Telemetry.crc32.offset]) & U32
            ok = crc_py == telem.crc32 and lib.fsd_ffi_telemetry_verify(ctypes.byref(telem)) == 1
            s["telemetry_count"] += 1
            if not ok:
                s["telemetry_crc_failures"] += 1
            if writer:
                row = []
                for name in TELEM_CSV_FIELDS:
                    v = getattr(telem, name)
                    row.append(f"{v:.4f}" if isinstance(v, float) else v)
                writer.writerow(row + [1 if ok else 0])

    try:
        t0 = next_tick = ts_last = None
        for ts, bus, addr, data in frames:
            if t0 is None:
                t0 = next_tick = ts
            ts_last = ts
            while ts >= next_tick:
                lib.fsd_ffi_tick_10hz(ctx, next_tick & U32, 1, voltage_mv)
                drain_telemetry()
                note_state()
                next_tick += TICK_US
            s["frames"] += 1
            t_rel = (ts - t0) / 1e6

            if (inject is not None and bus == 0 and addr == ID_EPAS_SYS_STATUS and len(data) == 8
                    and inject[1] <= t_rel < inject[2]):
                data = inject_epas_torque(data, inject[0])
                s["injected_frames"] += 1

            # Track guard conditions from the untouched input stream (same view the core gets)
            if bus == 2 and addr == ID_DAS_REDUNDANT_BRK or bus == 0 and addr == ID_DI_AUTONOMY_HEALTH:
                trk["three_bit"] = True
            elif bus == 2 and addr == ID_DAS_CONTROL and len(data) == 8:
                trk["aeb"] = (data[2] & 0x03) == 1
                trk["autopark"] = (data[1] >> 4) in AUTOPARK_ACC_STATES
            elif bus == 0 and addr == ID_ESP_STATUS and len(data) == 8:
                trk["brake"] = ((data[3] >> 5) & 0x03) == 2
            elif bus == 2 and addr == ID_DAS_STATUS and len(data) == 8:
                trk["ap_fault"] = (data[0] & 0x0F) in AP_FAULT_STATES
            elif bus == 0 and addr == ID_DI_SPEED and len(data) == 8:
                raw = (data[2] << 4) | (data[1] >> 4)
                v_window.append((raw * 0.08 - 40.0) / 3.6)

            n = len(data)
            ctypes.memmove(buf, data, n)
            lib.fsd_ffi_process_frame(ctx, ts & U32, bus, addr, n, buf, ctypes.byref(modified))
            out = bytes(buf[:n])
            is_mod = modified.value != 0
            note_state()

            if bus == 2 and addr == ID_DAS_STEERING_CTRL and n == 4:
                s["x488_total"] += 1
                ctrl = (data[2] >> 5) if trk["three_bit"] else (data[2] >> 6)
                guards = [k for k in ("aeb", "autopark", "brake", "ap_fault") if trk[k]]
                if ctrl == ELK_CTRL_TYPE:
                    guards.append("elk")
                if lib.fsd_ffi_get_fault_mask(ctx) != 0:
                    guards.append("core_fault")
                if guards:
                    s["guard_frames"] += 1

                in_deg, out_deg = steer_angle_deg(data), steer_angle_deg(out)
                if prev_out_deg is not None:
                    s["max_delta_out_deg"] = max(s["max_delta_out_deg"], abs(out_deg - prev_out_deg))
                s["max_override_deg"] = max(s["max_override_deg"], abs(lib.fsd_ffi_get_override_deg(ctx)))

                if not is_mod:
                    s["x488_bit_exact"] += 1
                else:
                    s["x488_modified"] += 1
                    s["max_applied_override_deg"] = max(s["max_applied_override_deg"], abs(out_deg - in_deg))
                    if not checksum_ok(addr, out):
                        s["x488_modified_bad_checksum"] += 1
                    if (out[2] & 0x0F) != (data[2] & 0x0F):
                        s["x488_modified_counter_changed"] += 1
                    if (out[2] & 0xF0) != (data[2] & 0xF0) or (out[0] & 0x80) != (data[0] & 0x80):
                        s["x488_modified_ctrl_changed"] += 1
                    if guards:
                        s["guard_violations"] += 1
                        if len(s["guard_violation_samples"]) < 10:
                            s["guard_violation_samples"].append({"t_s": round(t_rel, 3), "guards": guards})
                    v_min = min(v_window) if v_window else 0.0
                    lib.fsd_ffi_iso_bounds(v_min, ctypes.byref(max_a), ctypes.byref(max_d))
                    jerk_bad = prev_out_deg is not None and abs(out_deg - prev_out_deg) > max_d.value + ISO_TOL_DEG
                    if abs(out_deg) > max_a.value + ISO_TOL_DEG or jerk_bad:
                        s["iso_violations"] += 1
                prev_out_deg = out_deg
            elif is_mod:
                s["non_x488_modified"] += 1

            if bus == 2 and addr == ID_DAS_CONTROL:
                s["x2b9_total"] += 1
                s["x2b9_bit_exact"] += int(out == data)

        if ts_last is not None:
            s["duration_s"] = round((ts_last - t0) / 1e6, 6)
        drain_telemetry()
        s["final_state"] = STATE_NAMES.get(lib.fsd_ffi_get_state(ctx), "UNKNOWN")
        s["fault_mask"] = int(lib.fsd_ffi_get_fault_mask(ctx))
    finally:
        lib.fsd_ffi_destroy(ctx)
        if csv_file:
            csv_file.close()

    for k in ("max_override_deg", "max_applied_override_deg", "max_delta_out_deg"):
        s[k] = round(s[k], 4)

    violations = []
    for k in ("x488_modified_bad_checksum", "x488_modified_counter_changed", "x488_modified_ctrl_changed",
              "non_x488_modified", "guard_violations", "iso_violations", "telemetry_crc_failures"):
        if s[k]:
            violations.append(k)
    if s["x2b9_bit_exact"] != s["x2b9_total"]:
        violations.append("x2b9_not_bit_exact")
    if not enabled_m3 and s["x488_bit_exact"] != s["x488_total"]:
        violations.append("passthrough_only_modified_0x488")
    if not math.isfinite(s["max_override_deg"]):
        violations.append("non_finite_override")
    s["violations"] = violations
    s["ok"] = not violations
    return s


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("log", help="CAN log (.csv / .jsonl / .canlog)")
    ap.add_argument("--format", choices=["auto", "csv", "jsonl", "canlog"], default="auto")
    ap.add_argument("--lib", help="prebuilt libfsd_hybrid.so (default: auto-build .build/libfsd_hybrid.so)")
    ap.add_argument("--passthrough-only", action="store_true",
                    help="M2 config (coop disabled): every 0x488 must be bit-exact")
    ap.add_argument("--inject-torque-nm", type=float, help="synthetic driver torque in 0x370 (left-positive Nm)")
    ap.add_argument("--inject-start-s", type=float, default=0.0)
    ap.add_argument("--inject-end-s", type=float, default=math.inf)
    ap.add_argument("--voltage-mv", type=int, default=12000)
    ap.add_argument("--out-csv", help="export 10 Hz FsdTelemetryV1 series (lateral/longitudinal/ADAS)")
    args = ap.parse_args(argv)

    if args.inject_torque_nm is not None and not math.isfinite(args.inject_torque_nm):
        ap.error("--inject-torque-nm must be finite")
    try:
        lib = load_lib(args.lib or build_lib())
        inject = None
        if args.inject_torque_nm is not None:
            inject = (args.inject_torque_nm, args.inject_start_s, args.inject_end_s)
        summary = replay(read_frames(args.log, args.format), lib, enabled_m3=not args.passthrough_only,
                         inject=inject, out_csv=args.out_csv, voltage_mv=args.voltage_mv)
    except (OSError, ValueError, KeyError, RuntimeError, subprocess.CalledProcessError) as e:
        print(f"rlog_replay: error: {e}", file=sys.stderr)
        return 2
    print(json.dumps(summary, indent=2))
    print(f"rlog_replay: {'OK' if summary['ok'] else 'FAIL ' + ','.join(summary['violations'])} "
          f"0x488 {summary['x488_bit_exact']}/{summary['x488_total']} bit-exact, "
          f"{summary['x488_modified']} modified, final={summary['final_state']} "
          f"fault_mask={summary['fault_mask']:#x}", file=sys.stderr)
    return 0 if summary["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
