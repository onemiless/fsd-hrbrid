#!/usr/bin/env python3
"""M1 offline replay harness tests (stdlib unittest only, zero openpilot deps).

Synthesizes HW4 Model Y FSD 14+ Party CAN logs (3-bit 0x488 ctrl type, 0x489
marker, valid rolling counters & checksums) and replays them through
tools/rlog_replay.py against the real C core.
"""

import csv
import json
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TOOL = ROOT / "tools" / "rlog_replay.py"
sys.path.insert(0, str(ROOT / "tools"))
import rlog_replay  # noqa: E402

T0_US = 1_000_000_000   # arbitrary non-zero log epoch
ENGAGE_S = 1.5          # OEM idle (relay arms) before FSD engages
HIGHWAY_KPH = 108.0     # 30 m/s
FSD_CTRL = 4            # 3-bit DAS_steeringControlType FSD
ELK_CTRL = 3

# (addr, bus, period_us)
SCHEDULE = [
    (0x370, 0, 10_000),
    (0x257, 0, 20_000),
    (0x155, 0, 20_000),
    (0x145, 0, 20_000),
    (0x488, 2, 20_000),
    (0x2B9, 2, 40_000),
    (0x39B, 2, 100_000),
    (0x286, 0, 100_000),
    (0x221, 0, 100_000),
    (0x118, 0, 100_000),
    (0x489, 2, 100_000),
]
COUNTER_MOD = {0x2B9: 8}


def highway(t):
    """Default zero-torque highway cruise: AP available, FSD engages at ENGAGE_S."""
    on = t >= ENGAGE_S
    return {
        "speed_kph": HIGHWAY_KPH,
        "ap_state": 6 if on else 2,
        "ctrl": FSD_CTRL if on else 0,
        "eac": 2 if on else 1,
        "cruise": 2 if on else 0,
        "acc_state": 4 if on else 0,
        "aeb": 0,
        "brake": False,
        "fsd_angle": 0.4 * math.sin(2.0 * math.pi * 0.1 * (t - ENGAGE_S)) if on else 0.0,
        "torque_nm": 0.0,
    }


def _sealed(addr, d):
    d[rlog_replay.CHECKSUM_BYTE[addr]] = rlog_replay.tesla_checksum(addr, d)
    return bytes(d)


def encode(addr, cnt, sig):
    kph = sig["speed_kph"]
    if addr == 0x370:
        tq = 2050 - int(round(sig["torque_nm"] * 100))
        sas = 8192 + int(round(-10 * sig["fsd_angle"]))
        d = bytearray(8)
        d[0] = 0x10  # SAS QF valid, no steering fault
        d[2] = (tq >> 8) & 0x0F
        d[3] = tq & 0xFF
        d[4] = (sas >> 8) & 0x3F
        d[5] = sas & 0xFF
        d[6] = (sig["eac"] << 5) | cnt
        return _sealed(addr, d)
    if addr == 0x257:
        raw = int(round((kph + 40.0) / 0.08))
        d = bytearray(8)
        d[1] = ((raw & 0x0F) << 4) | cnt
        d[2] = (raw >> 4) & 0xFF
        return _sealed(addr, d)
    if addr == 0x155:
        raw = int(round(kph / 0.5))
        d = bytearray(8)
        d[5] = ((raw & 0x3F) << 2) | 0x01  # wheel speed QF valid, not standstill
        d[6] = (cnt << 4) | ((raw >> 6) & 0x0F)
        return _sealed(addr, d)
    if addr == 0x145:
        d = bytearray(8)
        d[1] = cnt
        d[3] = (2 if sig["brake"] else 1) << 5
        return _sealed(addr, d)
    if addr == 0x488:
        raw = 16384 + int(round(-10 * sig["fsd_angle"]))
        d = bytearray(4)
        d[0] = (raw >> 8) & 0x7F
        d[1] = raw & 0xFF
        d[2] = (sig["ctrl"] << 5) | cnt
        return _sealed(addr, d)
    if addr == 0x2B9:
        set_raw = int(round(110.0 * 10))
        amin = int(round((-3.0 + 15.0) / 0.04))
        amax = int(round((1.5 + 15.0) / 0.04))
        d = bytearray(8)
        d[0] = set_raw & 0xFF
        d[1] = (sig["acc_state"] << 4) | ((set_raw >> 8) & 0x0F)
        d[2] = sig["aeb"] & 0x03
        d[4] = (amin & 0x1F) << 3
        d[5] = ((amin >> 5) & 0x0F) | ((amax & 0x0F) << 4)
        d[6] = (cnt << 5) | ((amax >> 4) & 0x1F)
        return _sealed(addr, d)
    if addr == 0x39B:
        d = bytearray(8)
        d[0] = sig["ap_state"] & 0x0F
        d[1] = 120 // 5
        d[5] = 1 << 2
        d[6] = cnt << 4
        return _sealed(addr, d)
    if addr == 0x286:
        d = bytearray(8)
        d[1] = (sig["cruise"] << 4) | cnt
        return _sealed(addr, d)
    if addr == 0x221:
        d = bytearray(8)
        d[0] = 3 << 5  # drive power state
        d[6] = cnt << 4
        return _sealed(addr, d)
    if addr == 0x118:
        d = bytearray(8)
        d[1] = cnt
        d[2] = 4 << 5  # gear D
        return _sealed(addr, d)
    if addr == 0x489:
        return bytes([0, 0, 0, 0, 0, 0, cnt << 4, 0])
    raise ValueError(hex(addr))


def generate(duration_s, signals=highway):
    events = []
    for addr, bus, period in SCHEDULE:
        offset = (addr * 37) % 1000  # deterministic phase stagger
        for i, t_us in enumerate(range(offset, int(duration_s * 1e6), period)):
            events.append((t_us, bus, addr, i))
    events.sort()
    frames = []
    for t_us, bus, addr, i in events:
        cnt = i % COUNTER_MOD.get(addr, 16)
        frames.append((T0_US + t_us, bus, addr, encode(addr, cnt, signals(t_us / 1e6))))
    return frames


def write_csv(path, frames):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["ts_us", "bus", "addr", "data_hex"])
        for ts, bus, addr, data in frames:
            w.writerow([ts, bus, hex(addr), data.hex()])


def write_jsonl(path, frames):
    with open(path, "w") as f:
        for ts, bus, addr, data in frames:
            f.write(json.dumps({"ts_us": ts, "bus": bus, "addr": addr, "data": data.hex()}) + "\n")


def run_tool(log, *args):
    proc = subprocess.run([sys.executable, str(TOOL), str(log), *args], capture_output=True, text=True)
    if proc.returncode not in (0, 1):
        raise AssertionError(f"rlog_replay failed rc={proc.returncode}\n{proc.stderr}")
    return proc.returncode, json.loads(proc.stdout)


class TestRlogReplay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rlog_replay.build_lib()
        cls._tmp = tempfile.TemporaryDirectory()
        cls.tmp = Path(cls._tmp.name)

    @classmethod
    def tearDownClass(cls):
        cls._tmp.cleanup()

    def assert_clean_488(self, s):
        self.assertEqual(s["x488_modified_bad_checksum"], 0)
        self.assertEqual(s["x488_modified_counter_changed"], 0)
        self.assertEqual(s["x488_modified_ctrl_changed"], 0)
        self.assertEqual(s["non_x488_modified"], 0)
        self.assertEqual(s["x2b9_bit_exact"], s["x2b9_total"])
        self.assertEqual(s["telemetry_crc_failures"], 0)

    def test_1_zero_torque_highway_bit_exact(self):
        frames = generate(10.0)
        csv_log, jsonl_log, bin_log = self.tmp / "c1.csv", self.tmp / "c1.jsonl", self.tmp / "c1.canlog"
        write_csv(csv_log, frames)
        write_jsonl(jsonl_log, frames)
        rlog_replay.write_canlog(bin_log, frames)

        rc, s = run_tool(csv_log)
        self.assertEqual(rc, 0, s["violations"])
        self.assertTrue(s["ok"])
        self.assertGreater(s["x488_total"], 400)
        self.assertEqual(s["x488_bit_exact"], s["x488_total"])
        self.assertEqual(s["x488_modified"], 0)
        self.assertEqual(s["fault_mask"], 0)
        self.assertEqual(s["final_state"], "PASSTHROUGH")  # relay armed, OEM frames untouched
        self.assert_clean_488(s)

        # All three log formats must replay identically
        for log in (jsonl_log, bin_log):
            rc2, s2 = run_tool(log)
            self.assertEqual(rc2, 0)
            self.assertEqual(s2, s, log.name)

    def test_2_passthrough_only_with_torque_bit_exact(self):
        log = self.tmp / "c2.csv"
        write_csv(log, generate(10.0))
        rc, s = run_tool(log, "--passthrough-only", "--inject-torque-nm", "1.8",
                         "--inject-start-s", "3.0", "--inject-end-s", "7.0")
        self.assertEqual(rc, 0, s["violations"])
        self.assertEqual(s["mode"], "passthrough_only")
        self.assertGreater(s["injected_frames"], 300)
        self.assertEqual(s["x488_bit_exact"], s["x488_total"])
        self.assertEqual(s["x488_modified"], 0)
        self.assertEqual(s["fault_mask"], 0)
        self.assertNotIn("COOP_ACTIVE", s["transitions"])
        self.assert_clean_488(s)

    def test_3_m3_coop_engage_and_smooth_return(self):
        log = self.tmp / "c3.jsonl"
        write_jsonl(log, generate(12.0))
        rc, s = run_tool(log, "--inject-torque-nm", "1.8", "--inject-start-s", "4.0", "--inject-end-s", "7.0")
        self.assertEqual(rc, 0, s["violations"])
        self.assertGreater(s["x488_modified"], 50)
        self.assert_clean_488(s)
        self.assertEqual(s["guard_violations"], 0)
        self.assertEqual(s["iso_violations"], 0)
        self.assertEqual(s["fault_mask"], 0)

        tr = s["transitions"]
        self.assertIn("COOP_ACTIVE", tr)
        self.assertIn("COOP_RETURNING", tr)
        self.assertLess(tr.index("COOP_ACTIVE"), tr.index("COOP_RETURNING"))
        self.assertEqual(tr[-1], "PASSTHROUGH")
        self.assertEqual(s["final_state"], "PASSTHROUGH")

        self.assertGreater(s["max_override_deg"], 0.5)
        self.assertLessEqual(s["max_override_deg"], 5.0)          # highway speed cap
        self.assertLessEqual(s["max_applied_override_deg"], 5.0 + 0.1)
        self.assertLessEqual(s["max_delta_out_deg"], 5.0)         # EPAS per-frame limit

    def test_4_guard_segments_never_modified(self):
        def scenario(t):
            sig = highway(t)
            if 3.0 <= t < 4.0:
                sig["aeb"] = 1
            elif 5.0 <= t < 6.0:
                sig["acc_state"] = 5      # Autopark
            elif 7.0 <= t < 8.0:
                sig["brake"] = True
            elif 9.0 <= t < 10.0:
                sig["ctrl"] = ELK_CTRL    # OEM emergency lane keep
            elif t >= 11.0:
                sig["ap_state"] = 14      # OEM AP fault (latched by core)
            return sig

        log = self.tmp / "c4.csv"
        write_csv(log, generate(12.0, scenario))
        rc, s = run_tool(log, "--inject-torque-nm", "1.8", "--inject-start-s", "2.0")
        self.assertEqual(rc, 0, s["violations"])
        self.assertGreater(s["x488_modified"], 0)   # non-vacuous: coop runs between guards
        self.assertGreater(s["guard_frames"], 200)
        self.assertEqual(s["guard_violations"], 0, s["guard_violation_samples"])
        self.assertEqual(s["x2b9_bit_exact"], s["x2b9_total"])
        self.assert_clean_488(s)
        self.assertEqual(s["final_state"], "FAULT_BYPASS")
        self.assertTrue(s["fault_mask"] & (1 << 3))  # FSD_FAULT_OEM_AP_FAULT

    def test_5_out_csv_telemetry_export(self):
        log, out = self.tmp / "c5.csv", self.tmp / "c5_telem.csv"
        write_csv(log, generate(10.0))
        rc, s = run_tool(log, "--inject-torque-nm", "1.8", "--inject-start-s", "4.0",
                         "--inject-end-s", "6.0", "--out-csv", str(out))
        self.assertEqual(rc, 0, s["violations"])
        with open(out, newline="") as f:
            rows = list(csv.DictReader(f))
        cols = set(rows[0])
        lateral = {"fsd_angle_deg", "out_angle_deg", "override_angle_deg", "meas_angle_deg", "driver_torque_nm"}
        longitudinal = {"v_ego_mps", "v_esp_mps", "das_set_speed_kph", "das_accel_min_mps2", "das_accel_max_mps2"}
        adas = {"das_autopilot_state", "das_acc_state", "das_aeb_event", "epas_eac_status", "steer_ctrl_type"}
        self.assertTrue(lateral | longitudinal | adas | {"crc32", "crc_ok", "seq", "state"} <= cols)

        self.assertEqual(len(rows), s["telemetry_count"])
        self.assertGreaterEqual(len(rows), 95)  # 10 Hz over 10 s
        self.assertEqual(s["telemetry_crc_failures"], 0)
        self.assertTrue(all(r["crc_ok"] == "1" for r in rows))
        seqs = [int(r["seq"]) for r in rows]
        self.assertEqual(seqs, list(range(seqs[0], seqs[0] + len(seqs))))
        self.assertTrue(any(int(r["state"]) == 3 and abs(float(r["override_angle_deg"])) > 0.1 for r in rows))
        self.assertTrue(any(abs(float(r["driver_torque_nm"]) - 1.8) < 0.02 for r in rows))
        self.assertAlmostEqual(float(rows[-1]["v_ego_mps"]), 30.0, delta=0.1)
        self.assertAlmostEqual(float(rows[-1]["das_set_speed_kph"]), 110.0, delta=0.1)
        self.assertEqual(int(rows[-1]["das_autopilot_state"]), 6)


if __name__ == "__main__":
    unittest.main()
