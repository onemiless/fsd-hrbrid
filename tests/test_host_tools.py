#!/usr/bin/env python3
"""M2b host tools tests (stdlib unittest): protocol parsers, transports, flasher, monitor daemon,
web UI, video recorder and the zero-dependency rule. Run: python3 -m unittest tests/test_host_tools.py -v"""

import ast
import base64
import ctypes
import fcntl
import hashlib
import http.client
import importlib.util
import inspect
import json
import os
import random
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import socket
import time
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from host import common, protocol  # noqa: E402
from host import flash_panda as fp  # noqa: E402
from host import monitor_daemon as md  # noqa: E402
from host import panda_client as pc  # noqa: E402
from host import screen_ui as su  # noqa: E402
from host import video_recorder as vr  # noqa: E402
from host import web_ui  # noqa: E402
from host.protocol import ProtocolError, crc32  # noqa: E402


def _load(path, name):
  spec = importlib.util.spec_from_file_location(name, path)
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod


def telem(seq=1, **kw):
  rec = dict(state=2, seq=seq, ts_us=seq * 100000, steer_proto=2, steer_ctrl_type=1, fsd_angle_deg=1.5,
             out_angle_deg=1.5, meas_angle_deg=1.4, driver_torque_nm=0.2, v_ego_mps=20.0, v_esp_mps=20.1,
             das_set_speed_kph=90.0, das_accel_min_mps2=-1.0, das_accel_max_mps2=1.0, das_autopilot_state=3,
             gear=4, voltage_mv=12100, accel_pedal_pos_pct=255, flags=0x5)
  rec.update(kw)
  return protocol.TELEMETRY.pack(rec)


def steer(seq=1, **kw):
  rec = dict(state=2, seq=seq, ts_us=seq * 20000, counter=seq & 0xF, guard_reason=10, dest_bus=0,
             orig_angle_01deg=-15, out_angle_01deg=-15, meas_angle_01deg=-14, driver_torque_cnm=-20, v_ego_cms=2000)
  rec.update(kw)
  return protocol.STEER_EVENT.pack(rec)


# ------------------------------------------------------------------ 1. records


class TestProtocol(unittest.TestCase):
  def test_sizes_and_roundtrip(self):
    for rec, size in ((protocol.FW_STATUS, 64), (protocol.TELEMETRY, 92), (protocol.STEER_EVENT, 36),
                      (protocol.CONFIG, 96)):
      self.assertEqual(rec.st.size, size)
      b = rec.pack({})
      self.assertEqual(len(b), size)
      self.assertEqual(struct.unpack_from("<I", b, size - 4)[0], crc32(b[:-4]))
      d = rec.unpack(b)
      self.assertEqual((d["magic"], d["version"]), (rec.magic, rec.version))
      bad = bytearray(b)
      bad[size // 2] ^= 1
      with self.assertRaises(ProtocolError):
        rec.unpack(bytes(bad))
      with self.assertRaises(ProtocolError):
        rec.unpack(b[:-1])

  def test_field_offsets_match_contract(self):
    st = protocol.FW_STATUS.pack({"hw_type": 9, "state": 5, "fault_mask": 0x101, "voltage_mv": 12345,
                                  "uptime_s": 77, "host_rejected_cnt": 3, "can_rx_cnt": [1, 2, 3],
                                  "can_fwd_cnt": [4, 5, 6]})
    self.assertEqual(st[3], 9)
    self.assertEqual(st[4], 5)
    self.assertEqual(struct.unpack_from("<I", st, 8)[0], 0x101)
    self.assertEqual(struct.unpack_from("<H", st, 14)[0], 12345)
    self.assertEqual(struct.unpack_from("<H", st, 32)[0], 3)
    self.assertEqual(struct.unpack_from("<3I", st, 36), (1, 2, 3))
    self.assertEqual(struct.unpack_from("<3I", st, 48), (4, 5, 6))
    d = protocol.describe_status(protocol.FW_STATUS.unpack(st))
    self.assertEqual((d["state_name"], d["hw_name"]), ("FAULT_BYPASS", "TRES"))
    self.assertEqual(d["faults"], ["RX_INVALID", "FWD_TX_FAILURE"])
    t = telem(gear=4, voltage_mv=11111, host_overflow_cnt=9)
    self.assertEqual(struct.unpack_from("<f", t, 40)[0], 20.0)
    self.assertEqual(t[68], 4)
    self.assertEqual(struct.unpack_from("<H", t, 72)[0], 11111)
    self.assertEqual(struct.unpack_from("<I", t, 84)[0], 9)
    s = steer(dest_bus=-1)
    self.assertEqual(struct.unpack_from("<b", s, 14)[0], -1)
    self.assertEqual(struct.unpack_from("<H", s, 30)[0], 2000)

  def test_cross_check_against_c_core(self):
    rr = _load(ROOT / "tools" / "rlog_replay.py", "rlog_replay")
    lib = rr.load_lib(rr.build_lib())  # also asserts ctypes vs C sizes/offsets
    self.assertEqual(lib.fsd_ffi_telemetry_size(), protocol.TELEMETRY.size)
    self.assertEqual(lib.fsd_ffi_telemetry_crc_offset(), protocol.TELEMETRY.size - 4)
    self.assertEqual(lib.fsd_ffi_steer_event_size(), protocol.STEER_EVENT.size)
    self.assertEqual(lib.fsd_ffi_steer_event_crc_offset(), protocol.STEER_EVENT.size - 4)
    ctx = lib.fsd_ffi_create(0)
    try:
      for i in range(3):
        lib.fsd_ffi_tick_10hz(ctx, i * 100000, 1, 12345)
      out = rr.Telemetry()
      self.assertEqual(lib.fsd_ffi_pop_telemetry(ctx, ctypes.byref(out)), 1)
      rec = protocol.TELEMETRY.unpack(ctypes.string_at(ctypes.addressof(out), ctypes.sizeof(out)))
      self.assertEqual(rec["voltage_mv"], 12345)
      # A Python-sealed FsdHybridConfig must pass the C fsd_config_validate (magic, version, CRC, ranges)
      cfg = protocol.CONFIG.pack(dict(
        enabled=0, deadzone_nm=0.5, coop_max_torque_nm=2.5, disengage_torque_nm=4.5, coop_max_lat_accel_mps2=1.5,
        slew_gain_away_deg_s_nm=100.0, slew_gain_center_deg_s_nm=125.0, min_return_rate_deg_s=3.0,
        return_snap_deg=0.1, override_cap_speeds_mps=[0.0, 8.333, 16.667, 25.0, 33.333],
        override_cap_deg=[15.0, 12.0, 8.0, 5.0, 4.0], max_intervention_ms=10000, arming_healthy_ms=500))
      buf = ctypes.create_string_buffer(cfg, len(cfg))
      self.assertEqual(lib.fsd_ffi_set_config(ctx, buf), 0)
      bad = ctypes.create_string_buffer(cfg[:-1] + bytes([cfg[-1] ^ 1]), len(cfg))
      self.assertEqual(lib.fsd_ffi_set_config(ctx, bad), -1)
    finally:
      lib.fsd_ffi_destroy(ctx)


# ------------------------------------------------------------------ 2. CAN wire stream


class TestCanStream(unittest.TestCase):
  FRAMES = [(0, 0x123, b"\x01\x02"), (2, 0x488, bytes(range(8))), (1, 0x1ABCDEF, b""), (0, 0x7FF, bytes(64))]

  def stream(self):
    return b"".join(protocol.pack_can_packet(b, a, d, extended=a > 0x7FF, fd=len(d) > 8) for b, a, d in self.FRAMES)

  def test_cross_chunk_reassembly(self):
    s = self.stream()
    for step in (1, 3, 7, 64, len(s)):
      p = protocol.CanStreamParser()
      got = []
      for i in range(0, len(s), step):
        got += p.feed(s[i:i + step])
      self.assertEqual([(f.bus, f.addr, f.data) for f in got], self.FRAMES)
      self.assertTrue(got[2].extended and got[3].fd and not got[0].returned)
      self.assertEqual(p.buf, bytearray())

  def test_flags_and_dlc(self):
    f = protocol.CanStreamParser().feed(protocol.pack_can_packet(2, 0x488, bytes(12), returned=True, rejected=True,
                                                                 fd=True))[0]
    self.assertEqual((f.bus, f.addr, len(f.data), f.returned, f.rejected, f.fd), (2, 0x488, 12, True, True, True))
    self.assertEqual(protocol.DLC_TO_LEN[9:], (12, 16, 20, 24, 32, 48, 64))

  def test_corrupt_checksum_rejected(self):
    s = bytearray(self.stream())
    s[6 + 2 + 3] ^= 0x10  # payload byte of the second record
    p = protocol.CanStreamParser()
    got = p.feed(bytes(s))
    self.assertEqual(len(got), 1)
    self.assertTrue(p.needs_reset)
    self.assertEqual(p.checksum_errors, 1)
    p.reset()
    self.assertEqual([f.addr for f in p.feed(self.stream())], [a for _, a, _ in self.FRAMES])


# ------------------------------------------------------------------ 3. SPI framing


class FakeSpiPanda:
  """Mirror of firmware/bsp/drivers/spi.h spi_cs_rising + reply cache, with fault injection."""

  def __init__(self, handler):
    self.handler = handler
    self.queued = bytes([pc.SPI_SLAVE_READY])
    self.response_queued = False
    self.handled = None
    self.calls = 0
    self.resp = b""
    self.corrupt_next_response = 0
    self.not_ready = 0

  def __call__(self, tx):
    rx = (self.queued + bytes(len(tx)))[:len(tx)]
    if self.not_ready:
      self.not_ready -= 1
      return bytes(len(tx))  # host saw filler; the firmware treats this as a garbage request
    if self.response_queued:
      self.response_queued = False
      send = False
    else:
      send = self._process(tx)
    if send:
      r = bytearray(self.resp)
      if self.corrupt_next_response:
        self.corrupt_next_response -= 1
        r[-1] ^= 0xFF
      self.queued, self.response_queued = bytes(r), True
    else:
      self.queued = bytes([pc.SPI_SLAVE_READY])
    return rx

  def _process(self, rx):
    ep, pid, tx_len, rx_len = struct.unpack_from("<BIHH", rx, 0)
    n = 9 + tx_len + 4
    if n > len(rx) or struct.unpack_from("<I", rx, n - 4)[0] != crc32(rx[:n - 4]) or not 11 <= rx_len <= 4096:
      return False
    crc = struct.unpack_from("<I", rx, n - 4)[0]
    if self.handled != (pid, crc):
      self.calls += 1
      data = self.handler(ep, rx[9:9 + tx_len])[:rx_len - 11]
      body = struct.pack("<BIH", pc.SPI_ACK, pid, len(data)) + data
      self.resp = body + struct.pack("<I", crc32(body))
      self.handled = (pid, crc)
    return True


class TestSpi(unittest.TestCase):
  def make(self):
    pops = []

    def handler(ep, data):
      if ep == pc.SPI_ENDPOINT_INFO:
        return bytes(range(12)) + bytes([9, 0xCC])
      if ep == 0:
        req, p1, p2, length = struct.unpack("<BHHH", data)
        pops.append(req)
        return bytes([req, p1 & 0xFF]) * 3
      if ep == 1:
        return b"\xAA" * 2000
      return b""

    fw = FakeSpiPanda(handler)
    return pc.SpiTransport(xfer=fw, retry_sleep_s=0), fw, pops

  def test_info_and_control(self):
    t, fw, pops = self.make()
    self.assertEqual((t.hw_type, t.pid, t.bootstub), (9, pc.APP_PID, False))
    self.assertEqual(t.control_in(0xA2, 7, 0, 64), bytes([0xA2, 7]) * 3)
    self.assertEqual(len(t.bulk_in(4096)), pc.SPI_CAN_READ_MAX_LEN)
    with self.assertRaises(pc.BootstubOnly):
      t.bulk_out_ep2(b"x")

  def test_reply_cache_retry_runs_handler_once(self):
    t, fw, pops = self.make()
    fw.corrupt_next_response = 2  # two responses with a bad CRC: host resends the same id + CRC
    self.assertEqual(t.control_in(0xA0, 0, 0, 64), bytes([0xA0, 0]) * 3)
    self.assertEqual(pops, [0xA0])  # handler (e.g. telemetry pop) ran exactly once
    self.assertGreaterEqual(t.retries, 2)
    fw.not_ready = 1  # filler on the first transfer: the request is simply sent again
    self.assertEqual(t.control_in(0xA1, 0, 0, 36), bytes([0xA1, 0]) * 3)
    self.assertEqual(pops, [0xA0, 0xA1])

  def test_request_frame_layout(self):
    seen = []

    def xfer(tx):
      seen.append(bytes(tx))
      return bytes(len(tx))  # never ready

    with self.assertRaises(pc.TransportError):
      pc.SpiTransport(xfer=xfer, timeout_s=0.02, retry_sleep_s=0)
    ep, pid, tx_len, rx_len = struct.unpack_from("<BIHH", seen[0])
    self.assertEqual((ep, tx_len, rx_len, len(seen[0])), (0xF0, 0, 25, 13))
    self.assertEqual(struct.unpack_from("<I", seen[0], 9)[0], crc32(seen[0][:9]))
    self.assertTrue(all(s == seen[0] for s in seen if len(s) == 13))  # same id for every retry

  def test_init_failure_closes_transport_and_fd(self):
    closed = []

    class Xfer:
      def __call__(self, tx):
        return bytes(len(tx))  # never ready

      def close(self):
        closed.append(True)

    with self.assertRaises(pc.TransportError):
      pc.SpiTransport(xfer=Xfer(), timeout_s=0.01, retry_sleep_s=0)
    self.assertEqual(closed, [True])
    fds = []
    real_open = os.open

    def rec_open(path, flags, *a):
      fd = real_open(os.devnull, os.O_RDWR)  # flock works, the spidev ioctls fail with ENOTTY
      fds.append(fd)
      return fd

    with mock.patch.object(pc.os, "open", rec_open):
      with self.assertRaises(OSError):
        pc.SpidevXfer("/dev/spidev-test")
    self.assertEqual(len(fds), 1)
    with self.assertRaises(OSError):
      os.fstat(fds[0])  # closed on the failure path

  def test_spidev_exclusive_lock(self):
    with tempfile.NamedTemporaryFile() as f:
      held = os.open(f.name, os.O_RDWR)
      try:
        fcntl.flock(held, fcntl.LOCK_EX)
        with self.assertRaisesRegex(pc.TransportError, "in use"):
          pc.SpidevXfer(f.name)
      finally:
        os.close(held)

  def test_client_has_no_can_tx(self):
    names = [n for n in dir(pc.PandaMonitorClient) if not n.startswith("__")]
    for bad in ("send", "write", "can_send", "tx", "safety", "relay", "bootloader", "reset_mcu", "config_write"):
      self.assertFalse([n for n in names if bad in n.lower() and n not in ("reset_mirror", "send_alive_ping")], bad)
    self.assertFalse(any("bulk_out" in n or "control_out" in n for n in names))


class _FakeLink:
  def __init__(self, kind, hw_type, pid=pc.APP_PID, uid=b"\x01" * 12):
    self.kind, self.hw_type, self.pid, self.uid = kind, hw_type, pid, uid
    self.closed = False

  def close(self):
    self.closed = True


class TestAutoDiscovery(unittest.TestCase):
  def test_auto_prefers_usb_dos_over_present_spidev(self):
    spi = mock.Mock(side_effect=AssertionError("SPI must not be probed when a USB Panda exists"))
    with mock.patch.object(pc.os.path, "exists", return_value=True), \
         mock.patch.object(pc, "LibUsbTransport", return_value=_FakeLink("usb", 6)) as usb, \
         mock.patch.object(pc, "SpiTransport", spi):
      t = pc.open_transport("auto", (pc.APP_PID,))
    self.assertEqual((t.kind, t.hw_type), ("usb", 6))
    usb.assert_called_once()
    spi.assert_not_called()

  def test_auto_falls_back_to_spi_only_for_tres(self):
    no_usb = mock.Mock(side_effect=pc.NoPanda("none"))
    with mock.patch.object(pc.os.path, "exists", return_value=True), \
         mock.patch.object(pc, "LibUsbTransport", no_usb), \
         mock.patch.object(pc, "SpiTransport", return_value=_FakeLink("spi", 9)):
      self.assertEqual(pc.open_transport("auto", (pc.APP_PID,)).kind, "spi")
    bad = _FakeLink("spi", 6)  # SPI answering as a non-Tres board is not accepted
    with mock.patch.object(pc.os.path, "exists", return_value=True), \
         mock.patch.object(pc, "LibUsbTransport", no_usb), \
         mock.patch.object(pc, "SpiTransport", return_value=bad):
      with self.assertRaises(pc.NoPanda):
        pc.open_transport("auto", (pc.APP_PID,))
    self.assertTrue(bad.closed)
    with mock.patch.object(pc.os.path, "exists", return_value=False), \
         mock.patch.object(pc, "LibUsbTransport", no_usb):
      with self.assertRaises(pc.NoPanda):
        pc.open_transport("auto", (pc.APP_PID,))

  def test_auto_never_falls_back_when_usb_is_busy_or_ambiguous(self):
    for err in (pc.AmbiguousPanda("2 Pandas"), pc.TransportError("claim failed")):
      spi = mock.Mock()
      with mock.patch.object(pc.os.path, "exists", return_value=True), \
           mock.patch.object(pc, "LibUsbTransport", mock.Mock(side_effect=err)), \
           mock.patch.object(pc, "SpiTransport", spi):
        with self.assertRaises(type(err)):
          pc.open_transport("auto", (pc.APP_PID,))
      spi.assert_not_called()

  def test_choose(self):
    c = [("aa" * 12, 1), ("bb" * 12, 2)]
    with self.assertRaisesRegex(pc.AmbiguousPanda, "aaaa.*bbbb"):
      pc.choose(c)
    self.assertEqual(pc.choose(c, "BB" * 12), 2)
    with self.assertRaises(pc.NoPanda):
      pc.choose(c, "cc" * 12)
    self.assertEqual(pc.choose(c[:1]), 1)


# ------------------------------------------------------------------ 4. flasher


def sign_image(base, body_len=3000, version=2, seed=1, marker=b""):
  sign = _load(ROOT / "firmware" / "tools" / "sign.py", "fsd_sign")
  pem = (ROOT / "firmware" / "tools" / "certs" / "debug").read_bytes()
  der, _ = sign.read_der(base64.b64decode(b"".join(pem.splitlines()[1:-1])))
  vals = []
  while der:
    v, der = sign.read_der(der)
    vals.append(int.from_bytes(v, "big"))
  n, d = vals[1], vals[3]
  rnd = random.Random(seed)
  raw = struct.pack("<II", 0x20010000, base + 0x101) + bytes(rnd.getrandbits(8) for _ in range(body_len))
  dat = raw + marker + b"VERS" + struct.pack("<I", version)
  x = struct.pack("<I", len(dat)) + dat[4:]
  em = b"\x00\x01" + b"\xff" * 0x69 + b"\x00" + hashlib.sha1(dat[4:]).digest()
  return x + pow(int.from_bytes(em, "big"), d, n).to_bytes(128, "big")


def opener(*pandas):
  return lambda pids, uid=None: pc.MockTransport.open_one(pandas, pids, uid)


class TestFlash(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.black = sign_image(0x08004000, marker=b"fsd-hybrid-black-m3.4.0\0")
    cls.dos = sign_image(0x08004000)
    cls.tres = sign_image(0x08020000, seed=2)

  def run_flash(self, img, panda, **kw):
    logs = []
    rc = fp.flash(img, opener(panda), log=logs.append, wait_s=1.0, **kw)
    return rc, logs

  def test_validate(self):
    self.assertEqual(fp.validate_image(self.black, fp.DEFAULT_PUB), 3)
    self.assertEqual(fp.validate_image(self.dos, fp.DEFAULT_PUB), 6)
    self.assertEqual(fp.validate_image(self.tres, fp.DEFAULT_PUB), 9)
    for bad in (self.dos[:-1], self.dos[:200] + bytes([self.dos[200] ^ 1]) + self.dos[201:], b"\0" * 100):
      with self.assertRaises(fp.FlashError):
        fp.validate_image(bad, fp.DEFAULT_PUB)
    with self.assertRaises(fp.FlashError):  # VERS < 2
      fp.validate_image(sign_image(0x08004000, version=1), fp.DEFAULT_PUB)

  def test_built_firmware_images(self):
    found = 0
    for name, hw in (("fsd_hybrid_black_f4", 3), ("fsd_hybrid_dos_f4", 6), ("fsd_hybrid_tres_h7", 9)):
      p = ROOT / "firmware" / "build" / f"{name}.bin.signed"
      if p.exists():
        self.assertEqual(fp.validate_image(p.read_bytes(), fp.DEFAULT_PUB), hw)
        found += 1
    if not found:
      self.skipTest("firmware not built")

  def test_refuses_bad_image_before_touching_hardware(self):
    p = pc.MockPanda(6)
    bad = bytearray(self.dos)
    bad[-1] ^= 1
    with self.assertRaises(fp.FlashError):
      self.run_flash(bytes(bad), p)
    self.assertEqual(p.requests, [])

  def test_refuses_board_mismatch(self):
    for img, hw in ((self.black, 6), (self.dos, 3), (self.dos, 9), (self.tres, 6)):
      p = pc.MockPanda(hw)
      with self.assertRaisesRegex(fp.FlashError, "refusing"):
        self.run_flash(img, p)
      self.assertEqual([r[1] for r in p.requests], [0xC1])  # no 0xD1, no erase

  def test_sector_bounds(self):
    f4, h7 = fp.BOARDS[6]["sectors"], fp.BOARDS[9]["sectors"]
    self.assertEqual(fp.last_sector_for(100, f4), 1)
    self.assertEqual(fp.last_sector_for(16 * 1024, f4), 2)
    self.assertEqual(fp.last_sector_for(100 * 1024, h7), 1)
    self.assertEqual(fp.last_sector_for(300 * 1024, h7), 3)
    with self.assertRaises(fp.FlashError):
      fp.last_sector_for(16 * 3 * 1024 + 64 * 1024 + 256 * 1024, f4)  # would need sector 7
    with self.assertRaises(fp.FlashError):
      fp.last_sector_for(6 * 128 * 1024, h7)

  def test_full_flash_all_boards(self):
    for img, hw in ((self.black, 3), (self.dos, 6), (self.tres, 9)):
      p = pc.MockPanda(hw, version=b"old")
      rc, logs = self.run_flash(img, p)
      self.assertEqual(rc, 0)
      self.assertEqual(bytes(p.flash), img)
      self.assertEqual(p.erased, [1])
      self.assertNotIn(0, p.erased)
      seq = [(m, r) for m, r, _, _ in p.requests]
      self.assertIn(("app", 0xD1), seq)
      i = seq.index(("bootstub", 0xB1))
      self.assertEqual(seq[i - 1], ("bootstub", 0xB0))
      self.assertEqual(seq[i + 1:i + 3], [("bootstub", 0xB0), ("bootstub", 0xB2)])  # prog_ptr check, erase
      self.assertIn(("bootstub", 0xD8), seq)
      self.assertEqual(seq[-2:], [("app", 0xD6), ("app", 0xA2)])
      self.assertEqual(p.prog_ptr, fp.BOARDS[hw]["base"] + len(img))
      self.assertIn("flashed OK", logs[-1])

  def test_reset_and_dfu_gate(self):
    for state in range(6):
      for request in (0xD1, 0xD8):
        p = pc.MockPanda()
        p.status["state"] = state
        p.maint_unlocked = state in (3, 4)
        reply = pc.MockTransport(p).control_in(request, 1, 0, 1)
        self.assertEqual(reply, bytes([int(state in (3, 4))]))
        self.assertEqual(p.pending_disconnect, state not in (3, 4))

  def test_gpio_bootstub_sector1_only(self):
    p = pc.MockPanda()
    writes, downloads = [], []
    states = iter((2, 4, 5))

    def transfer(handle, kind, req, value, index, buf, size, timeout):
      self.assertEqual((value, index), (0, 0))
      if kind == 0x21:
        downloads.append((req, bytes(buf)))
      else:
        self.assertEqual((kind, req, size), (0xA1, 3, 6))
        buf.raw = bytes([0, 1, 0, 0, next(states), 0])
      return size

    def write(path, data):
      writes.append((path.parent.name, path.name, data))
      if writes.count(("gpio124", "value", "0")) == 2:
        p.mode = "bootstub"

    dfu = mock.Mock()
    dfu.usb_path.return_value = (1, b"port")
    dfu.lib.libusb_control_transfer.side_effect = transfer
    with mock.patch.object(pc.MockTransport, "usb_path", return_value=(1, b"port"), create=True), \
         mock.patch.object(pc, "UsbInterface", return_value=dfu) as usb, \
         mock.patch.object(Path, "exists", return_value=True), mock.patch.object(Path, "write_text", write), \
         mock.patch.object(fp.time, "sleep"):
      self.assertEqual(self.run_flash(self.dos, p, gpio_bootstub=True)[0], 0)
    usb.assert_called_once_with(0x0483, (0xDF11,))
    dfu.close.assert_called_once()
    self.assertEqual(downloads, [(1, b"\x41\x00\x40\x00\x08")])
    self.assertEqual([(pin, data) for pin, field, data in writes if field == "value"],
                     [("gpio134", "1"), ("gpio124", "1"), ("gpio124", "0"),
                      ("gpio134", "0"), ("gpio124", "1"), ("gpio124", "0")])
    self.assertEqual(writes[-2:], [("gpio134", "direction", "in"), ("gpio124", "direction", "in")])
    self.assertEqual((p.erased, bytes(p.flash)), ([1], self.dos))
    self.assertNotIn(0xD1, [r[1] for r in p.requests])
    self.assertEqual([r[1] for r in p.requests[-2:]], [0xD6, 0xA2])

  def test_gpio_recovery_fails_closed(self):
    p = pc.MockPanda()
    with mock.patch.object(pc.MockTransport, "usb_path", return_value=(1, b"port"), create=True), \
         mock.patch.object(Path, "exists", return_value=False), mock.patch.object(Path, "write_text") as write:
      self.run_flash(self.dos, p, gpio_bootstub=True, dry_run=True)
      with self.assertRaisesRegex(fp.FlashError, "C3 Dos"):
        self.run_flash(self.tres, pc.MockPanda(9), gpio_bootstub=True)
      with self.assertRaisesRegex(fp.FlashError, "gpio134"):
        self.run_flash(self.dos, p, gpio_bootstub=True)
      p.status["state"] = 4
      with self.assertRaisesRegex(fp.FlashError, "cooperative"):
        self.run_flash(self.dos, p, gpio_bootstub=True)
      write.assert_not_called()
    dfu = mock.Mock()
    dfu.usb_path.return_value = (2, b"wrong")
    with mock.patch.object(Path, "exists", return_value=True), mock.patch.object(fp.time, "sleep"), \
         mock.patch.object(Path, "write_text", autospec=True) as write, \
         mock.patch.object(pc, "UsbInterface", side_effect=[pc.NoPanda(), dfu]):
      for msg in ("0483:df11", "different USB port"):
        with self.assertRaisesRegex(fp.FlashError, msg):
          fp._gpio_bootstub((1, b"port"), -1)
        self.assertEqual([args[0][1] for args in write.call_args_list[-5:]], ["0", "1", "0", "in", "in"])
    dfu.lib.libusb_control_transfer.assert_not_called()
    self.assertFalse(p.erased)

  def test_locked_and_stock_and_bootstub_paths(self):
    p = pc.MockPanda(6)
    p.status["state"] = 3
    with self.assertRaisesRegex(fp.FlashError, "LOCKED_DRIVING"):
      self.run_flash(self.dos, p)
    self.assertEqual(p.erased, [])
    p = pc.MockPanda(6, stock=True)  # stock firmware: 0xD1 reboots, no reply
    self.assertEqual(self.run_flash(self.dos, p)[0], 0)
    p = pc.MockPanda(9)
    p.mode = "bootstub"
    self.assertEqual(self.run_flash(self.tres, p, skip_enter=True)[0], 0)
    p = pc.MockPanda(6)
    self.assertEqual(self.run_flash(self.dos, p, dry_run=True)[0], 0)
    self.assertEqual(p.flash, bytearray())

  def test_timeouts_for_unlock_erase_and_write(self):
    p = pc.MockPanda(6)
    self.run_flash(self.dos, p)
    by_req = {}
    for mode, req, to in p.timeouts:
      by_req.setdefault((mode, req), set()).add(to)
    self.assertEqual(by_req[("bootstub", 0xB1)], {fp.UNLOCK_TIMEOUT_MS})
    self.assertEqual(by_req[("bootstub", 0xB2)], {5000})
    self.assertEqual(by_req[("bootstub", "ep2")], {2000})
    self.assertEqual(by_req[("app", 0xA2)], {None})  # ordinary reads keep the 500 ms default

  def test_refuses_ambiguous_dual_panda(self):
    a, b = pc.MockPanda(6, uid=b"\xaa" * 12), pc.MockPanda(6, uid=b"\xbb" * 12)
    with self.assertRaisesRegex(pc.AmbiguousPanda, "aaaa.*bbbb"):
      fp.flash(self.dos, opener(a, b), log=lambda m: None, wait_s=1.0)
    self.assertEqual((a.requests, b.requests), ([], []))

  def test_pinned_uid_never_erases_the_other_panda(self):
    target, decoy = pc.MockPanda(6, uid=b"\xaa" * 12), pc.MockPanda(6, uid=b"\xbb" * 12)
    decoy.mode = "bootstub"  # a second Panda already sitting in its bootstub
    rc = fp.flash(self.dos, opener(target, decoy), log=lambda m: None, wait_s=1.0, uid=target.uid.hex())
    self.assertEqual(rc, 0)
    self.assertEqual((target.erased, bytes(target.flash)), ([1], self.dos))
    self.assertEqual((decoy.erased, decoy.flash, decoy.requests), ([], bytearray(), []))
    # the target vanishes after 0xD1 while the decoy bootstub stays: time out, never flash the decoy
    target, decoy = pc.MockPanda(6, uid=b"\xaa" * 12), pc.MockPanda(6, uid=b"\xbb" * 12)
    decoy.mode = "bootstub"
    real = target.control

    def vanish(t, req, value, index):
      r = real(t, req, value, index)
      if req == 0xD1:
        target.connected = False
      return r

    target.control = vanish
    with self.assertRaisesRegex(fp.FlashError, "re-enumerate as the bootstub"):
      fp.flash(self.dos, opener(target, decoy), log=lambda m: None, wait_s=0.3, uid=target.uid.hex())
    self.assertEqual((decoy.erased, decoy.requests), ([], []))

  def test_reconnect_identity_mismatch_refused(self):
    p = pc.MockPanda(6, uid=b"\xaa" * 12)

    def lying_open(pids, uid=None):
      t = pc.MockTransport.open_one([p], pids, uid)
      if t.bootstub:
        t.uid = b"\xcc" * 12  # serial says another board: 0xC3 cross-check must refuse
      return t

    with self.assertRaisesRegex(fp.FlashError, "UID"):
      fp.flash(self.dos, lying_open, log=lambda m: None, wait_s=0.5)
    self.assertEqual(p.erased, [])

  def test_d1_error_reply_refuses_without_waiting(self):
    p = pc.MockPanda(6)
    p.status["state"] = 4
    t0 = time.monotonic()
    with self.assertRaisesRegex(fp.FlashError, "0xD1 refused"):
      fp.flash(self.dos, opener(p), log=lambda m: None, wait_s=5.0)
    self.assertLess(time.monotonic() - t0, 2.0)
    self.assertEqual(p.mode, "app")

  def test_strict_replies_alignment_and_version(self):
    with self.assertRaisesRegex(fp.FlashError, "multiple of 4"):
      with mock.patch.object(fp, "validate_image", return_value=6):
        fp.flash(self.dos + b"\x00", opener(pc.MockPanda(6)), log=lambda m: None)
    p = pc.MockPanda(6)
    p.version_after_flash = b"incorrect"
    with self.assertRaisesRegex(fp.FlashError, "version 'incorrect'"):
      self.run_flash(self.dos, p)
    p = pc.MockPanda(6)
    p.version_after_flash = b"incorrect"
    self.assertEqual(self.run_flash(self.dos, p, expect_version="incorrect")[0], 0)
    p = pc.MockPanda(6)
    real = p.control

    def bad_erase(t, req, value, index):
      r = real(t, req, value, index)
      if p.mode == "bootstub" and req == 0xB2:
        r = bytes([0x00]) + r[1:]  # resp[0] must be 0xFF
      return r

    p.control = bad_erase
    with self.assertRaisesRegex(fp.FlashError, "malformed flasher reply"):
      self.run_flash(self.dos, p)
    p = pc.MockPanda(6)
    real2 = p.control

    def bad_unlock(t, req, value, index):
      r = real2(t, req, value, index)
      if req == 0xB1:
        p.prog_ptr = 0x08000000  # unlock did not move prog_ptr to the app base
      return r

    p.control = bad_unlock
    with self.assertRaisesRegex(fp.FlashError, "prog_ptr"):
      self.run_flash(self.dos, p)
    self.assertEqual(p.erased, [])

  def test_ep2_refused_outside_bootstub(self):
    with self.assertRaises(pc.BootstubOnly):
      pc.MockTransport(pc.MockPanda(6)).bulk_out_ep2(b"\0" * 4)


# ------------------------------------------------------------------ 5. monitor daemon


class FakeClock:
  def __init__(self):
    self.mono = 5_000_000_000
    self.wall = 1_700_000_000_000_000_000

  def __call__(self):
    return self.mono, self.wall

  def advance(self, s):
    self.mono += int(s * 1e9)
    self.wall += int(s * 1e9)


def feed_panda(p, n_telem=5, n_steer=20):
  for i in range(n_telem):
    p.telemetry.append(telem(seq=i + 1))
  for i in range(n_steer):
    p.steer.append(steer(seq=i + 1))
  frames = [(0, 0x257, bytes(8)), (2, 0x39B, bytes(8)), (0, 0x123, b"\x01\x02\x03"), (1, 0x700, b"")]
  for b, a, d in frames * 10:
    p.mirror += protocol.pack_can_packet(b, a, d)
  p.mirror += protocol.pack_can_packet(0, 0x18DAF110, bytes(8), extended=True)   # not FSDCANL1-representable
  p.mirror += protocol.pack_can_packet(2, 0x488, bytes(8), returned=True)        # TX receipt: skipped


class TestMonitorDaemon(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.dir = Path(self.tmp.name)
    os.environ.pop("FSD_LIVE_STATE", None)

  def tearDown(self):
    self.tmp.cleanup()

  def test_session_files_and_rlog_replay(self):
    p = pc.MockPanda(6)
    feed_panda(p)
    clk = FakeClock()
    d = md.MonitorDaemon(self.dir, open_fn=lambda: pc.MockTransport(p), min_free_mb=0, alive_ping=True,
                         clock_fn=clk, log=lambda m: None)
    d.connect()
    self.assertEqual(p.mirror_resets, 1)
    health = mock.Mock(wraps=d.client.get_can_health)
    d.client.get_can_health = health
    sdir = d.session.dir
    self.assertEqual(common.read_active_session(self.dir), sdir)
    for _ in range(30):
      d.step()
      clk.advance(0.05)
    d.disconnect()
    self.assertIsNone(common.read_active_session(self.dir))

    meta = json.loads((sdir / "session.json").read_text())
    for k in ("start_mono_ns", "start_wall_ns", "panda_ts_us", "hw_type", "fw_version", "uid"):
      self.assertIn(k, meta)
    self.assertEqual((meta["hw_type"], meta["fw_version"]), (6, "fsd-hybrid-m2a"))
    self.assertEqual(meta["counts"]["telemetry"], 5)
    self.assertEqual(meta["counts"]["steer_events"], 20)
    self.assertEqual(meta["counts"]["can"], 40)
    self.assertEqual(meta["counts"]["can_skipped"], 2)
    self.assertGreater(meta["end_mono_ns"], meta["start_mono_ns"])
    self.assertGreaterEqual(p.pings, 1)

    rows = (sdir / "telemetry.csv").read_text().splitlines()
    self.assertEqual(rows[0].split(","), ["mono_ns", "wall_ns"] + protocol.TELEMETRY_CSV_FIELDS)
    self.assertEqual(len(rows), 6)
    self.assertEqual(len((sdir / "steer_events.csv").read_text().splitlines()), 21)
    st = [json.loads(line) for line in (sdir / "status.jsonl").read_text().splitlines()]
    self.assertTrue(st and st[0]["state_name"] == "PASSTHROUGH" and "mono_ns" in st[0])

    can = (sdir / "can.canlog").read_bytes()
    self.assertEqual(can[:8], b"FSDCANL1")
    self.assertEqual((len(can) - 8) % 16, 0)
    r = subprocess.run([sys.executable, str(ROOT / "tools" / "rlog_replay.py"), str(sdir / "can.canlog"),
                        "--passthrough-only"], capture_output=True, text=True, cwd=ROOT, timeout=120)
    self.assertEqual(r.returncode, 0, r.stderr)
    self.assertEqual(json.loads(r.stdout)["frames"], 40)

    live = json.loads(common.live_state_path(self.dir).read_text())
    self.assertEqual(live["status"]["hw_type"], 6)
    self.assertEqual(health.call_args_list, [mock.call(0), mock.call(1), mock.call(2)] * 3)
    self.assertEqual(live["can_health"], [protocol.parse_can_health(bytes(64))] * 3)
    self.assertEqual([row["can_health"] for row in st], [live["can_health"]] * 3)
    self.assertEqual(len(live["telemetry"]), 5)
    self.assertEqual(live["can_summary"]["rx_total"], [21, 10, 11])  # live view counts every mirrored frame

  def test_corrupt_records_and_mirror_resync(self):
    p = pc.MockPanda(6)
    bad = bytearray(telem(seq=1))
    bad[30] ^= 1
    p.telemetry.extend([bytes(bad), telem(seq=2)])
    s = bytearray(protocol.pack_can_packet(0, 0x100, b"\x01"))
    s[-1] ^= 1
    p.mirror += s
    d = md.MonitorDaemon(self.dir, open_fn=lambda: pc.MockTransport(p), min_free_mb=0, clock_fn=FakeClock(),
                         log=lambda m: None)
    d.connect()
    d.step()
    self.assertEqual(d.live.errors["protocol"], 1)
    self.assertEqual(d.live.errors["can_checksum"], 1)
    self.assertEqual(p.mirror_resets, 2)
    self.assertEqual([r["seq"] for r in d.live.telemetry], [2])
    d.disconnect()

  def test_reconnect_after_unplug(self):
    p = pc.MockPanda(9)
    d = md.MonitorDaemon(self.dir, open_fn=lambda: pc.MockTransport(p), min_free_mb=0, log=lambda m: None)
    stop = threading.Event()
    th = threading.Thread(target=d.run, args=(stop,), daemon=True)
    th.start()
    try:
      self.assertTrue(_wait(lambda: d.live.connected))
      p.connected = False
      self.assertTrue(_wait(lambda: not d.live.connected))
      time.sleep(1.1)  # session ids have 1 s resolution; keep the test deterministic
      p.connected = True
      self.assertTrue(_wait(lambda: d.live.connected, 5))
      self.assertTrue(th.is_alive())
    finally:
      stop.set()
      th.join(5)
    self.assertEqual(len(list((self.dir / "sessions").iterdir())), 2)
    self.assertGreaterEqual(d.live.errors["transport"], 1)

  def test_disk_quota_rotation(self):
    root = self.dir / "sessions"
    vroot = self.dir / "video_sessions"
    old = time.time() - 3600
    names = ["20240101_000000", "20240102_000000", "20240103_000000"]
    for n in names:
      (root / n).mkdir(parents=True)
      (root / n / "can.canlog").write_bytes(b"x")
      os.utime(root / n / "can.canlog", (old, old))
      os.utime(root / n, (old, old))
    (vroot / "20240101_120000").mkdir(parents=True)
    os.utime(vroot / "20240101_120000", (old, old))
    (root / "20250101_000000").mkdir()  # fresh: in use, never pruned
    free = {"mb": 100}

    def free_fn(_):
      return free["mb"]

    def on_prune(_msg):  # each deletion frees 100 MB
      free["mb"] += 100

    deleted = common.prune_oldest(self.dir, 300, keep=[root / names[1]], free_fn=free_fn, log=on_prune)
    self.assertEqual([p.name for p in deleted], ["20240101_000000", "20240101_120000"])
    self.assertTrue((root / names[1]).exists() and (root / names[2]).exists())
    self.assertTrue((root / "20250101_000000").exists())
    self.assertEqual(common.prune_oldest(self.dir, 300, free_fn=free_fn), [])  # enough space now

  def _old_dir(self, path):
    path.mkdir(parents=True)
    (path / "f").write_bytes(b"x")
    old = time.time() - 3600
    os.utime(path / "f", (old, old))
    os.utime(path, (old, old))
    return path

  def test_prune_rejects_symlinks_and_non_sessions(self):
    outside = self._old_dir(self.dir / "outside" / "20200101_000000")
    root = self.dir / "data"
    (root / "sessions").mkdir(parents=True)
    (root / "sessions" / "20200101_000001").symlink_to(outside, target_is_directory=True)
    keep_me = [self._old_dir(root / "sessions" / n) for n in ("notes", "20200101_00000", "x20200101_000000")]
    real = self._old_dir(root / "sessions" / "20200101_000002_3")
    deleted = common.prune_oldest(root, 1, free_fn=lambda _: 0, log=lambda m: None)
    self.assertEqual(deleted, [real])
    self.assertTrue(outside.exists() and all(k.exists() for k in keep_me))
    # a symlinked sessions root or data dir is never pruned at all
    link_root = self.dir / "data2"
    link_root.mkdir()
    self._old_dir(self.dir / "elsewhere" / "20200101_000000")
    (link_root / "sessions").symlink_to(self.dir / "elsewhere", target_is_directory=True)
    self.assertEqual(common.prune_oldest(link_root, 1, free_fn=lambda _: 0, log=lambda m: None), [])
    (self.dir / "data3").symlink_to(self.dir / "data2", target_is_directory=True)
    self.assertEqual(common.prune_oldest(self.dir / "data3", 1, free_fn=lambda _: 0, log=lambda m: None), [])
    self.assertTrue((self.dir / "elsewhere" / "20200101_000000").exists())

  def test_prune_skips_active_writers(self):
    mon = self._old_dir(self.dir / "sessions" / "20200101_000000")
    vid = self._old_dir(self.dir / "video_sessions" / "20200101_000001")
    stale = self._old_dir(self.dir / "video_sessions" / "20200101_000002")
    m1, m2 = common.ActiveMarker(mon, "monitor"), common.ActiveMarker(vid, "video")
    (stale / ".active_video").write_text("")  # left by a crashed writer: not locked
    old = time.time() - 3600
    for f in (mon / ".active_monitor", vid / ".active_video", stale / ".active_video", mon, vid, stale):
      os.utime(f, (old, old))  # quiet for QUIET_S: only the marker locks can protect them
    try:
      deleted = common.prune_oldest(self.dir, 1, free_fn=lambda _: 0, log=lambda m: None)
      self.assertEqual(deleted, [stale])
      self.assertTrue(mon.exists() and vid.exists())
    finally:
      m1.release()
      m2.release()
    later = time.time() + 2 * common.QUIET_S  # releasing a marker touches the dir: quiet period first
    self.assertEqual(common.prune_oldest(self.dir, 1, now=later, free_fn=lambda _: 0, log=lambda m: None),
                     [mon, vid])
    self.assertTrue((self.dir / ".prune.lock").exists())

  def test_session_writer_holds_active_marker(self):
    p = pc.MockPanda(6)
    d = md.MonitorDaemon(self.dir, open_fn=lambda: pc.MockTransport(p), min_free_mb=0, log=lambda m: None)
    d.connect()
    sdir = d.session.dir
    self.assertTrue(common.is_active(sdir))
    d.disconnect()
    self.assertFalse(common.is_active(sdir))
    self.assertFalse((sdir / ".active_monitor").exists())

  def test_disconnect_clears_live_status(self):
    p = pc.MockPanda(6)
    feed_panda(p)
    d = md.MonitorDaemon(self.dir, open_fn=lambda: pc.MockTransport(p), min_free_mb=0, clock_fn=FakeClock(),
                         log=lambda m: None)
    d.connect()
    d.step()
    snap = d.live.snapshot()
    self.assertTrue(snap["connected"] and snap["status"] and snap["telemetry"])
    self.assertIn("snapshot_mono_ns", snap)
    self.assertAlmostEqual(snap["snapshot_wall_s"], time.time(), delta=5)
    d.disconnect()
    snap = d.live.snapshot()
    self.assertIsNone(snap["can_health"])
    self.assertEqual((snap["connected"], snap["status"], snap["telemetry"], snap["can_summary"]["messages"]),
                     (False, None, [], []))
    self.assertIsNotNone(snap["disconnected_at_mono_ns"])
    d.write_live()
    live = json.loads(common.live_state_path(self.dir).read_text())
    self.assertEqual((live["connected"], live["status"]), (False, None))


def _wait(cond, timeout=3.0):
  deadline = time.monotonic() + timeout
  while time.monotonic() < deadline:
    if cond():
      return True
    time.sleep(0.02)
  return False


# ------------------------------------------------------------------ 6/7. video recorder + web UI


class TestVideoRecorder(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.dir = Path(self.tmp.name)

  def tearDown(self):
    self.tmp.cleanup()

  def test_synthetic_segments(self):
    rec = vr.VideoRecorder(self.dir, segment_s=0.3, backend="synthetic", fps=20, min_free_mb=0, log=lambda m: None)
    rec.run(threading.Event(), max_segments=2)
    (vdir,) = list((self.dir / "video_sessions").iterdir())
    idx = [json.loads(line) for line in (vdir / "video_index.jsonl").read_text().splitlines()]
    self.assertEqual(len(idx), 2)
    for k in ("file", "start_mono_ns", "end_mono_ns", "start_wall_ns", "backend", "device", "width", "height",
              "fps", "frames", "bytes"):
      self.assertIn(k, idx[0])
    self.assertLess(idx[0]["end_mono_ns"], idx[1]["start_mono_ns"])
    for e in idx:
      self.assertLessEqual(e["start_mono_ns"], e["end_mono_ns"])
      data = (vdir / e["file"]).read_bytes()
      self.assertEqual((data[:4], data[8:12], len(data), e["bytes"]), (b"RIFF", b"AVI ", len(data), len(data)))
      self.assertEqual(struct.unpack_from("<I", data, 4)[0], len(data) - 8)
      self.assertIn(b"idx1", data)
      with open(vdir / e["file"], "rb") as f:
        offs = list(vr.iter_avi_frames(f))
      self.assertEqual(len(offs), e["frames"])
      self.assertGreater(e["frames"], 2)
      self.assertEqual(data[offs[0][0]:offs[0][0] + 2], b"\xff\xd8")
      self.assertEqual(data[offs[-1][0] + offs[-1][1] - 2:offs[-1][0] + offs[-1][1]], b"\xff\xd9")
      ts = struct.unpack(f"<{e['frames']}Q", (vdir / f"{e['file']}.ts").read_bytes())
      self.assertEqual(list(ts), sorted(ts))
      self.assertEqual((ts[0], ts[-1]), (e["start_mono_ns"], e["end_mono_ns"]))
    self.assertEqual(json.loads((self.dir / "video_status.json").read_text())["status"], "stopped")

  def test_follows_active_session(self):
    sdir = self.dir / "sessions" / "20240101_000000"
    sdir.mkdir(parents=True)
    (self.dir / "active_session").write_text(sdir.name)
    rec = vr.VideoRecorder(self.dir, segment_s=0.15, backend="synthetic", fps=20, min_free_mb=0, log=lambda m: None)
    rec.run(threading.Event(), max_segments=1)
    self.assertTrue((sdir / "video_index.jsonl").exists())
    self.assertFalse((self.dir / "video_sessions").exists())

  def test_standby_without_uvc_camera(self):
    nodes = [{"node": "/dev/video0", "name": "cam-req-mgr", "capture": False},
             {"node": "/dev/video1", "name": "cam_sync", "capture": False}]
    rec = vr.VideoRecorder(self.dir, backend="auto", log=lambda m: None, scan_fn=lambda: nodes)
    stop = threading.Event()
    th = threading.Thread(target=rec.run, args=(stop,), daemon=True)
    th.start()
    status = self.dir / "video_status.json"
    self.assertTrue(_wait(lambda: status.exists()))
    st = json.loads(status.read_text())
    self.assertEqual(st["status"], "no_uvc_camera_csi_detected")
    self.assertEqual([n["node"] for n in st["nodes"]], ["/dev/video0", "/dev/video1"])
    self.assertTrue(th.is_alive())  # stays up in standby, no crash loop
    stop.set()
    th.join(5)

  def test_scan_skips_qualcomm_nodes(self):
    sysfs = self.dir / "sys"
    for node, name in (("video0", "cam-req-mgr"), ("video1", "cam_sync"), ("video2", "sde_rotator"),
                       ("video32", "qcom,vidc"), ("video3", "USB Camera: USB Camera"), ("video4", "USB meta")):
      (sysfs / node).mkdir(parents=True)
      (sysfs / node / "name").write_text(name + "\n")
    caps = {"/dev/video3": vr.V4L2_CAP_VIDEO_CAPTURE | vr.V4L2_CAP_STREAMING, "/dev/video4": 0x00800000}
    probed = []

    def cap_fn(path):
      probed.append(path)
      return {"driver": "uvcvideo", "card": "cam", "device_caps": caps[path]}

    nodes = vr.scan_video_nodes(sysfs, "/dev", cap_fn)
    self.assertEqual(sorted(probed), ["/dev/video3", "/dev/video4"])
    self.assertEqual([n["node"] for n in nodes if n["capture"]], ["/dev/video3"])
    rec = vr.VideoRecorder(self.dir, backend="v4l2", scan_fn=lambda: nodes, log=lambda m: None)
    self.assertEqual(rec.resolve()[:2], ("v4l2", "/dev/video3"))

  def test_reserve_enforced_mid_capture(self):
    calls = {"n": 0}

    def free_fn(_):
      calls["n"] += 1
      return 1000 if calls["n"] <= 3 else 10  # disk fills up while recording

    rec = vr.VideoRecorder(self.dir, segment_s=30, backend="synthetic", min_free_mb=100, log=lambda m: None,
                           free_fn=free_fn)
    t0 = time.monotonic()
    rec.record_segment(vr.SyntheticCapture(fps=500), "synthetic", "synthetic", _Stopper())
    self.assertLess(time.monotonic() - t0, 10)
    self.assertEqual(rec.status["status"], "disk_full")
    (vdir,) = list((self.dir / "video_sessions").iterdir())
    (e,) = [json.loads(line) for line in (vdir / "video_index.jsonl").read_text().splitlines()]
    self.assertLessEqual(e["frames"], 3 * vr.RESERVE_CHECK_FRAMES)  # cut at a reserve check, file closed cleanly
    self.assertFalse(common.is_active(vdir))
    # never starts below the reserve
    rec2 = vr.VideoRecorder(self.dir, segment_s=30, backend="synthetic", min_free_mb=100, log=lambda m: None,
                            free_fn=lambda _: 99)
    rec2.record_segment(vr.SyntheticCapture(fps=500), "synthetic", "synthetic", _Stopper())
    self.assertEqual((rec2.status["status"], rec2.segments), ("disk_full", 0))

  def test_segment_size_cap(self):
    rec = vr.VideoRecorder(self.dir, segment_s=30, backend="synthetic", min_free_mb=0, log=lambda m: None,
                           max_segment_mb=0.05)
    t0 = time.monotonic()
    rec.record_segment(vr.SyntheticCapture(fps=500), "synthetic", "synthetic", threading.Event())
    self.assertLess(time.monotonic() - t0, 10)
    (vdir,) = list((self.dir / "video_sessions").iterdir())
    (e,) = [json.loads(line) for line in (vdir / "video_index.jsonl").read_text().splitlines()]
    self.assertLess(e["bytes"], 0.05 * 1024 * 1024 + 64 * 1024)

  def test_v4l2_failure_closes_fd(self):
    fds = []
    real_open = os.open

    def rec_open(path, flags, *a):
      fd = real_open(os.devnull, os.O_RDWR)
      fds.append(fd)
      return fd

    with mock.patch.object(vr.os, "open", rec_open):
      with self.assertRaises(OSError):
        vr.V4l2Capture("/dev/video-test", 640, 480, 30)
    with self.assertRaises(OSError):
      os.fstat(fds[0])

  def test_disk_pruning_and_full(self):
    old_dir = self.dir / "video_sessions" / "20200101_000000"
    old_dir.mkdir(parents=True)
    old = time.time() - 3600
    os.utime(old_dir, (old, old))
    rec = vr.VideoRecorder(self.dir, segment_s=0.1, backend="synthetic", min_free_mb=1e12, log=lambda m: None)
    rec.record_segment(vr.SyntheticCapture(), "synthetic", "synthetic", _Stopper())
    self.assertFalse(old_dir.exists())
    self.assertEqual(rec.status["status"], "disk_full")
    self.assertEqual(rec.segments, 0)


class _Stopper(threading.Event):
  def wait(self, timeout=None):  # do not sleep in the disk-full back-off
    return True


class TestWebUi(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    os.environ.pop("FSD_LIVE_STATE", None)
    cls.tmp = tempfile.TemporaryDirectory()
    cls.dir = Path(cls.tmp.name)
    p = pc.MockPanda(9)
    feed_panda(p, n_telem=8, n_steer=10)
    d = md.MonitorDaemon(cls.dir, open_fn=lambda: pc.MockTransport(p), min_free_mb=0, log=lambda m: None)
    d.connect()
    cls.sid = d.session.id
    for _ in range(10):
      d.step()
      time.sleep(0.01)
    vr.VideoRecorder(cls.dir, segment_s=0.2, backend="synthetic", fps=20, min_free_mb=0,
                     log=lambda m: None).run(threading.Event(), max_segments=1)
    d.write_live()
    d.disconnect()
    cls.srv = web_ui.make_server(cls.dir, "127.0.0.1", 0)
    cls.port = cls.srv.server_address[1]
    threading.Thread(target=cls.srv.serve_forever, daemon=True).start()

  @classmethod
  def tearDownClass(cls):
    cls.srv.shutdown()
    cls.srv.server_close()
    cls.tmp.cleanup()

  def get(self, path, headers=None):
    c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=10)
    c.request("GET", path, headers=headers or {})
    r = c.getresponse()
    body = r.read()
    c.close()
    return r.status, dict(r.getheaders()), body

  def test_index_is_self_contained(self):
    code, h, body = self.get("/")
    self.assertEqual(code, 200)
    self.assertIn("text/html", h["Content-Type"])
    html = body.decode()
    self.assertIn("fsd-hybrid monitor", html)
    for ext in ("http://", "https://", "//cdn", "@import", "<link"):
      self.assertNotIn(ext, html.replace("http://localhost", ""))

  def test_live_and_meta(self):
    code, _, body = self.get("/api/live")
    live = json.loads(body)
    self.assertEqual(code, 200)
    self.assertEqual(live["status"]["hw_type"], 9)
    self.assertEqual(len(live["telemetry"]), 8)
    self.assertEqual(live["video"]["status"], "stopped")
    enums = json.loads(self.get("/api/meta")[2])["enums"]
    self.assertEqual(enums["state"]["5"], "FAULT_BYPASS")

  def test_sessions_and_series(self):
    sessions = json.loads(self.get("/api/sessions")[2])
    s = next(x for x in sessions if x["id"] == self.sid)
    self.assertEqual((s["telemetry_rows"], s["steer_event_rows"], s["can_frames"]), (8, 10, 40))
    self.assertEqual((s["hw_type"], s["video_clips"]), (9, 1))
    t = json.loads(self.get(f"/api/sessions/{self.sid}/telemetry")[2])
    self.assertEqual(t["rows"], 8)
    self.assertEqual(t["columns"]["v_ego_mps"][0], 20.0)
    self.assertEqual(len(json.loads(self.get(f"/api/sessions/{self.sid}/telemetry?max_points=4")[2])
                         ["columns"]["seq"]), 4)
    st = json.loads(self.get(f"/api/sessions/{self.sid}/status")[2])
    self.assertTrue(st and st[0]["hw_type"] == 9 and "mono_ns" in st[0])
    e = json.loads(self.get(f"/api/sessions/{self.sid}/steer_events")[2])
    self.assertEqual(e["columns"]["dest_bus"][0], 0)
    self.assertEqual(len(e["columns"]["mono_ns"]), 10)

  def test_video_range_and_frames(self):
    idx = json.loads(self.get(f"/api/sessions/{self.sid}/video_index")[2])
    self.assertEqual(len(idx), 1)
    url = f"/api/sessions/{self.sid}/video/{idx[0]['file']}"
    code, h, full = self.get(url)
    self.assertEqual((code, h["Accept-Ranges"], len(full)), (200, "bytes", idx[0]["bytes"]))
    code, h, part = self.get(url, {"Range": "bytes=0-99"})
    self.assertEqual((code, part, h["Content-Range"]), (206, full[:100], f"bytes 0-99/{len(full)}"))
    code, _, tail = self.get(url, {"Range": "bytes=-10"})
    self.assertEqual((code, tail), (206, full[-10:]))
    self.assertEqual(self.get(url, {"Range": f"bytes={len(full)}-"})[0], 416)
    code, h, jpeg = self.get(f"{url}?at_mono_ns={idx[0]['start_mono_ns']}")
    self.assertEqual((code, h["Content-Type"], jpeg[:2]), (200, "image/jpeg", b"\xff\xd8"))
    ts = struct.unpack("<2Q", (self.dir / "sessions" / self.sid / f"{idx[0]['file']}.ts").read_bytes()[:16])
    self.assertNotEqual(jpeg, self.get(f"{url}?at_mono_ns={ts[1]}")[2])  # a different frame

  def test_max_points_clamped_and_streamed(self):
    path = self.dir / "big.csv"
    with open(path, "w") as f:
      f.write("a,b\n")
      for i in range(20000):
        f.write(f"{i},{i * 2}\n")
    r = web_ui.read_csv_columns(path, web_ui.MAX_POINTS)
    self.assertEqual((r["rows"], len(r["columns"]["a"]), r["stride"]), (20000, 5000, 4))
    self.assertEqual(r["columns"]["b"][:2], [0, 8])
    t = json.loads(self.get(f"/api/sessions/{self.sid}/telemetry?max_points=999999")[2])
    self.assertEqual(len(t["columns"]["seq"]), 8)
    self.assertEqual(len(json.loads(self.get(f"/api/sessions/{self.sid}/telemetry?max_points=0")[2])
                         ["columns"]["seq"]), 1)
    self.assertEqual(self.get(f"/api/sessions/{self.sid}/telemetry?max_points=abc")[0], 400)

  def test_stale_and_disconnected_live(self):
    now = time.time()
    fresh = {"connected": True, "status": {"state": 2}, "snapshot_wall_s": now, "telemetry": [1]}
    self.assertEqual(web_ui.fresh_live(fresh, now)["status"], {"state": 2})
    for state in (dict(fresh, snapshot_wall_s=now - 10), dict(fresh, snapshot_wall_s=None), None):
      out = web_ui.fresh_live(state, now)
      self.assertEqual((out["connected"], out["stale"], out["status"], out["telemetry"]), (False, True, None, []))
    out = web_ui.fresh_live(dict(fresh, connected=False), now)
    self.assertEqual((out["connected"], out["stale"], out["status"]), (False, False, None))
    with tempfile.TemporaryDirectory() as tmp:
      common.atomic_write_json(Path(tmp) / "live_state.json", dict(fresh, snapshot_wall_s=now - 60))
      live = web_ui.Dashboard(tmp).live()
      self.assertEqual((live["connected"], live["stale"], live["status"]), (False, True, None))
    html = web_ui.INDEX_HTML
    for needle in ("DISCONNECTED / STALE", "AbortController", "clearTimeout(pollTimer)", "g!==GEN"):
      self.assertIn(needle, html)

  def test_bounded_workers_and_loopback_default(self):
    srv = web_ui.make_server(self.dir, "127.0.0.1", 0, max_workers=1)
    port = srv.server_address[1]
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
      hog = socket.create_connection(("127.0.0.1", port))  # sends nothing: holds the only worker
      time.sleep(0.2)
      c = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
      c.request("GET", "/api/meta")
      self.assertEqual(c.getresponse().status, 503)
      c.close()
      hog.close()
      self.assertTrue(_wait(lambda: self._status(port) == 200, 5))
    finally:
      srv.shutdown()
      srv.server_close()
    self.assertEqual(web_ui.Handler.timeout, 10.0)
    self.assertEqual(inspect.signature(web_ui.make_server).parameters["host"].default, "127.0.0.1")
    for mod in (web_ui, md):
      self.assertIn('ap.add_argument("--host", default="127.0.0.1"', Path(mod.__file__).read_text())

  @staticmethod
  def _status(port):
    try:
      c = http.client.HTTPConnection("127.0.0.1", port, timeout=2)
      c.request("GET", "/api/meta")
      code = c.getresponse().status
      c.close()
      return code
    except OSError:
      return None

  def test_path_traversal_rejected(self):
    for path in ("/api/sessions/../../etc/passwd/telemetry", "/api/sessions/..%2F..%2Fetc/telemetry",
                 f"/api/sessions/{self.sid}/video/..%2Fsession.json", f"/api/sessions/{self.sid}/video/.hidden",
                 f"/api/sessions/{self.sid}/video/%2Fetc%2Fpasswd", "/api/sessions/not_a_session/telemetry",
                 "/etc/passwd", f"/api/sessions/{self.sid}/video/nope.avi"):
      code = self.get(path)[0]
      self.assertIn(code, (400, 404), path)


# ------------------------------------------------------------------ 8. zero-dependency rule


class TestZeroDependency(unittest.TestCase):
  def test_no_openpilot_stack_references(self):
    for p in sorted((ROOT / "host").rglob("*")):
      if p.is_file() and p.suffix in (".py", ".sh", ".md"):
        text = p.read_text().lower()
        for word in ("opendbc", "cereal", "pandad"):
          self.assertNotIn(word, text, p)
        if p.suffix == ".py":
          self.assertNotIn("openpilot", text, p)
        else:  # deployment scripts may name /data/openpilot, never import from it
          self.assertNotIn("pythonpath=/data/openpilot", text.replace(" ", ""), p)

  def test_stdlib_only_imports(self):
    base_allowed = set(sys.stdlib_module_names) | {"host"}
    # screen_ui.py lazily imports AGNOS's built-in pyray only inside run_screen_ui(); module import stays stdlib-only.
    per_file_extra = {"screen_ui.py": {"pyray"}}
    for p in sorted((ROOT / "host").glob("*.py")):
      allowed = base_allowed | per_file_extra.get(p.name, set())
      tree = ast.parse(p.read_text())
      for node in ast.walk(tree):
        mods = [a.name for a in node.names] if isinstance(node, ast.Import) else \
          [node.module] if isinstance(node, ast.ImportFrom) and node.level == 0 else []
        for m in mods:
          self.assertIn(m.split(".")[0], allowed, f"{p.name}: import {m}")

  def test_imports_without_site_packages(self):
    mods = [f"host.{p.stem}" for p in sorted((ROOT / "host").glob("*.py")) if p.stem != "__init__"]
    r = subprocess.run([sys.executable, "-S", "-E", "-c", "import sys; sys.path.insert(0, '.'); "
                        + "; ".join(f"import {m}" for m in mods)], cwd=ROOT, capture_output=True, text=True,
                       timeout=60)
    self.assertEqual(r.returncode, 0, r.stderr)


class TestCodexRegressions(unittest.TestCase):
  def test_inaccessible_usb_panda_fails_closed_no_spi_fallback(self):
    """#1/#5: failed libusb_open on a matching Panda must raise TransportError (not NoPanda)."""
    class FakeLib:
      def __init__(self, fail_idx):
        self.fail_idx = fail_idx
        self.closed = []
      def libusb_init(self, ctx_ref):
        ctx_ref._obj.value = 1
        return 0
      def libusb_get_device_list(self, ctx, lst_ref):
        self._arr = (ctypes.c_void_p * 2)(101, 102)
        ptr = ctypes.c_void_p(ctypes.addressof(self._arr))
        ctypes.memmove(lst_ref, ctypes.byref(ptr), ctypes.sizeof(ctypes.c_void_p))
        return 2
      def libusb_get_device_descriptor(self, dev, buf):
        raw = pc.USB_DEVICE_DESC.pack(18, 1, 0x0200, 0, 0, 0, 64, pc.VID, pc.APP_PID, 0, 0, 0, 1, 1)
        ctypes.memmove(buf, raw, len(raw))
        return 0
      def libusb_get_bus_number(self, dev): return 1
      def libusb_get_device_address(self, dev): return dev.value
      def libusb_get_port_number(self, dev): return 1
      def libusb_open(self, dev, h_ref):
        if dev.value == self.fail_idx:
          return -3  # LIBUSB_ERROR_ACCESS
        h_ref._obj.value = dev.value + 1000
        return 0
      def libusb_get_string_descriptor_ascii(self, h, idx, buf, n):
        s = b"00112233445566778899aabb"
        ctypes.memmove(buf, s, len(s))
        return len(s)
      def libusb_free_device_list(self, lst, unref): pass
      def libusb_close(self, h): self.closed.append(h)
      def libusb_exit(self, ctx): pass

    fake = FakeLib(fail_idx=102)
    with mock.patch.object(pc, "_load_libusb", return_value=fake):
      with self.assertRaises(pc.TransportError) as cm:
        pc.LibUsbTransport()
      self.assertNotIsInstance(cm.exception, pc.NoPanda)
      self.assertIn("inaccessible", str(cm.exception))
      self.assertEqual(fake.closed, [1101])

  def test_bootstub_status_bytes_strictly_validated(self):
    """#8: 0xB0 requires 0xFF; 0xB1 accepts only 0xFF or 0x00."""
    class BadBootstubTransport:
      def __init__(self, req_status):
        self.req_status = req_status
      def control_in(self, req, value=0, index=0, length=64, timeout_ms=None):
        resp = bytearray(12)
        resp[0], resp[1], resp[2], resp[3] = 0xFF, self.req_status, req, (~req) & 0xFF
        resp[4:8] = fp.FLASHER_MAGIC
        return bytes(resp)

    with self.assertRaises(fp.FlashError):
      fp._bootstub_cmd(BadBootstubTransport(0x00), 0xB0)
    with self.assertRaises(fp.FlashError):
      fp._bootstub_cmd(BadBootstubTransport(0x01), 0xB1, ok_values=(0xFF, 0x00))
    self.assertEqual(fp._bootstub_cmd(BadBootstubTransport(0xFF), 0xB1, ok_values=(0xFF, 0x00))[1], 0xFF)
    self.assertEqual(fp._bootstub_cmd(BadBootstubTransport(0x00), 0xB1, ok_values=(0xFF, 0x00))[1], 0x00)

  def test_active_marker_serialized_with_prune_lock(self):
    """#6: ActiveMarker waits for .prune.lock and fails cleanly if session was pruned."""
    with tempfile.TemporaryDirectory() as td:
      d = Path(td)
      sdir = d / common.SESSIONS_DIR / "20260101_000000"
      sdir.mkdir(parents=True)
      m = common.ActiveMarker(sdir, "video", data_dir=d)
      self.assertTrue(common.is_active(sdir))
      m.release()
      self.assertFalse(common.is_active(sdir))
      sdir.rmdir()
      with self.assertRaises(FileNotFoundError):
        common.ActiveMarker(sdir, "video", data_dir=d)

  def test_avi_segment_strictly_within_max_segment_bytes(self):
    """#12: final closed AVI file (including final JPEG + idx1) does not exceed max_segment_bytes."""
    with tempfile.TemporaryDirectory() as td:
      rec = vr.VideoRecorder(td, segment_s=30, max_segment_mb=0.01, min_free_mb=0,
                             free_fn=lambda _: 10000.0, log=lambda *_: None)
      cap = vr.SyntheticCapture(width=160, height=120, fps=30)
      rec.record_segment(cap, "synthetic", "synthetic", threading.Event())
      sdir = rec.target_dir()
      avis = list(sdir.glob("*.avi"))
      self.assertEqual(len(avis), 1)
      self.assertLessEqual(avis[0].stat().st_size, rec.max_segment_bytes)

    # Oversized first frame must also be refused with zero orphan AVI/ts files left behind
    with tempfile.TemporaryDirectory() as td:
      rec = vr.VideoRecorder(td, segment_s=30, max_segment_mb=0.0001, min_free_mb=0,
                             free_fn=lambda _: 10000.0, log=lambda *_: None)
      cap = vr.SyntheticCapture(width=160, height=120, fps=30)
      rec.record_segment(cap, "synthetic", "synthetic", threading.Event())
      sdir = rec.target_dir()
      self.assertEqual(list(sdir.glob("*.avi")), [])
      self.assertEqual(list(sdir.glob("*.ts")), [])
      self.assertEqual(rec.segments, 0)


class TestScreenUi(unittest.TestCase):
  def test_dashboard_fault_and_stale_data(self):
    live = dict(connected=True, status=dict(state=5, fault_mask=256, harness_status=2, flags=0),
                telemetry=[dict(v_ego_mps=15)], can_health=[None, None, dict(receive_error_cnt=103,
                transmit_error_cnt=8, total_tx_lost_cnt=1, error_warning=1)])
    vm = su.build_view_model(live, {})
    self.assertEqual(su.status_copy(vm)[:2], ("故障旁路", "CAN 转发失败"))
    self.assertEqual(vm["buses"][2][3:], (103, 8, 1, "告警"))
    stale = su.build_view_model(dict(live, stale=True), {})
    self.assertFalse(stale["vehicle"])
    self.assertEqual(stale["buses"][2][3:], ("—",)*4)
    self.assertEqual(su.status_copy(stale)[0], "数据已过期")

  def test_acquire_drm_fd_over_unix_socket(self):
    import array as _arr
    with tempfile.TemporaryDirectory() as td:
      sock_path = Path(td) / "drmfd.sock"
      srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
      srv.bind(str(sock_path))
      srv.listen(1)
      r_fd, w_fd = os.pipe()
      os.write(w_fd, b"OK")
      os.close(w_fd)
      err = []

      def serve():
        try:
          conn, _ = srv.accept()
          try:
            conn.sendmsg([b"x"], [(socket.SOL_SOCKET, socket.SCM_RIGHTS, _arr.array("i", [r_fd]).tobytes())])
            conn.recv(1)
          finally:
            conn.close()
        except Exception as e:
          err.append(e)

      t = threading.Thread(target=serve, daemon=True)
      t.start()
      try:
        cli, got_fd = su.acquire_drm_fd(sock_path, timeout_s=2.0)
        try:
          self.assertEqual(os.read(got_fd, 2), b"OK")
        finally:
          os.close(got_fd)
          cli.close()
      finally:
        os.close(r_fd)
        t.join(timeout=2.0)
        srv.close()
      self.assertEqual(err, [])

      with self.assertRaises(TimeoutError):
        su.acquire_drm_fd(Path(td) / "missing.sock", timeout_s=0.15)

      # Direct DRM fallback when magic.service socket is absent
      fake_drm = Path(td) / "card0"
      fake_drm.write_bytes(b"DRM")
      sock2, fd2, src2 = su.open_drm_fd(Path(td) / "missing.sock", drm_device=fake_drm, timeout_s=0.5)
      try:
        self.assertIsNone(sock2)
        self.assertEqual(src2, str(fake_drm))
        self.assertEqual(os.read(fd2, 3), b"DRM")
      finally:
        os.close(fd2)

  def test_power_controller_dim_sleep_wake(self):
    with tempfile.TemporaryDirectory() as td:
      bl = Path(td)
      (bl / "max_brightness").write_text("1000\n")
      (bl / "brightness").write_text("650\n")
      (bl / "bl_power").write_text("0\n")
      pwr = su.ScreenPowerController(td, backlight_dir=bl)
      self.assertEqual(pwr.apply_awake(), 65)
      self.assertEqual((bl / "brightness").read_text().strip(), "650")
      self.assertEqual((bl / "bl_power").read_text().strip(), "0")
      self.assertEqual(pwr.cycle_dim(), 25)
      self.assertEqual((bl / "brightness").read_text().strip(), "250")
      pwr = su.ScreenPowerController(td, backlight_dir=bl)
      self.assertEqual(pwr.apply_awake(), 25)
      self.assertEqual(pwr.cycle_dim(), 8)
      self.assertEqual((bl / "brightness").read_text().strip(), "80")
      self.assertEqual(pwr.sleep(), 0)
      self.assertTrue(pwr.sleeping)
      self.assertEqual((bl / "brightness").read_text().strip(), "0")
      self.assertEqual((bl / "bl_power").read_text().strip(), "4")
      self.assertEqual(su.ScreenPowerController(td, backlight_dir=bl).brightness_pct, 8)
      self.assertEqual(pwr.wake(), 8)
      self.assertFalse(pwr.sleeping)
      self.assertEqual((bl / "brightness").read_text().strip(), "80")
      self.assertEqual((bl / "bl_power").read_text().strip(), "0")

  def test_restore_backlight_after_boot(self):
    with tempfile.TemporaryDirectory() as td:
      bl = Path(td)
      (bl / "max_brightness").write_text("1023")
      for pct, expected in ((25, 256), (8, 82), (65, 665), (0, 665), ("invalid", 665)):
        common.atomic_write_json(bl / "screen_brightness.json", pct)
        (bl / "brightness").write_text("0")
        su.ScreenPowerController(td, backlight_dir=bl).apply_awake()
        self.assertEqual(int((bl / "brightness").read_text()), expected)

  def test_view_model_states_and_staleness(self):
    live = {
      "connected": True, "stale": False, "session": "20261216_120000",
      "info": {"fw_version": "fsd-hybrid-m2a", "hw_name": "DOS"},
      "status": {
        "state": 2, "state_name": "PASSTHROUGH", "hw_name": "DOS", "harness_name": "NORMAL",
        "steer_proto_name": "THREE_BIT", "relay_driven": 1, "fault_mask": 0, "faults": [],
        "flags": 1 | 32, "uptime_s": 3661, "can_rx_cnt": [10, 20, 30], "can_fwd_cnt": [10, 20, 0],
        "rx_overflow_cnt": 0, "tx_overflow_cnt": 0, "telem_overflow_cnt": 4, "voltage_mv": 28600,
      },
      "telemetry": [
        {"fsd_angle_deg": 1.5, "out_angle_deg": 1.5, "meas_angle_deg": 1.4, "driver_torque_nm": 0.25,
         "v_ego_mps": 20.0, "das_set_speed_kph": 100.0, "das_accel_min_mps2": -0.5, "das_accel_max_mps2": 0.8,
         "das_autopilot_state": 6, "epas_eac_status": 2, "gear": 4, "accel_pedal_pos_pct": 12,
         "flags": 1 << 2, "das_aeb_event": 0, "steer_ctrl_type": 4}
      ] * 5,
      "video": {"status": "recording", "segments": 3},
    }
    sys_info = {"ip": "172.16.1.210", "disk_free_gb": 5.3, "usb_v": 5.1, "batt_v": 4.3, "clock": "12:00:00"}
    vm = su.build_view_model(live, sys_info, brightness_pct=65, max_chart_pts=3)
    self.assertEqual(vm["state_name"], "PASSTHROUGH")
    self.assertEqual(vm["mode_badge"], "M2 PASS-THROUGH")
    self.assertEqual(vm["relay_text"], "SPLIT")
    self.assertEqual(vm["uptime_text"], "01:01:01")
    self.assertAlmostEqual(vm["speed_kph"], 72.0, places=3)
    self.assertEqual(vm["gear"], "D")
    self.assertTrue(vm["brake_on"])
    self.assertEqual(vm["pedal_str"], "12%")
    self.assertEqual(vm["ap_state"], "ACTIVE_FSD")
    self.assertEqual(vm["video_text"], "REC (3 segs)")
    self.assertIn("USB 5.10V", vm["power_text"])
    self.assertEqual(len(vm["series"]["fsd_deg"]), 3)

    stale_vm = su.build_view_model({"connected": False, "stale": True, "status": None}, {})
    self.assertEqual(stale_vm["state_name"], "STALE")
    self.assertEqual(stale_vm["faults_text"], "NONE")

  def test_layout_hit_test_and_pixel_shift(self):
    layout = su.compute_layout(2160, 1080)
    px, py, pw, ph = layout["page_btn"]
    dx, dy, dw, dh = layout["dim_btn"]
    sx, sy, sw, sh = layout["sleep_btn"]
    self.assertTrue(su.hit_rect(px + 5, py + 5, layout["page_btn"]))
    self.assertFalse(su.hit_rect(px + 5, py + 5, layout["dim_btn"]))
    self.assertTrue(su.hit_rect(dx + 5, dy + 5, layout["dim_btn"]))
    self.assertFalse(su.hit_rect(dx + 5, dy + 5, layout["sleep_btn"]))
    self.assertTrue(su.hit_rect(sx + sw - 5, sy + sh - 5, layout["sleep_btn"]))
    ox, oy = su.pixel_shift_offset(120.0, period_s=60.0, radius_px=6)
    self.assertLessEqual(abs(ox), 6)
    self.assertLessEqual(abs(oy), 6)

  def test_poll_tap_calls_poll_input_events(self):
    class FakePos:
      def __init__(self, x, y):
        self.x, self.y = x, y

    class FakeRl:
      MOUSE_BUTTON_LEFT = 0
      def __init__(self):
        self.polled = 0
        self.pressed = True
      def poll_input_events(self):
        self.polled += 1
      def is_mouse_button_pressed(self, _btn):
        return self.pressed
      def get_mouse_position(self):
        return FakePos(1500.0, 60.0)
      def get_touch_point_count(self):
        return 0

    rl = FakeRl()
    tap, down = su._poll_tap(rl, False)
    self.assertEqual(rl.polled, 1)
    self.assertEqual(tap, (1500.0, 60.0))
    self.assertTrue(down)
    rl.pressed = False
    tap2, down2 = su._poll_tap(rl, down)
    self.assertEqual(rl.polled, 2)
    self.assertIsNone(tap2)
    self.assertFalse(down2)



# ------------------------------------------------------------------ AGNOS trimming (host/scripts)

SCRIPTS = ROOT / "host" / "scripts"
TRIM = SCRIPTS / "trim_agnos.sh"
TRIM_PROTECTED_SERVICES = {f"{n}{s}" for n in ("ssh", "adbd", "NetworkManager", "wifi", "power_drop_monitor",
                                                 "brightnessd", "varwatch", "comma", "wpa_supplicant")
                           for s in ("", ".service")} | {
  "avahi-daemon.service", "avahi-daemon.socket", "avahi-ssh-publish.service", "ssh-param-watcher.path",
  "ssh-param-watcher.service", "adb-param-watcher.path", "adb-param-watcher.service"}
TRIM_STOP = ["power_monitor.service", "lte.service", "modem.service", "bluetooth.service", "c3-ble-hci.service",
             "apport.service", "apport-autoreport.path", "apport-autoreport.timer", "apport-forward.socket"]

FAKE_SYSTEMCTL = """#!/bin/sh
echo "systemctl $*" >> "$TRIM_LOG"
if [ "$1" = is-active ]; then
  if [ "${FAKE_SYSTEMD_DOWN:-0}" = 1 ]; then
    echo "System has not been booted with systemd" >&2
    exit 1
  fi
  if [ "$2" = magic.service ] && [ "${FAKE_MAGIC_STUCK:-0}" = 1 ]; then
    echo active; exit 0
  fi
  if [ "$2" = c3-ble-hci.service ]; then
    n=$(cat "$TRIM_LOG.n" 2>/dev/null || echo 0); n=$((n + 1)); echo "$n" > "$TRIM_LOG.n"
    if [ "$n" -le 2 ]; then echo deactivating; exit 0; fi
  fi
  if [ "$2" = lte.service ] && [ "${FAKE_LTE_FAILED:-1}" = 1 ]; then
    echo failed; exit 3
  fi
  echo inactive; exit 3
fi
if [ "$1" = stop ] && [ "$2" = magic.service ] && [ "${FAKE_MAGIC_STOP_FAIL:-0}" = 1 ]; then
  echo "Failed to stop magic.service" >&2
  exit 1
fi
if [ "$1" = mask ] && [ "${FAKE_MASK_FAIL:-0}" = 1 ]; then
  echo "Failed to mask unit" >&2
  exit 1
fi
if [ "$1" = reset-failed ] && [ "${FAKE_RESET_FAIL:-0}" = 1 ]; then
  echo "Failed to reset-failed" >&2
  exit 1
fi
if [ "$1" = stop ] && [ "$2" = --no-block ] && [ -n "${FAKE_STOP_DELAY:-}" ]; then
  sleep "$FAKE_STOP_DELAY"
fi
exit 0
"""
FAKE_SUDO = """#!/bin/sh
echo "sudo $*" >> "$TRIM_LOG"
[ "$1" = -n ] && shift
[ "$1" = systemctl ] && exec "$@"
exit 0
"""
FAKE_MOUNT = """#!/bin/sh
echo "mount $*" >> "$TRIM_LOG"
exit 1
"""


class TestTrimAgnos(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self.tmp.cleanup)
    t = Path(self.tmp.name)
    self.data, self.cache, self.marker, self.log = t / "data", t / "cache", t / "AGNOS", t / "calls.log"
    self.mountinfo = t / "mountinfo"
    self.drmfd = t / "drmfd.sock"
    self.marker.write_text("")
    self.mountinfo.write_text("24 29 0:22 / /sys rw - sysfs sysfs rw\n")
    self.drmfd.write_text("sock")
    shims = t / "bin"
    shims.mkdir()
    for name, body in (("systemctl", FAKE_SYSTEMCTL), ("sudo", FAKE_SUDO), ("mount", FAKE_MOUNT)):
      (shims / name).write_text(body)
      (shims / name).chmod(0o755)
    self.env = dict(os.environ, PATH=f"{shims}:{os.environ['PATH']}", TRIM_LOG=str(self.log),
                    FSD_DATA_ROOT=str(self.data), FSD_CACHE_ROOT=str(self.cache), FSD_AGNOS_MARKER=str(self.marker),
                    FSD_SKIP_ROOT_CHECK="1", FSD_TRIM_WAIT_SEC="5",
                    FSD_GPU_DEVS="", FSD_DRMFD_SOCK=str(self.drmfd), FSD_MOUNTINFO=str(self.mountinfo))
    self.leftovers = ["media/0/realdata/seg1/rlog", "media/0/models/model.bin", "media/0/osm/.keep",
                      "local/tmp/c3-8f01870da-video/a.mp4", "local/tmp/app_zh-CH.mo", "local/tmp/.hidden",
                      "log/swaglog.1", "community/crash.log", "bench-c3hud-20261128/x", "bigmodeld-restart-af8ceb7ed/x",
                      "c3-dev-sp-npu-8be5712-backup.sQjHXs/x", "companion-017f-rollback.uBhQq4/x",
                      "route-advice-f48cab305/x", "xlink-lane-shadow.MBhZg5/x", "deploy-d62bc17a5/x",
                      "codex-install-13bec22/x", "model-repair-20261129/x", "dev-sp-npu-1/x", "openpilot/x",
                      "scons_cache/x", "stats/x"]
    self.protected = ["fsd-hybrid/host/x.py", "continue.sh", "continue.sh.openpilot.bak", "params/d/AdbEnabled",
                      "params/d/SshEnabled", "params/d/GithubSshKeys", "params/d/GithubUsername", "etc/nm.conf",
                      "persist/wifi.bin", "ssh/key", "misc/x", "data/x", "tmp/x", "c3-ble/power.py",
                      "media/0/ut3g-factory-20261209/flash.bin"]
    for rel in self.leftovers + self.protected:
      f = self.data / rel
      f.parent.mkdir(parents=True, exist_ok=True)
      f.write_text("1" if rel.endswith(("Enabled",)) else "payload")
    for rel in ("starpilot/x", "debug/x", "params/x"):
      (self.cache / rel).parent.mkdir(parents=True, exist_ok=True)
      (self.cache / rel).write_text("payload")

  def run_trim(self, *args, extra_env=None):
    env = dict(self.env, **(extra_env or {}))
    return subprocess.run(["bash", str(TRIM), *args], env=env, capture_output=True, text=True, timeout=60)

  def calls(self):
    return self.log.read_text().splitlines() if self.log.exists() else []

  def assert_no_destructive_calls(self):
    for line in self.calls():
      self.assertFalse(line.startswith("mount"), line)
      self.assertNotIn("remount", line)
      if any(v in line.split() for v in ("stop", "mask", "reset-failed", "disable", "kill", "restart")):
        self.assertFalse(TRIM_PROTECTED_SERVICES & set(line.split()), line)

  def assert_protected_intact(self):
    for rel in self.protected:
      self.assertTrue((self.data / rel).is_file(), rel)
    for rel in ("media/0", "local/tmp", "log"):
      self.assertTrue((self.data / rel).is_dir(), rel)
    self.assertTrue((self.cache / "debug/x").is_file())
    self.assertTrue((self.cache / "params/x").is_file())

  def test_bash_syntax(self):
    for name in ("trim_agnos.sh", "run_services.sh", "install_on_c3.sh", "rollback_openpilot.sh"):
      r = subprocess.run(["bash", "-n", str(SCRIPTS / name)], capture_output=True, text=True)
      self.assertEqual(r.returncode, 0, f"{name}: {r.stderr}")
    self.assertTrue(os.access(TRIM, os.X_OK))

  def test_default_is_dry_run(self):
    r = self.run_trim()
    self.assertEqual(r.returncode, 0, r.stderr)
    self.assertIn("would remove", r.stdout)
    self.assertIn("total reclaimable", r.stdout)
    for rel in self.leftovers + self.protected:
      self.assertTrue((self.data / rel).exists(), rel)
    self.assertTrue((self.cache / "starpilot/x").exists())
    self.assertFalse([c for c in self.calls() if c.split()[1:2] in (["stop"], ["mask"], ["reset-failed"])])
    self.assertFalse([c for c in self.calls() if c.startswith("sudo")])
    self.assert_no_destructive_calls()

  def test_apply_refused_without_agnos_marker(self):
    self.marker.unlink()
    r = self.run_trim("--apply", "--data-only")
    self.assertNotEqual(r.returncode, 0)
    self.assertTrue((self.data / "media/0/realdata/seg1/rlog").exists())

  def test_apply_data_only_removes_leftovers_and_keeps_protected(self):
    params = {n: os.stat(self.data / "params/d" / n) for n in ("AdbEnabled", "SshEnabled", "GithubSshKeys", "GithubUsername")}
    r = self.run_trim("--apply", "--data-only")
    self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
    for rel in self.leftovers:
      self.assertFalse((self.data / rel).exists(), rel)
    for rel in ("media/0/realdata", "media/0/models", "media/0/osm", "community", "bench-c3hud-20261128",
                "codex-install-13bec22", "openpilot"):
      self.assertFalse((self.data / rel).exists(), rel)
    self.assertEqual(list((self.data / "local/tmp").iterdir()), [])
    self.assertEqual(list((self.data / "log").iterdir()), [])
    self.assertFalse((self.cache / "starpilot").exists())
    self.assert_protected_intact()
    for n, st in params.items():
      now = os.stat(self.data / "params/d" / n)
      self.assertEqual((now.st_ino, now.st_mtime_ns, now.st_ctime_ns, now.st_uid, now.st_mode),
                       (st.st_ino, st.st_mtime_ns, st.st_ctime_ns, st.st_uid, st.st_mode), n)
    self.assertIn("params AdbEnabled=1 OK", r.stdout)
    self.assertFalse([c for c in self.calls() if c.split()[1:2] in (["stop"], ["mask"])])
    self.assert_no_destructive_calls()

  def test_keep_realdata(self):
    r = self.run_trim("--apply", "--data-only", "--keep-realdata")
    self.assertEqual(r.returncode, 0, r.stderr)
    self.assertTrue((self.data / "media/0/realdata/seg1/rlog").exists())
    self.assertFalse((self.data / "media/0/models").exists())
    self.assert_protected_intact()

  def test_guard_refuses_symlinks_into_protected_paths(self):
    (self.data / "bench-evil").symlink_to(self.data / "fsd-hybrid")
    (self.data / "log/swaglog.evil").symlink_to(self.data / "params")
    (self.data / "local/tmp/factory").symlink_to(self.data / "media/0/ut3g-factory-20261209")
    r = self.run_trim("--apply", "--data-only")
    self.assertEqual(r.returncode, 3, r.stdout)
    self.assertEqual(r.stdout.count("REFUSED"), 3, r.stdout)
    for rel in ("bench-evil", "log/swaglog.evil", "local/tmp/factory"):
      self.assertTrue((self.data / rel).is_symlink(), rel)
    self.assertFalse((self.data / "bench-c3hud-20261128").exists())
    self.assert_protected_intact()

  def test_guard_protects_symlinked_params_d_inside_local_tmp(self):
    live_params = self.data / "local/tmp/live-params"
    shutil.move(str(self.data / "params/d"), str(live_params))
    (self.data / "params/d").symlink_to(live_params)
    r = self.run_trim("--apply", "--data-only")
    self.assertEqual(r.returncode, 3, r.stdout + r.stderr)
    self.assertIn("REFUSED", r.stdout)
    self.assertTrue((live_params / "AdbEnabled").is_file())
    self.assertTrue((self.data / "params/d/GithubSshKeys").is_file())

  def test_guard_protects_watched_file_symlink_and_intermediate_hops(self):
    # Case 1: watched file symlinked into local/tmp
    adb_target = self.data / "local/tmp/adb-live"
    shutil.move(str(self.data / "params/d/AdbEnabled"), str(adb_target))
    (self.data / "params/d/AdbEnabled").symlink_to(adb_target)
    # Case 2: multi-hop chain with `..` AFTER an intermediate symlink whose target
    # itself sits inside an allowlisted dir (`local/tmp/a/b`):
    # params/d -> ../local/tmp/bundle/link/../../live-params-dest (link -> local/tmp/a/b)
    deep_dir = self.data / "local/tmp/a/b"
    deep_dir.mkdir(parents=True)
    live_dir = self.data / "local/tmp/live-params-dest"
    shutil.move(str(self.data / "params/d"), str(live_dir))
    bundle = self.data / "local/tmp/bundle"
    bundle.mkdir(parents=True)
    (bundle / "link").symlink_to(deep_dir)
    (self.data / "params/d").symlink_to(Path("../local/tmp/bundle/link/../../live-params-dest"))
    # Case 3: protected dir (`log`) symlinked through another intermediate hop in local/tmp
    log_bundle = self.data / "local/tmp/log-bundle"
    log_bundle.mkdir(parents=True)
    log_real = self.data / "fsd-hybrid/real-log"
    log_real.mkdir(parents=True)
    (log_bundle / "hop").symlink_to(log_real)
    shutil.rmtree(self.data / "log")
    (self.data / "log").symlink_to(log_bundle / "hop")
    r = self.run_trim("--apply", "--data-only")
    self.assertEqual(r.returncode, 3, r.stdout + r.stderr)
    self.assertTrue(adb_target.is_file())
    self.assertTrue((bundle / "link").is_symlink())
    self.assertTrue(deep_dir.is_dir())
    self.assertTrue((log_bundle / "hop").is_symlink())
    self.assertTrue((self.data / "params/d/AdbEnabled").is_file())
    self.assertFalse((self.data / "local/tmp/app_zh-CH.mo").exists())

  def test_guard_refuses_trailing_newline_candidate_with_nested_mount(self):
    nl_dir = self.data / "bench-nl\n"
    nl_mnt = nl_dir / "mnt"
    nl_mnt.mkdir(parents=True)
    (nl_mnt / "keep").write_text("bind-data")
    escaped_mp = str(nl_mnt.resolve()).replace("\n", r"\012")
    self.mountinfo.write_text(f"55 29 8:12 /sub {escaped_mp} rw - ext4 /dev/sda12 rw\n")
    r = self.run_trim("--apply", "--data-only")
    self.assertEqual(r.returncode, 3, r.stdout + r.stderr)
    self.assertIn("newline in path", r.stdout)
    self.assertTrue((nl_mnt / "keep").is_file())

  def test_guard_fails_closed_on_unresolvable_protected_symlink(self):
    shutil.rmtree(self.data / "params/d")
    (self.data / "params/d").symlink_to(self.data / "nonexistent-broken-target")
    r = self.run_trim("--apply", "--data-only")
    self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
    self.assertIn("unresolvable protected path", r.stderr)
    self.assertTrue((self.data / "media/0/models/model.bin").is_file())

  def test_guard_refuses_redirected_glob_parent_and_protects_keep_realdata(self):
    shutil.rmtree(self.data / "log")
    (self.data / "log").symlink_to(self.data / "media/0/realdata")
    (self.data / "local/tmp/rd-alias").symlink_to(self.data / "media/0/realdata")
    r = self.run_trim("--apply", "--data-only", "--keep-realdata")
    self.assertEqual(r.returncode, 3, r.stdout + r.stderr)
    self.assertIn("symlinked parent directory", r.stdout)
    self.assertTrue((self.data / "local/tmp/rd-alias").is_symlink())
    self.assertTrue((self.data / "media/0/realdata/seg1/rlog").is_file())

  def test_guard_refuses_mounted_parent_and_escaped_octal_mountpoints(self):
    log_mp = str((self.data / "log").resolve())
    spaced_dir = self.data / "bench-copy 1"
    spaced_mnt = spaced_dir / "mnt"
    spaced_mnt.mkdir(parents=True)
    (spaced_mnt / "keep").write_text("bind-data")
    escaped_mp = str(spaced_mnt.resolve()).replace(" ", r"\040")  # reproduces \0401 octal boundary
    realdata_mp = str((self.data / "media/0/realdata").resolve())
    self.mountinfo.write_text(
      f"50 29 8:12 /sub {realdata_mp} rw - ext4 /dev/sda12 rw\n"
      f"51 29 8:12 /sub2 {escaped_mp} rw - ext4 /dev/sda12 rw\n"
      f"52 29 8:12 /sub3 {log_mp} rw - ext4 /dev/sda12 rw\n"
    )
    r = self.run_trim("--apply", "--data-only")
    self.assertEqual(r.returncode, 3, r.stdout + r.stderr)
    self.assertIn("mounted parent directory", r.stdout)
    self.assertGreaterEqual(r.stdout.count("mountpoint"), 2, r.stdout)
    self.assertTrue((self.data / "log/swaglog.1").is_file())
    self.assertTrue((spaced_mnt / "keep").is_file())
    self.assertTrue((self.data / "media/0/realdata/seg1/rlog").is_file())
    self.assertFalse((self.data / "media/0/models").exists())

  def test_apply_services_only(self):
    r = self.run_trim("--apply", "--services-only")
    self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
    calls = self.calls()
    self.assertIn("systemctl stop magic.service", calls)
    batched_stop = f"systemctl stop --no-block {' '.join(TRIM_STOP)}"
    self.assertIn(batched_stop, calls)
    batched_mask = f"systemctl mask --runtime magic.service {' '.join(TRIM_STOP)}"
    self.assertIn(batched_mask, calls)
    self.assertIn("systemctl reset-failed lte.service", calls)
    first = lambda s: calls.index(s)
    self.assertLess(first("systemctl stop magic.service"), first(batched_stop))
    ble_polls = [i for i, c in enumerate(calls) if c == "systemctl is-active c3-ble-hci.service"]
    self.assertGreaterEqual(len(ble_polls), 3)  # waited through two 'deactivating' answers
    self.assertLess(ble_polls[-1], first(batched_mask))
    self.assertLess(first(batched_mask), first("systemctl reset-failed lte.service"))
    self.assert_no_destructive_calls()
    self.assertTrue((self.data / "media/0/realdata/seg1/rlog").exists())

  def test_service_timeout_does_not_mask_stuck_magic_and_returns_nonzero(self):
    r = self.run_trim("--apply", "--services-only", extra_env={"FAKE_MAGIC_STUCK": "1", "FSD_TRIM_WAIT_SEC": "2"})
    self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
    mask_calls = [c for c in self.calls() if c.startswith("systemctl mask --runtime")]
    self.assertEqual(len(mask_calls), 1, mask_calls)
    self.assertNotIn("magic.service", mask_calls[0])
    self.assertIn("c3-ble-hci.service", mask_calls[0])

  def test_sync_stop_and_reset_failed_errors_propagate_nonzero(self):
    r1 = self.run_trim("--apply", "--services-only", extra_env={"FAKE_MAGIC_STOP_FAIL": "1"})
    self.assertEqual(r1.returncode, 1, r1.stdout + r1.stderr)
    self.assertIn("synchronous stop of magic.service failed", r1.stderr)
    self.log.unlink(missing_ok=True)
    (Path(self.tmp.name) / "calls.log.n").unlink(missing_ok=True)
    r2 = self.run_trim("--apply", "--services-only", extra_env={"FAKE_RESET_FAIL": "1"})
    self.assertEqual(r2.returncode, 1, r2.stdout + r2.stderr)
    self.assertIn("systemctl reset-failed failed", r2.stderr)

  def test_service_mask_failure_propagates_nonzero(self):
    r = self.run_trim("--apply", "--services-only", extra_env={"FAKE_MASK_FAIL": "1"})
    self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
    self.assertIn("systemctl mask --runtime failed", r.stderr)

  def test_inaccessible_systemd_treated_as_busy_and_not_masked(self):
    r = self.run_trim("--apply", "--services-only", extra_env={"FAKE_SYSTEMD_DOWN": "1", "FSD_TRIM_WAIT_SEC": "1"})
    self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
    self.assertFalse([c for c in self.calls() if c.startswith("systemctl mask --runtime")])

  def test_non_blocking_returns_before_async_stop_and_mask(self):
    out = Path(self.tmp.name) / "boot_trim.log"  # like run_services.sh: a file, not a pipe the child keeps open
    env = dict(self.env, FAKE_STOP_DELAY="0.6")
    start = time.monotonic()
    with open(out, "w") as f:
      rc = subprocess.run(["bash", str(TRIM), "--apply", "--services-only", "--non-blocking"], env=env,
                          stdout=f, stderr=subprocess.STDOUT, timeout=60).returncode
    elapsed = time.monotonic() - start
    self.assertEqual(rc, 0, out.read_text())
    self.assertLess(elapsed, 0.5, f"should return before async stop delay: {elapsed:.2f}s")
    self.assertIn("systemctl stop magic.service", self.calls())
    self.assertFalse([c for c in self.calls() if c.startswith("systemctl mask --runtime")])
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline and "systemctl reset-failed lte.service" not in self.calls():
      time.sleep(0.1)
    self.assertIn(f"systemctl mask --runtime magic.service {' '.join(TRIM_STOP)}", self.calls())
    self.assertIn("systemctl reset-failed lte.service", self.calls())
    self.assert_no_destructive_calls()

  def test_run_services_boot_trim_behavior_and_escape_hatch(self):
    fake_py = Path(self.tmp.name) / "bin" / "fake_py"
    fake_py.write_text("#!/bin/sh\nexec sleep 30\n")
    fake_py.chmod(0o755)
    for enabled in ("0", "1"):
      log_file = Path(self.tmp.name) / f"calls-{enabled}.log"
      data_dir = Path(self.tmp.name) / f"run-{enabled}"
      env = dict(self.env, TRIM_LOG=str(log_file), FSD_DATA_DIR=str(data_dir),
                 FSD_PYTHON=str(fake_py), FSD_TRIM_AGNOS_SERVICES=enabled, FSD_NO_SCREEN_UI="1")
      p = subprocess.Popen(["bash", str(SCRIPTS / "run_services.sh")], env=env,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
      try:
        time.sleep(0.5)
      finally:
        os.killpg(p.pid, signal.SIGTERM)
        p.wait(timeout=10)
      calls = log_file.read_text().splitlines() if log_file.exists() else []
      if enabled == "0":
        self.assertEqual(calls, [], f"escape hatch failed: {calls}")
      else:
        self.assertIn("systemctl stop magic.service", calls)


class TestCoopToggle(unittest.TestCase):
  """M3 hybrid runtime toggle: coop_control.json -> monitor_daemon -> 0xA6."""

  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self.tmp.cleanup)
    self.dir = Path(self.tmp.name)
    os.environ.pop("FSD_LIVE_STATE", None)

  @staticmethod
  def cfg_writes(p):
    return [r for r in p.requests if r[1] in (0xA4, 0xA5, 0xA6)]

  def test_runtime_modes_against_mock(self):
    p = pc.MockPanda()
    p.maint_unlocked = False
    t = pc.MockTransport(p)
    self.assertFalse(hasattr(pc.PandaMonitorClient(t), "set_runtime_modes"))
    self.assertEqual(pc.set_runtime_modes(t, True, 2), 0)
    self.assertEqual(pc.set_runtime_modes(t), 0)
    self.assertEqual(p.requests[-1], ("app", 0xA6, 255, 255))
    self.assertEqual(t.control_in(0xA6, 0, 0x100, 1), b"\x03")
    self.assertEqual(t.control_in(0xA6, 2, 0, 1), b"\x03")
    self.assertEqual(t.control_in(0xA5, 0, 0, 1), b"\x01")
    self.assertEqual(protocol.CONFIG.unpack(p.config)["enabled"], 1)
    p.status["state"] = 3
    self.assertEqual(pc.set_runtime_modes(t, False), 0)
    self.assertEqual(p.status["state"], 4)
    self.assertEqual(protocol.CONFIG.unpack(p.config)["nag_mode"], 2)
    self.assertEqual(p.cfg_stage, p.config)
    self.assertEqual(pc.set_runtime_modes(t, nag_mode=0), 0)
    self.assertEqual(p.status["flags"] & 0x308, 0)

  def test_set_coop_enabled_against_mock(self):
    p = pc.MockPanda(6)
    t = pc.MockTransport(p)
    self.assertEqual(pc.set_coop_enabled(t, True), 0)
    cfg = protocol.CONFIG.unpack(p.config)
    self.assertEqual((cfg["enabled"], cfg["deadzone_nm"]), (1, 0.5))  # only `enabled` changes
    self.assertTrue(p.status["flags"] & (1 << 3))
    self.assertEqual([r[1] for r in self.cfg_writes(p)], [0xA4] * 48 + [0xA5])
    self.assertEqual(pc.set_coop_enabled(t, False), 0)
    self.assertEqual(protocol.CONFIG.unpack(p.config)["enabled"], 0)
    self.assertFalse(p.status["flags"] & (1 << 3))

    p.requests.clear()
    p.maint_unlocked = False  # driving: the first staged word is refused, nothing else is sent
    self.assertEqual(pc.set_coop_enabled(t, True), 1)
    self.assertEqual([r[1] for r in self.cfg_writes(p)], [0xA4])
    self.assertEqual(protocol.CONFIG.unpack(p.config)["enabled"], 0)

    p.maint_unlocked, p.allow_m3_coop = True, False  # M2a image
    self.assertEqual(pc.set_coop_enabled(t, True), 2)
    self.assertEqual(protocol.CONFIG.unpack(p.config)["enabled"], 0)
    self.assertEqual(pc.set_coop_enabled(t, False), 0)  # pass-through stays accepted

  def test_mock_commit_rejects_bad_crc(self):
    p = pc.MockPanda(6)
    t = pc.MockTransport(p)
    self.assertEqual(t.control_in(0xA4, 6, 0x0001, 1), b"\x00")  # enabled = 1, stale CRC
    self.assertEqual(t.control_in(0xA4, 3, 0, 1), b"\x03")       # odd offset
    self.assertEqual(t.control_in(0xA5, 0, 0, 1), b"\x03")
    self.assertEqual(protocol.CONFIG.unpack(p.config)["enabled"], 0)

  def daemon(self, p, logs=None):
    clk = FakeClock()
    d = md.MonitorDaemon(self.dir, open_fn=lambda: pc.MockTransport(p), min_free_mb=0, clock_fn=clk,
                         log=(logs.append if logs is not None else lambda m: None))
    d.connect()
    self.addCleanup(d.disconnect)
    return d, clk

  def steps(self, d, clk, n=4):
    for _ in range(n):
      d.step()
      clk.advance(md.STATUS_PERIOD_S)

  def test_monitor_applies_while_driving(self):
    p = pc.MockPanda(6)
    p.maint_unlocked = False
    d, clk = self.daemon(p)
    self.steps(d, clk)
    cc = d.live.snapshot()["coop_control"]
    self.assertEqual((cc["desired"], cc["actual"], cc["pending"]), (None, False, False))

    common.write_coop_control(self.dir, True, "test")
    self.steps(d, clk, 1)
    self.assertEqual(self.cfg_writes(p), [("app", 0xA6, 1, 0xFF)])
    cc = d.live.snapshot()["coop_control"]
    self.assertEqual((cc["desired"], cc["actual"], cc["pending"], cc["maint_unlocked"]), (True, True, False, False))
    self.assertEqual(cc["source"], "test")
    snap = d.live.snapshot()
    cc = snap["coop_control"]
    self.assertEqual((cc["actual"], cc["pending"], cc["last_gate"], cc["last_gate_name"]), (True, False, 0, "OK"))
    self.assertTrue(snap["status"]["flags"] & (1 << 3))  # status re-read right after the commit
    n = len(self.cfg_writes(p))
    self.assertEqual(n, 1)
    self.steps(d, clk, 4)
    self.assertEqual(len(self.cfg_writes(p)), n)  # in sync: nothing more is sent

    d.disconnect()
    cc = d.live.snapshot()["coop_control"]
    self.assertEqual((cc["desired"], cc["actual"], cc["pending"], cc["last_gate"]), (True, None, False, None))

  def test_monitor_latches_invalid_request(self):
    p = pc.MockPanda()
    common.write_coop_control(self.dir, True, "test")
    common.write_nag_control(self.dir, "sl", "test")
    d, clk = self.daemon(p)
    with mock.patch.object(pc, "set_runtime_modes", return_value=3) as send:
      self.steps(d, clk, 5)
      send.assert_called_once_with(d.client._t, enabled=1, nag_mode=2)
    snap = d.live.snapshot()
    self.assertEqual(snap["coop_control"]["last_gate"], 3)
    self.assertEqual(snap["nag_control"]["last_gate"], 3)

  def test_monitor_latches_disabled_in_route1(self):
    p = pc.MockPanda(6)
    p.allow_m3_coop = False
    p.status["flags"] |= 1 << 4
    common.write_coop_control(self.dir, True, "test")
    d, clk = self.daemon(p)
    self.steps(d, clk, 6)
    self.assertEqual(len(self.cfg_writes(p)), 1)  # one attempt, then latched
    cc = d.live.snapshot()["coop_control"]
    self.assertEqual((cc["pending"], cc["last_gate"], cc["last_gate_name"]), (True, 2, "DISABLED_IN_ROUTE1"))
    time.sleep(0.01)  # a new request (new updated_wall_s) retries once
    common.write_coop_control(self.dir, True, "test")
    self.steps(d, clk, 4)
    self.assertEqual(len(self.cfg_writes(p)), 2)
    d.disconnect()
    d.connect()  # reconnect clears the latch
    self.steps(d, clk, 4)
    self.assertEqual(len(self.cfg_writes(p)), 3)
    d.disconnect()

  def test_concurrent_coop_writes(self):
    from concurrent.futures import ThreadPoolExecutor
    barrier = threading.Barrier(2)
    replace = os.replace

    def simultaneous_replace(src, dst):
      barrier.wait(timeout=5)
      replace(src, dst)

    with mock.patch.object(os, "replace", simultaneous_replace), ThreadPoolExecutor(2) as pool:
      list(pool.map(lambda v: common.write_coop_control(self.dir, v, "web_ui"), [False, True]))
    self.assertIsNotNone(common.read_coop_control(self.dir))

  def test_steering_view(self):
    e = dict(mono_ns=3_000_000_000, driver_torque_cnm=120, steer_diag=0x8015,
             orig_angle_01deg=-30, out_angle_01deg=118, dest_bus=0, guard_reason=0)
    live = dict(connected=True, snapshot_mono_ns=e["mono_ns"], steer_events=[
      dict(e, mono_ns=2_000_000_000, guard_reason=8), e])
    view = web_ui.steering_view(live)
    self.assertEqual((view["offset_deg"], view["hands"], view["limit"]), (14.8, 1, "CAP+FINAL"))
    self.assertTrue(view["recent_takeover"])
    self.assertIn("DRIVER_OVERRIDE", su.build_view_model(live, {})["steering_line"])
    e.update(dest_bus=-1, steer_diag=0)
    self.assertIsNone(web_ui.steering_view(live)["offset_deg"])
    self.assertEqual(web_ui.steering_view(live)["limit"], "--")
    self.assertIsNone(web_ui.steering_view(dict(live, stale=True)))
    self.assertIsNone(web_ui.steering_view(dict(live, snapshot_mono_ns=4_000_000_000)))

  def test_coop_view_labels(self):
    st = {"flags": 0}
    base = {"connected": True, "status": st, "info": {"fw_version": "fsd-hybrid-m3"}}
    lab = lambda **kw: web_ui.coop_view(dict(base, **kw))["label"]  # noqa: E731
    self.assertEqual(lab(), "PASS ONLY")
    self.assertEqual(lab(stale=True), "MODE --")
    self.assertEqual(lab(coop_control={"desired": True, "last_gate": 3}), "CFG ERROR")
    self.assertEqual(lab(status={"flags": 8}), "COOP ON")
    self.assertEqual(lab(status={"flags": 0, "state": 4}), "RETURN")
    bypass = protocol.describe_status(protocol.FW_STATUS.unpack(protocol.FW_STATUS.pack(
      {"flags": 12, "harness_status": 2, "can_init_diag": 0x018B})))
    self.assertEqual(lab(status=bypass), "BYPASS")
    self.assertEqual(bypass["can_init_causes"], ["STARTUP"])
    self.assertEqual(bypass["can_init_failed"], ["CAN3"])
    self.assertIn("CAN NOT READY", su.build_view_model(dict(base, status=bypass), {})["steering_line"])
    self.assertEqual(lab(status={"flags": 15, "state": 3}), "COOP ON")
    self.assertEqual(lab(coop_control={"desired": True}), "SYNC COOP")
    self.assertEqual(lab(status={"flags": 8}, coop_control={"desired": False}), "SYNC PASS")
    self.assertEqual(lab(info={"fw_version": "fsd-hybrid-m2a"}), "M2A LOCK")
    self.assertEqual(lab(coop_control={"desired": True, "last_gate": 2}), "M2A LOCK")
    self.assertEqual(lab(connected=False), "MODE --")

  def test_screen_mode_button_and_toggle(self):
    layout = su.compute_layout(2160, 1080)
    for page, keys in enumerate((("detail",), su.CONTROLS, ("page_btn",))):
      for key in su.NAV + keys + ("dim_btn", "sleep_btn"):
        x, y, w, h = layout[key]
        self.assertEqual(su.screen_action(page, layout, x+w/2, y+h/2), key)
        if key in su.CONTROLS:
          for other in (0, 2, 3):
            self.assertNotIn(su.screen_action(other, layout, x+w/2, y+h/2), su.CONTROLS)

    live = {"connected": True, "status": {"flags": 8}, "info": {"fw_version": "fsd-hybrid-m3"},
            "coop_control": {"desired": None}}
    vm = su.build_view_model(live, {})
    self.assertEqual((vm["coop_label"], vm["coop_kind"], vm["coop_color"]), ("COOP ON", "on", su.C_GREEN))
    logs = []
    self.assertIsNone(su.toggle_coop(self.dir, su.build_view_model(dict(live, connected=False), {}), logs.append))
    self.assertIsNone(common.read_coop_control(self.dir))
    self.assertIs(su.toggle_coop(self.dir, vm, logs.append), False)  # effective desired = actual (on)
    self.assertEqual(common.read_coop_control(self.dir)["desired_coop"], False)
    self.assertEqual(common.read_coop_control(self.dir)["source"], "screen_ui")
    self.assertIs(su.toggle_coop(self.dir, vm, logs.append), True)   # the file wins over the stale view
    vm = su.build_view_model(dict(live, coop_control={"desired": False}), {})
    self.assertEqual((vm["coop_label"], vm["coop_color"]), ("SYNC PASS", su.C_AMBER))
    locked = su.build_view_model(dict(live, info={"fw_version": "fsd-hybrid-m2a"}), {})
    self.assertEqual(locked["coop_label"], "M2A LOCK")
    self.assertIsNone(su.toggle_coop(self.dir, locked, logs.append))
    self.assertEqual(common.read_coop_control(self.dir)["desired_coop"], True)

  def test_driver_view_is_passive_and_expires(self):
    p = pc.MockPanda(6)
    d, clk = self.daemon(p)
    self.assertFalse(common.driver_view_enabled(self.dir))
    common.atomic_write_json(self.dir / common.DRIVER_VIEW_FILE, True)
    p.steer.extend([steer(1, state=3, guard_reason=0), steer(2, state=2, guard_reason=8)])
    p.telemetry.append(telem(epas_hands_on_level=2, das_hands_on_state=4))
    d.step()
    for addr in range(md.MAX_CAN_ADDRS):
      d.live.add_can(clk.mono, protocol.CanFrame(0, addr, bytes(8), False, False, False, False))
    for bus, addr in md.DRIVER_SOURCES:
      d.live.add_can(clk.mono, protocol.CanFrame(bus, addr, bytes(8), False, False, False, False))
    live = dict(d.live.snapshot(), snapshot_mono_ns=clk.mono)
    v = web_ui.driver_view(live, self.dir)
    self.assertEqual((v["hands"], v["request_name"], v["last_exit"]["reason"]), (2, "CHIME 1", "DRIVER_OVERRIDE"))
    self.assertTrue(v["bus1_3fd_recent"])
    self.assertEqual(v["dms"], "UNKNOWN")
    self.assertIsNone(web_ui.driver_view(dict(live, stale=True), self.dir)["last_exit"])
    v = web_ui.driver_view(dict(live, snapshot_mono_ns=clk.mono + 3_000_000_000), self.dir)
    self.assertEqual((v["hands"], v["request"], v["bus1_3fd_recent"]), (None, None, False))
    self.assertFalse(self.cfg_writes(p))
    self.assertIsNone(common.read_coop_control(self.dir))
    d.disconnect()
    self.assertEqual(d.live.driver_seen, {})
    self.assertIsNone(d.live.last_coop_exit)

  def test_web_post_api_coop(self):
    live = {"connected": True, "snapshot_wall_s": None, "status": {"flags": 0},
            "info": {"fw_version": "fsd-hybrid-m3"}, "coop_control": {"desired": True, "pending": True}}
    srv = web_ui.make_server(self.dir, "127.0.0.1", 0, live_fn=lambda: dict(live, snapshot_wall_s=time.time()))
    port = srv.server_address[1]
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    def post(body, ctype="application/json", path="/api/coop"):
      c = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
      c.request("POST", path, body=body, headers={"Content-Type": ctype})
      r = c.getresponse()
      out = (r.status, json.loads(r.read()))
      c.close()
      return out

    try:
      path = "/api/driver-view"
      self.assertEqual(post('{"enabled": 1}', path=path)[0], 400)
      self.assertEqual(post('{"enabled": true}', path=path), (200, {"ok": True, "enabled": True}))
      self.assertTrue(su.load_live_snapshot(self.dir)["driver_view"]["enabled"])
      self.assertIsNone(common.read_coop_control(self.dir))
      self.assertEqual(post('{"enabled": false}', path=path)[0], 200)
      self.assertFalse(common.driver_view_enabled(self.dir))
      code, body = post(json.dumps({"enabled": False}))
      self.assertEqual((code, body["ok"]), (200, True))
      rec = common.read_coop_control(self.dir)
      self.assertEqual((rec["desired_coop"], rec["source"]), (False, "web_ui"))
      self.assertEqual(post(json.dumps({"enabled": True}))[0], 200)
      self.assertTrue(common.read_coop_control(self.dir)["desired_coop"])
      for bad in ('{"enabled": 1}', '{"enabled": "true"}', "[true]", "not json", "{}"):
        self.assertEqual(post(bad)[0], 400, bad)
      self.assertEqual(post('{"enabled": false}', ctype="text/plain")[0], 415)
      self.assertEqual(post(json.dumps({"enabled": False, "pad": "x" * 2000}))[0], 413)
      self.assertEqual(post('{"enabled": false}', path="/api/other")[0], 404)
      self.assertTrue(common.read_coop_control(self.dir)["desired_coop"])  # rejected posts change nothing

      c = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
      c.request("GET", "/api/live")
      snap = json.loads(c.getresponse().read())
      c.close()
      self.assertEqual(snap["coop_control"]["desired"], True)
      self.assertEqual(snap["coop_view"], {"label": "SYNC COOP", "kind": "pending", "desired": True,
                                           "actual": False})
      c = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
      c.request("GET", "/")
      html = c.getresponse().read().decode()
      c.close()
      self.assertIn('id="coop"', html)
      self.assertIn("/api/coop", html)
    finally:
      srv.shutdown()
      srv.server_close()

  # ---------------------------------------------------------------- arm-while-AP test option (0xA7)

  def test_arm_policy_protocol_and_mock(self):
    names = [n for n, _ in protocol.CONFIG.fields]
    self.assertEqual(names[names.index("nag_mode"):], ["nag_mode", "arm_while_ap_active", "nag_reserved", "crc32"])
    self.assertEqual(protocol.CONFIG.size, 96)
    self.assertEqual(protocol.STATUS_FLAG_NAMES[10], "ARM_WHILE_AP")
    self.assertEqual(protocol.CONFIG.unpack(pc.MockPanda(6).config)["arm_while_ap_active"], 0)

    self.assertIsNone(common.read_arm_policy(self.dir))
    rec = common.write_arm_policy(self.dir, True, "web_ui")
    self.assertEqual((rec["arm_while_ap_active"], rec["source"]), (True, "web_ui"))
    self.assertTrue(common.read_arm_policy(self.dir)["arm_while_ap_active"])
    common.atomic_write_json(self.dir / common.ARM_POLICY_FILE, {"arm_while_ap_active": 1})
    self.assertIsNone(common.read_arm_policy(self.dir))

    p = pc.MockPanda(6)
    p.maint_unlocked = False  # works while driving
    t = pc.MockTransport(p)
    self.assertEqual(pc.set_arm_policy(t, True), 0)
    self.assertEqual(p.requests[-1], ("app", 0xA7, 1, 0))
    self.assertEqual(protocol.CONFIG.unpack(p.config)["arm_while_ap_active"], 1)
    self.assertTrue(p.status["flags"] & (1 << 10))
    self.assertIn("ARM_WHILE_AP", protocol.bit_names(p.status["flags"], protocol.STATUS_FLAG_NAMES))
    self.assertEqual(t.control_in(0xA7, 2, 0, 1), b"\x03")
    self.assertEqual(t.control_in(0xA7, 0, 1, 1), b"\x03")
    self.assertEqual(t.control_in(0xA7, 0xFF, 0xFF, 1), b"\x00")
    self.assertTrue(p.status["flags"] & (1 << 10))
    with self.assertRaises(ValueError):
      pc.set_arm_policy(t, 2)
    self.assertEqual(pc.set_arm_policy(t, False), 0)
    self.assertFalse(p.status["flags"] & (1 << 10))
    p.allow_m3_coop = False  # M2a image
    self.assertEqual(pc.set_arm_policy(t, True), 2)
    self.assertEqual(pc.set_arm_policy(t, False), 0)
    p.maint_unlocked = True
    self.assertEqual(pc.set_config_fields(t, arm_while_ap_active=1), 2)  # parked commit is locked too
    self.assertEqual(protocol.CONFIG.unpack(p.config)["arm_while_ap_active"], 0)

  def test_monitor_syncs_arm_policy(self):
    p = pc.MockPanda(6)
    p.maint_unlocked = False
    d, clk = self.daemon(p)
    self.steps(d, clk)
    ac = d.live.snapshot()["arm_control"]
    self.assertEqual((ac["desired"], ac["actual"], ac["pending"]), (None, False, False))
    common.write_arm_policy(self.dir, True, "test")
    self.steps(d, clk, 1)
    ac = d.live.snapshot()["arm_control"]
    self.assertEqual((ac["desired"], ac["actual"], ac["pending"], ac["last_gate_name"]), (True, True, False, "OK"))
    self.steps(d, clk, 4)
    self.assertEqual([r for r in p.requests if r[1] == 0xA7], [("app", 0xA7, 1, 0)])  # once, then in sync
    self.assertEqual(web_ui.arm_view(dict(d.live.snapshot(), info={"fw_version": "fsd-hybrid-m3.2.8"}))["label"],
                     "DIRECT")

    p.allow_m3_coop = False  # M2a: one refused attempt, latched until a new request
    pc.set_arm_policy(pc.MockTransport(p), False)
    p.requests.clear()
    self.steps(d, clk, 4)
    self.assertEqual(len([r for r in p.requests if r[1] == 0xA7]), 1)
    ac = d.live.snapshot()["arm_control"]
    self.assertEqual((ac["pending"], ac["last_gate"]), (True, 2))
    self.assertEqual(web_ui.arm_view(d.live.snapshot())["label"], "M2A LOCK")
    d.disconnect()
    ac = d.live.snapshot()["arm_control"]
    self.assertEqual((ac["desired"], ac["actual"], ac["last_gate"]), (True, None, None))

    # Older versioned firmware (< M3.2.8): proactively detected as FW OLD on connect (zero 0xA7 sent)
    class OldFwPanda(pc.MockPanda):
      def control(self, t, req, value, index):
        if req == 0xA7:
          self.requests.append((self.mode, req, value, index))
          return b""
        return super().control(t, req, value, index)

    p_m327 = OldFwPanda(6)
    p_m327.version = b"fsd-hybrid-m3.2.7"
    self.assertIsNone(pc.set_arm_policy(pc.MockTransport(p_m327), True))
    p_m327.requests.clear()
    common.write_arm_policy(self.dir, True, "test")
    d_m327, clk_m327 = self.daemon(p_m327)
    self.steps(d_m327, clk_m327, 4)
    self.assertEqual([r for r in p_m327.requests if r[1] == 0xA7], [])  # never probed on < m3.2.8
    self.assertEqual(d_m327.bad_records, 0)
    self.assertFalse(common.read_arm_policy(self.dir)["arm_while_ap_active"])  # cleared so upgrade won't enable it
    self.assertEqual(web_ui.arm_view(d_m327.live.snapshot())["label"], "FW OLD")
    self.assertEqual(web_ui.arm_view(d_m327.live.snapshot())["kind"], "locked")

    # Unversioned/custom firmware returning 0 B for 0xA7: disable toggle once, clear stale True, no bad_records storm
    p_old = OldFwPanda(6)
    p_old.version = b"fsd-hybrid-m3"
    common.write_arm_policy(self.dir, True, "test")
    d_old, clk_old = self.daemon(p_old)
    self.steps(d_old, clk_old, 60)  # > 50 status polls: must never hit TransportError("too many corrupt records")
    self.assertEqual(len([r for r in p_old.requests if r[1] == 0xA7]), 1)
    self.assertEqual(d_old.bad_records, 0)
    ac_old = d_old.live.snapshot()["arm_control"]
    self.assertEqual((ac_old["supported"], ac_old["pending"], ac_old["desired"]), (False, False, False))
    self.assertFalse(common.read_arm_policy(self.dir)["arm_while_ap_active"])  # cleared so upgrade won't surprise user
    self.assertEqual(web_ui.arm_view(d_old.live.snapshot())["label"], "FW OLD")
    self.assertEqual(web_ui.arm_view(d_old.live.snapshot())["kind"], "locked")

    # Disk error while clearing rejected arm_policy.json reports failure and retries until persisted
    p_retry = OldFwPanda(6)
    p_retry.version = b"fsd-hybrid-m3"
    common.write_arm_policy(self.dir, True, "test")
    d_retry, clk_retry = self.daemon(p_retry)
    with mock.patch.object(common, "write_arm_policy", side_effect=OSError("disk full")):
      self.steps(d_retry, clk_retry, 1)
    ac_retry = d_retry.live.snapshot()["arm_control"]
    self.assertEqual(ac_retry.get("clear_error"), "disk full")
    self.assertTrue(common.read_arm_policy(self.dir)["arm_while_ap_active"])
    self.steps(d_retry, clk_retry, 1)  # next poll succeeds and clears arm_policy.json
    self.assertFalse(common.read_arm_policy(self.dir)["arm_while_ap_active"])
    self.assertNotIn("clear_error", d_retry.live.snapshot()["arm_control"])
    self.assertEqual(len([r for r in p_retry.requests if r[1] == 0xA7]), 1)

    # Non-empty malformed 0xA7 reply still raises ProtocolError and counts as a bad record
    class BadArmPanda(pc.MockPanda):
      def control(self, t, req, value, index):
        if req == 0xA7:
          self.requests.append((self.mode, req, value, index))
          return b"\xFF"
        return super().control(t, req, value, index)

    p_bad = BadArmPanda(6)
    common.write_arm_policy(self.dir, True, "test")
    with self.assertRaises(protocol.ProtocolError):
      pc.set_arm_policy(pc.MockTransport(p_bad), True)
    d_bad, clk_bad = self.daemon(p_bad)
    self.steps(d_bad, clk_bad, 1)
    self.assertGreater(d_bad.bad_records, 0)

  def test_arm_view_web_api_and_screen_toggle(self):
    live = {"connected": True, "snapshot_wall_s": None, "status": {"flags": 0},
            "info": {"fw_version": "fsd-hybrid-m3.2.8"}, "arm_control": {"desired": True}}
    lab = lambda **kw: web_ui.arm_view(dict(live, **kw))["label"]  # noqa: E731
    self.assertEqual(lab(), "SYNC DIRECT")
    self.assertEqual(lab(arm_control={}), "OEM IDLE")
    self.assertEqual(lab(status={"flags": 1 << 10}, arm_control={}), "DIRECT")
    self.assertEqual(lab(status={"flags": 1 << 10}, arm_control={"desired": False}), "SYNC IDLE")
    self.assertEqual(lab(info={"fw_version": "fsd-hybrid-m2a"}), "M2A LOCK")
    self.assertEqual(lab(info={"fw_version": "fsd-hybrid-m3.2.7"}, arm_control={}), "FW OLD")
    self.assertEqual(lab(info={"fw_version": "fsd-hybrid-m3.2.7-dirty"}, arm_control={}), "FW OLD")
    self.assertEqual(lab(info={"fw_version": "fsd-hybrid-m3.2.8-dirty"}, arm_control={}), "OEM IDLE")
    self.assertEqual(lab(arm_control={"desired": True, "supported": False}), "FW OLD")
    self.assertEqual(lab(arm_control={"desired": True, "last_gate": 3}), "CFG ERROR")
    self.assertEqual(lab(connected=False), "ARM --")

    srv = web_ui.make_server(self.dir, "127.0.0.1", 0, live_fn=lambda: dict(live, snapshot_wall_s=time.time()))
    port = srv.server_address[1]
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    def req(method, path, body=None, ctype="application/json"):
      c = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
      c.request(method, path, body=body, headers={"Content-Type": ctype})
      r = c.getresponse()
      out = (r.status, r.read())
      c.close()
      return out

    try:
      code, body = req("POST", "/api/arm-policy", '{"enabled": true}')
      self.assertEqual((code, json.loads(body)["arm_policy"]["arm_while_ap_active"]), (200, True))
      self.assertEqual(common.read_arm_policy(self.dir)["source"], "web_ui")
      for bad in ('{"enabled": 1}', '{"mode": "on"}', "nope"):
        self.assertEqual(req("POST", "/api/arm-policy", bad)[0], 400, bad)
      self.assertEqual(req("POST", "/api/arm-policy", '{"enabled": false}', "text/plain")[0], 415)
      self.assertTrue(common.read_arm_policy(self.dir)["arm_while_ap_active"])  # rejected posts change nothing
      snap = json.loads(req("GET", "/api/live")[1])
      self.assertEqual(snap["arm_view"]["kind"], "pending")
      html = req("GET", "/")[1].decode()
      self.assertIn('id="armPolicy"', html)
      self.assertIn("/api/arm-policy", html)
    finally:
      srv.shutdown()
      srv.server_close()

    layout = su.compute_layout(2160, 1080)
    rects = [layout[k] for k in su.CONTROLS]
    for i, (x, y, w, h) in enumerate(rects):
      self.assertTrue(181 < y and y + h + 6 <= 1080 and x + w + 6 <= 2160, su.CONTROLS[i])
      for (x2, y2, w2, h2) in rects[i + 1:]:
        self.assertTrue(x + w <= x2 or x2 + w2 <= x or y + h <= y2 or y2 + h2 <= y, su.CONTROLS[i])
    self.assertGreaterEqual(min(layout["kill_nag_btn"][3], layout["sl_nag_btn"][3]), 110)
    x, y, w, h = layout["arm_btn"]
    self.assertEqual(su.screen_action(1, layout, x + w / 2, y + h / 2), "arm_btn")

    vm = su.build_view_model(dict(live, arm_control={}), {})
    self.assertEqual((vm["arm_kind"], vm["arm_enabled"]), ("off", False))
    logs = []
    self.assertIs(su.toggle_arm_policy(self.dir, vm, logs.append), False)  # the file (True) wins
    self.assertIs(su.toggle_arm_policy(self.dir, vm, logs.append), True)
    (self.dir / common.ARM_POLICY_FILE).unlink()
    self.assertIs(su.toggle_arm_policy(self.dir, vm, logs.append), True)   # effective = actual (off)
    locked = su.build_view_model(dict(live, info={"fw_version": "fsd-hybrid-m2a"}), {})
    self.assertIsNone(su.toggle_arm_policy(self.dir, locked, logs.append))
    self.assertIsNone(su.toggle_arm_policy(self.dir, su.build_view_model(dict(live, connected=False), {}),
                                           logs.append))
    self.assertTrue(common.read_arm_policy(self.dir)["arm_while_ap_active"])

  def test_screen_ui_glyphs_in_dashboard_font(self):
    """Dashboard.ttf is a CJK subset: every non-ASCII character screen_ui.py draws must be in its cmap."""
    data = (ROOT / "host" / "Dashboard.ttf").read_bytes()
    tables = {data[12 + 16 * i:16 + 16 * i]: struct.unpack_from(">I", data, 20 + 16 * i)[0]
              for i in range(struct.unpack_from(">H", data, 4)[0])}
    base, cmap = tables[b"cmap"], set()
    for i in range(struct.unpack_from(">H", data, base + 2)[0]):
      sub = base + struct.unpack_from(">I", data, base + 8 + 8 * i)[0]
      fmt = struct.unpack_from(">H", data, sub)[0]
      if fmt == 4:
        seg = struct.unpack_from(">H", data, sub + 6)[0] // 2
        ends, starts, deltas, offs = (struct.unpack_from(f">{seg}{c}", data, sub + 14 + k * 2 * seg + (2 if k else 0))
                                      for k, c in enumerate("HHhH"))
        ro = sub + 16 + 6 * seg
        for j in range(seg):
          for cp in range(starts[j], ends[j] + 1):
            g = cp + deltas[j] if not offs[j] else struct.unpack_from(">H", data, ro + 2 * j + offs[j] + 2 * (cp - starts[j]))[0]
            if g & 0xFFFF and cp != 0xFFFF:
              cmap.add(cp)
      elif fmt == 12:
        for j in range(struct.unpack_from(">I", data, sub + 12)[0]):
          lo, hi, _ = struct.unpack_from(">III", data, sub + 16 + 12 * j)
          cmap.update(range(lo, hi + 1))
    used = {c for c in (ROOT / "host" / "screen_ui.py").read_text(encoding="utf-8") if ord(c) > 126}
    self.assertGreater(len(used), 100)
    self.assertEqual(sorted(c for c in used if ord(c) not in cmap), [])

  # ---------------------------------------------------------------- Tesla nag (KillNag / SLNag)

  def test_nag_control_file(self):
    self.assertIsNone(common.read_nag_control(self.dir))
    rec = common.write_nag_control(self.dir, "kill", "web_ui")
    self.assertEqual((rec["desired_nag"], rec["source"]), ("kill", "web_ui"))
    self.assertEqual(common.read_nag_control(self.dir)["desired_nag"], "kill")
    with self.assertRaises(ValueError):
      common.write_nag_control(self.dir, "bogus", "web_ui")
    common.atomic_write_json(self.dir / common.NAG_CONTROL_FILE, {"desired_nag": "nope"})
    self.assertIsNone(common.read_nag_control(self.dir))

  def test_set_nag_mode_against_mock(self):
    p = pc.MockPanda(6)
    t = pc.MockTransport(p)
    self.assertEqual(pc.set_nag_mode(t, 1), 0)
    self.assertEqual(protocol.CONFIG.unpack(p.config)["nag_mode"], 1)
    self.assertTrue(p.status["flags"] & (1 << 8))
    self.assertFalse(p.status["flags"] & (1 << 9))
    self.assertEqual([r[1] for r in self.cfg_writes(p)], [0xA4] * 48 + [0xA5])
    self.assertEqual(pc.set_nag_mode(t, 2), 0)          # mutually exclusive
    self.assertTrue(p.status["flags"] & (1 << 9))
    self.assertFalse(p.status["flags"] & (1 << 8))
    # one commit can set enabled + nag_mode together
    self.assertEqual(pc.set_config_fields(t, enabled=1, nag_mode=1), 0)
    cfg = protocol.CONFIG.unpack(p.config)
    self.assertEqual((cfg["enabled"], cfg["nag_mode"]), (1, 1))
    self.assertTrue(p.status["flags"] & (1 << 3) and p.status["flags"] & (1 << 8))

  def test_monitor_syncs_nag_solo(self):
    p = pc.MockPanda(6)
    p.status["flags"] |= 1 << 4  # MAINT_UNLOCKED (parked)
    common.write_nag_control(self.dir, "kill", "test")
    d, clk = self.daemon(p)
    self.steps(d, clk, 2)
    self.assertEqual(self.cfg_writes(p), [("app", 0xA6, 0xFF, 1)])
    nc = d.live.snapshot()["nag_control"]
    self.assertEqual((nc["desired"], nc["actual"], nc["pending"]), ("kill", "kill", False))
    self.assertTrue(p.status["flags"] & (1 << 8))

  def test_monitor_syncs_coop_and_nag_combined(self):
    p = pc.MockPanda(6)
    p.status["flags"] |= 1 << 4
    common.write_coop_control(self.dir, True, "test")
    common.write_nag_control(self.dir, "sl", "test")
    d, clk = self.daemon(p)
    self.steps(d, clk, 2)
    self.assertEqual(self.cfg_writes(p), [("app", 0xA6, 1, 2)])
    snap = d.live.snapshot()
    self.assertEqual((snap["coop_control"]["actual"], snap["coop_control"]["pending"]), (True, False))
    self.assertEqual((snap["nag_control"]["actual"], snap["nag_control"]["pending"]), ("sl", False))
    self.assertTrue(snap["status"]["flags"] & (1 << 3) and snap["status"]["flags"] & (1 << 9))

  def test_monitor_nag_while_driving_and_latches_m2a(self):
    p = pc.MockPanda(6)
    p.maint_unlocked = False
    d, clk = self.daemon(p)
    common.write_nag_control(self.dir, "kill", "test")
    self.steps(d, clk, 4)
    self.assertEqual(self.cfg_writes(p), [("app", 0xA6, 0xFF, 1)])
    nc = d.live.snapshot()["nag_control"]
    self.assertEqual((nc["desired"], nc["pending"], nc["actual"]), ("kill", False, "kill"))

    pm = pc.MockPanda(6)
    pm.allow_m3_coop = False
    pm.status["flags"] |= 1 << 4
    common.write_nag_control(self.dir, "kill", "test")
    d2, clk2 = self.daemon(pm)
    self.steps(d2, clk2, 6)
    self.assertEqual(len(self.cfg_writes(pm)), 1)  # one attempt, then latched
    nc = d2.live.snapshot()["nag_control"]
    self.assertEqual((nc["pending"], nc["last_gate"], nc["last_gate_name"]), (True, 2, "DISABLED_IN_ROUTE1"))

  def test_fault_exit_records_last_coop_exit(self):
    p = pc.MockPanda(6)
    p.status["state"] = 3  # COOP_ACTIVE
    d, clk = self.daemon(p)
    self.steps(d, clk, 1)
    self.assertIsNone(d.live.snapshot()["last_coop_exit"])
    p.status["state"] = 5  # FAULT_BYPASS
    p.status["fault_mask"] = 1 << 1  # RX_TIMEOUT
    self.steps(d, clk, 1)
    self.assertEqual(d.live.snapshot()["last_coop_exit"]["reason"], "RX_TIMEOUT")

    pb = pc.MockPanda(6)
    pb.status["state"] = 4  # COOP_RETURNING
    d2, clk2 = self.daemon(pb)
    self.steps(d2, clk2, 1)
    pb.status["state"] = 0  # BOOT_BYPASS, no fault
    self.steps(d2, clk2, 1)
    self.assertEqual(d2.live.snapshot()["last_coop_exit"]["reason"], "BYPASS")

  def test_nag_view_and_driver_view_age_clamp(self):
    base = {"connected": True, "status": {"flags": 0}, "info": {"fw_version": "fsd-hybrid-m3"}}
    self.assertEqual(web_ui.nag_view(dict(base, nag_control={"desired": "kill"}))["kind"], "pending")
    self.assertEqual(web_ui.nag_view(dict(base, status={"flags": 1 << 8}))["actual"], "kill")
    self.assertEqual(web_ui.nag_view(dict(base, status={"flags": 1 << 9}))["mode"], "sl")
    self.assertEqual(web_ui.nag_view(dict(base, stale=True))["kind"], "unknown")
    self.assertTrue(web_ui.nag_view(dict(base, info={"fw_version": "fsd-hybrid-m2a"}))["locked"])
    self.assertEqual(web_ui.nag_view(dict(base, info={"fw_version": "fsd-hybrid-m2a"}))["lock_label"], "M2A LOCK")
    cfg_err = web_ui.nag_view(dict(base, nag_control={"desired": "sl", "last_gate": 3}))
    self.assertEqual((cfg_err["kind"], cfg_err["locked"], cfg_err["lock_label"]), ("locked", True, "CFG ERROR"))
    # Pending OFF while firmware is still active must preserve actual mode for UI display
    pend_off = web_ui.nag_view(dict(base, status={"flags": 1 << 8}, nag_control={"desired": "off"}))
    self.assertEqual((pend_off["actual"], pend_off["desired"], pend_off["pending"]), ("kill", "off", True))
    # df33a2a fix: a last_coop_exit timestamp in the future never yields a negative age
    common.atomic_write_json(self.dir / common.DRIVER_VIEW_FILE, True)
    live = {"connected": True, "status": {"flags": 0}, "snapshot_mono_ns": 1000,
            "telemetry": [], "driver_seen": {}, "last_coop_exit": {"reason": "BRAKE", "mono_ns": 5_000_000_000}}
    self.assertEqual(web_ui.driver_view(live, self.dir)["last_exit"]["age_s"], 0)

  def test_web_post_api_nag(self):
    live = {"connected": True, "snapshot_wall_s": None, "status": {"flags": 1 << 8},
            "info": {"fw_version": "fsd-hybrid-m3"}, "nag_control": {"desired": "kill"}}
    srv = web_ui.make_server(self.dir, "127.0.0.1", 0, live_fn=lambda: dict(live, snapshot_wall_s=time.time()))
    port = srv.server_address[1]
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    def post(body, ctype="application/json", path="/api/nag"):
      c = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
      c.request("POST", path, body=body, headers={"Content-Type": ctype})
      r = c.getresponse()
      out = (r.status, json.loads(r.read()))
      c.close()
      return out

    try:
      code, body = post(json.dumps({"mode": "kill"}))
      self.assertEqual((code, body["ok"], body["nag_control"]["desired_nag"]), (200, True, "kill"))
      self.assertEqual(common.read_nag_control(self.dir)["desired_nag"], "kill")
      self.assertEqual(post(json.dumps({"mode": "sl"}))[0], 200)
      self.assertEqual(common.read_nag_control(self.dir)["desired_nag"], "sl")
      for bad in ('{"mode": "nope"}', '{"mode": 1}', "[true]", "not json", "{}"):
        self.assertEqual(post(bad)[0], 400, bad)
      self.assertEqual(post('{"mode": "off"}', ctype="text/plain")[0], 415)
      self.assertEqual(post('{"mode": "off"}', path="/api/other")[0], 404)

      c = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
      c.request("GET", "/api/live")
      snap = json.loads(c.getresponse().read())
      c.close()
      self.assertEqual(snap["nag_view"]["actual"], "kill")

      c = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
      c.request("GET", "/")
      html = c.getresponse().read().decode()
      c.close()
      self.assertIn('id="killNag"', html)
      self.assertIn('id="slNag"', html)
      self.assertIn("/api/nag", html)
      self.assertIn(": syncing OFF", html)
      self.assertIn("L&&L.driver_view", html)  # df33a2a fix: toggle driver view offline
    finally:
      srv.shutdown()
      srv.server_close()

  def test_screen_nag_layout_and_toggle(self):
    layout = su.compute_layout(2160, 1080)
    self.assertGreaterEqual(layout["kill_nag_btn"][3], 110)
    self.assertGreaterEqual(layout["sl_nag_btn"][3], 110)

    live = {"connected": True, "status": {"flags": 0}, "info": {"fw_version": "fsd-hybrid-m3"},
            "nag_control": {"desired": None}}
    vm = su.build_view_model(live, {})
    self.assertEqual((vm["nag_kind"], vm["nag_mode"]), ("off", "off"))
    logs = []
    self.assertEqual(su.toggle_nag(self.dir, vm, "kill", logs.append), "kill")  # off -> kill
    self.assertEqual(common.read_nag_control(self.dir)["desired_nag"], "kill")
    vm = su.build_view_model(dict(live, nag_control={"desired": "kill"}), {})
    self.assertEqual(su.toggle_nag(self.dir, vm, "sl", logs.append), "sl")      # kill -> sl (direct)
    vm = su.build_view_model(dict(live, nag_control={"desired": "sl"}), {})
    self.assertEqual(su.toggle_nag(self.dir, vm, "sl", logs.append), "off")     # sl -> off
    self.assertEqual(common.read_nag_control(self.dir)["desired_nag"], "off")
    locked = su.build_view_model(dict(live, info={"fw_version": "fsd-hybrid-m2a"}), {})
    self.assertIsNone(su.toggle_nag(self.dir, locked, "kill", logs.append))
    self.assertEqual(common.read_nag_control(self.dir)["desired_nag"], "off")   # unchanged
    self.assertEqual(locked["nag_view"]["lock_label"], "M2A LOCK")
    cfg_err_vm = su.build_view_model(dict(live, nag_control={"desired": "kill", "last_gate": 3}), {})
    self.assertEqual(cfg_err_vm["nag_view"]["lock_label"], "CFG ERROR")
    for target in ("off", "sl"):
      pending = su.build_view_model(dict(live, status={"flags": 1 << 8}, nag_control={"desired": target}), {})
      self.assertTrue(pending["nag_pending"])
      self.assertEqual((pending["nag_actual"], pending["nag_desired"]), ("kill", target))


if __name__ == "__main__":
  unittest.main()
