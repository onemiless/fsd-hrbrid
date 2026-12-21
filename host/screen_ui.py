"""Standalone Comma 3 / 3X on-device OLED dashboard (AGNOS pyray + /tmp/drmfd.sock).

  /usr/local/venv/bin/python -m host.screen_ui [--data-dir /data/fsd-hybrid]

Design invariants:
  - Standalone AGNOS screen app: uses only AGNOS's built-in /usr/local/venv pyray + magic.service
    (/tmp/drmfd.sock) and Python 3 stdlib.
  - Strictly read-only with respect to Panda: never opens USB/SPI; reads only monitor_daemon's
    tmpfs snapshot (live_state.json) and video_status.json. A crash or hang here cannot affect
    Panda's CAN forwarding or safety state machine.
  - OLED burn-in conscious: pure dark theme, slow +/-6 px pixel shift, DIM brightness cycle,
    and SLEEP (backlight off; tap anywhere to wake).
"""

import argparse
import array
import fcntl
import math
import os
import signal
import socket
import stat
import struct
import sys
import time
from pathlib import Path

from host import common, protocol, web_ui

DRM_SOCK_PATH = "/tmp/drmfd.sock"
DRM_DEVICE_PATH = "/dev/dri/card0"
BACKLIGHT_DIR = Path("/sys/class/backlight/panel0-backlight")
POWER_SUPPLY_DIR = Path("/sys/class/power_supply")
DIM_LEVELS_PCT = (65, 25, 8)
BL_ON = 0
BL_OFF = 4

# RGB(A) palette for OLED
C_BG = (6, 8, 12, 255)
C_CARD = (16, 21, 32, 255)
C_CARD_ALT = (21, 28, 43, 255)
C_BORDER = (34, 46, 68, 255)
C_GRID = (30, 41, 59, 255)
C_TEXT = (232, 238, 248, 255)
C_MUTED = (138, 154, 179, 255)
C_DIM = (88, 102, 125, 255)
C_BLUE = (56, 189, 248, 255)
C_INDIGO = (129, 140, 248, 255)
C_PURPLE = (167, 139, 250, 255)
C_GREEN = (34, 197, 94, 255)
C_TEAL = (20, 184, 166, 255)
C_AMBER = (245, 158, 11, 255)
C_RED = (239, 68, 68, 255)
C_DARK_RED = (127, 29, 29, 255)
C_DARK_GREEN = (20, 83, 45, 255)
C_DARK_AMBER = (120, 53, 15, 255)
C_DARK_BLUE = (12, 74, 110, 255)

COOP_COLORS = {"waiting": C_AMBER, "on": C_GREEN, "off": C_BLUE, "pending": C_AMBER, "locked": C_DIM, "unknown": C_DIM}

STATE_STYLE = {
  "BOOT_BYPASS": (C_AMBER, C_DARK_AMBER),
  "ARMING_WAIT": (C_AMBER, C_DARK_AMBER),
  "PASSTHROUGH": (C_BLUE, C_DARK_BLUE),
  "COOP_ACTIVE": (C_GREEN, C_DARK_GREEN),
  "COOP_RETURNING": (C_TEAL, C_DARK_BLUE),
  "FAULT_BYPASS": (C_RED, C_DARK_RED),
  "DISCONNECTED": (C_RED, C_DARK_RED),
  "STALE": (C_RED, C_DARK_RED),
}


# ------------------------------------------------------------------ DRM FD handoff (AGNOS magic.service)


def acquire_drm_fd(sock_path=DRM_SOCK_PATH, timeout_s=15.0):
  """Connect to AGNOS magic.service Unix socket and receive the duplicated DRM master FD.

  Returns (sock, drm_fd). Caller MUST keep `sock` open while rendering; closing `sock` notifies
  magic.service to reclaim the display and redraw the comma background.
  """
  deadline = time.monotonic() + max(0.1, float(timeout_s))
  cmsg_size = socket.CMSG_SPACE(array.array("i", [0]).itemsize)
  last_err = None
  while True:
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
      sock.settimeout(2.0)
      sock.connect(str(sock_path))
      _msg, ancdata, _flags, _addr = sock.recvmsg(16, cmsg_size)
      for cmsg_level, cmsg_type, cmsg_data in ancdata:
        if cmsg_level == socket.SOL_SOCKET and cmsg_type == socket.SCM_RIGHTS:
          fds = array.array("i")
          fds.frombytes(cmsg_data[:len(cmsg_data) - (len(cmsg_data) % fds.itemsize)])
          if fds:
            sock.settimeout(None)
            return sock, int(fds[0])
      raise OSError(f"{sock_path}: no SCM_RIGHTS DRM FD received")
    except OSError as e:
      last_err = e
      try:
        sock.close()
      except OSError:
        pass
      if time.monotonic() >= deadline:
        raise TimeoutError(f"timed out waiting for {sock_path}: {last_err}") from last_err
      time.sleep(0.2)


def open_drm_fd(sock_path=DRM_SOCK_PATH, drm_device=DRM_DEVICE_PATH, timeout_s=15.0):
  """Acquire a DRM master FD: via magic.service socket when present, or directly from /dev/dri/card0.

  Returns (sock_or_None, drm_fd, source_desc). Direct DRM allows running without AGNOS magic.service.
  """
  if sock_path:
    try:
      if stat.S_ISSOCK(os.stat(str(sock_path)).st_mode):
        try:
          sock, fd = acquire_drm_fd(sock_path, timeout_s=min(3.0, float(timeout_s)))
          return sock, fd, str(sock_path)
        except TimeoutError:
          pass  # stale socket after magic.service stopped; fall back to direct DRM
    except OSError:
      pass

  deadline = time.monotonic() + max(0.1, float(timeout_s))
  last_err = None
  while True:
    try:
      fd = os.open(str(drm_device), os.O_RDWR | os.O_CLOEXEC)
      return None, fd, str(drm_device)
    except OSError as e:
      last_err = e
      if time.monotonic() >= deadline:
        raise TimeoutError(f"timed out opening {drm_device}: {last_err}") from last_err
      time.sleep(0.2)


# ------------------------------------------------------------------ backlight / OLED power


class ScreenPowerController:
  """Controls Comma 3 panel backlight brightness and sleep/wake via sysfs."""

  def __init__(self, data_dir, backlight_dir=BACKLIGHT_DIR, levels_pct=DIM_LEVELS_PCT):
    self.dir = Path(backlight_dir)
    self.levels_pct = tuple(levels_pct)
    self.preference = Path(data_dir) / "screen_brightness.json"
    saved = common.read_json(self.preference)
    self.level_idx = self.levels_pct.index(saved) if saved in self.levels_pct else 0
    self.sleeping = False
    self.max_brightness = self._read_int("max_brightness", 1023)

  def _read_int(self, name, default):
    try:
      return int((self.dir / name).read_text().strip())
    except (OSError, ValueError):
      return default

  def _write_int(self, name, value):
    try:
      (self.dir / name).write_text(f"{int(value)}\n")
      return True
    except OSError:
      return False

  @property
  def brightness_pct(self):
    return 0 if self.sleeping else self.levels_pct[self.level_idx]

  def apply_awake(self):
    self.sleeping = False
    pct = self.levels_pct[self.level_idx]
    val = max(1, int(round(self.max_brightness * pct / 100.0)))
    self._write_int("bl_power", BL_ON)
    self._write_int("brightness", val)
    return pct

  def cycle_dim(self):
    if self.sleeping:
      return self.apply_awake()
    self.level_idx = (self.level_idx + 1) % len(self.levels_pct)
    pct = self.apply_awake()
    common.atomic_write_json(self.preference, pct)
    return pct

  def sleep(self):
    self.sleeping = True
    self._write_int("brightness", 0)
    self._write_int("bl_power", BL_OFF)
    return 0

  def wake(self):
    if self.sleeping:
      return self.apply_awake()
    return self.brightness_pct


# ------------------------------------------------------------------ host system info (read-only)


def _iface_ipv4(ifname):
  """IPv4 address of a Linux network interface via SIOCGIFADDR (stdlib only, no subprocess)."""
  SIOCGIFADDR = 0x8915
  s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
  try:
    req = struct.pack("256s", ifname[:15].encode("ascii", "ignore"))
    res = fcntl.ioctl(s.fileno(), SIOCGIFADDR, req)
    return socket.inet_ntoa(res[20:24])
  except OSError:
    return None
  finally:
    s.close()


def read_sys_info(data_dir, power_dir=POWER_SUPPLY_DIR, ifaces=("wlan0", "eth0", "usb0")):
  """Read lightweight non-blocking host diagnostics (IP, disk free, PMIC USB/battery voltage)."""
  ip = None
  for name in ifaces:
    ip = _iface_ipv4(name)
    if ip:
      break

  def _volts(node):
    try:
      uv = int((Path(power_dir) / node / "voltage_now").read_text().strip())
      return uv / 1e6 if uv > 0 else None
    except (OSError, ValueError):
      return None

  try:
    disk_gb = common.free_mb(data_dir) / 1024.0
  except OSError:
    disk_gb = None

  return {
    "ip": ip or "offline",
    "disk_free_gb": disk_gb,
    "usb_v": _volts("usb"),
    "batt_v": _volts("battery"),
    "clock": time.strftime("%H:%M:%S"),
  }


# ------------------------------------------------------------------ pure view-model builder (testable)


def _fnum(v, default=0.0):
  try:
    x = float(v)
    return x if math.isfinite(x) else default
  except (TypeError, ValueError):
    return default


def _fmt_uptime(seconds):
  s = max(0, int(seconds or 0))
  h, rem = divmod(s, 3600)
  m, sec = divmod(rem, 60)
  return f"{h:02d}:{m:02d}:{sec:02d}"


def _video_summary(video):
  if not isinstance(video, dict):
    return "no status", C_MUTED
  st = str(video.get("status") or "unknown")
  segs = int(video.get("segments") or 0)
  if st == "recording":
    return f"REC ({segs} segs)", C_GREEN
  if st == "no_uvc_camera_csi_detected":
    return "standby (no UVC)", C_MUTED
  if st == "low_disk":
    return "paused (low disk)", C_AMBER
  return f"{st} ({segs})", C_MUTED


def load_live_snapshot(data_dir, now_wall_s=None):
  """Read monitor_daemon's live snapshot + video_status.json with web_ui's freshness rules."""
  now = time.time() if now_wall_s is None else float(now_wall_s)
  raw = common.read_json(common.live_state_path(data_dir), None)
  live = web_ui.fresh_live(raw, now)
  live["driver_view"] = web_ui.driver_view(live, data_dir)
  live["video"] = common.read_json(Path(data_dir) / common.VIDEO_STATUS_FILE, None)
  return live


def build_view_model(live, sys_info, brightness_pct=65, max_chart_pts=240):
  """Convert raw live snapshot + host info into a clean, bounded dict for rendering & tests."""
  live = live or {}
  sys_info = sys_info or {}
  connected = bool(live.get("connected"))
  stale = bool(live.get("stale"))
  st = live.get("status") if isinstance(live.get("status"), dict) else None
  info = live.get("info") if isinstance(live.get("info"), dict) else {}
  telem_list = live.get("telemetry") if isinstance(live.get("telemetry"), list) else []
  last = telem_list[-1] if telem_list and isinstance(telem_list[-1], dict) else {}

  if stale:
    state_name = "STALE"
  elif not connected or st is None:
    state_name = "DISCONNECTED"
  else:
    state_name = str(st.get("state_name") or protocol.STATE_NAMES.get(st.get("state"), "UNKNOWN"))

  state_fg, state_bg = STATE_STYLE.get(state_name, (C_AMBER, C_DARK_AMBER))

  flags = int(st.get("flags") or 0) if st else 0
  coop_enabled = bool(flags & (1 << 3))  # STATUS_FLAG COOP_ENABLED
  relay_engaged = bool(flags & (1 << 0)) or bool(st and st.get("relay_driven"))
  fault_mask = int(st.get("fault_mask") or 0) if st else 0
  faults = list(st.get("faults") or protocol.bit_names(fault_mask, protocol.FAULT_BIT_NAMES)) if st else []

  tflags = int(last.get("flags") or 0)
  brake_on = bool(tflags & (1 << 2))
  aeb_active = bool(tflags & (1 << 5)) or int(last.get("das_aeb_event") or 0) > 0
  modified_488 = bool(tflags & (1 << 9))

  v_ego_mps = _fnum(last.get("v_ego_mps"))
  speed_kph = v_ego_mps * 3.6
  set_speed_kph = _fnum(last.get("das_set_speed_kph"))
  fsd_deg = _fnum(last.get("fsd_angle_deg"))
  out_deg = _fnum(last.get("out_angle_deg"))
  meas_deg = _fnum(last.get("meas_angle_deg"))
  torque_nm = _fnum(last.get("driver_torque_nm"))
  accel_min = _fnum(last.get("das_accel_min_mps2"))
  accel_max = _fnum(last.get("das_accel_max_mps2"))
  pedal = last.get("accel_pedal_pos_pct")
  pedal_str = "--" if pedal is None or int(pedal) >= 255 else f"{int(pedal)}%"

  gear = protocol.GEAR_NAMES.get(int(last.get("gear") or 0), "--")
  ap_state = protocol.AP_STATE_NAMES.get(int(last.get("das_autopilot_state") or 0), "--")
  eac_status = protocol.EAC_STATUS_NAMES.get(int(last.get("epas_eac_status") or 0), "--")
  ctrl_type = protocol.STEER_CTRL_NAMES.get(int(last.get("steer_ctrl_type") or 0), "--")
  steer_proto = str((st or {}).get("steer_proto_name") or protocol.STEER_PROTO_NAMES.get((st or {}).get("steer_proto", 0), "UNKNOWN"))
  harness = str((st or {}).get("harness_name") or protocol.HARNESS_NAMES.get((st or {}).get("harness_status", 0), "NC"))
  hw_name = str((st or {}).get("hw_name") or info.get("hw_name") or "--")
  fw_ver = str(info.get("fw_version") or "--")

  can_rx = (st or {}).get("can_rx_cnt") or [0, 0, 0]
  can_fwd = (st or {}).get("can_fwd_cnt") or [0, 0, 0]
  if len(can_rx) < 3:
    can_rx = [0, 0, 0]
  if len(can_fwd) < 3:
    can_fwd = [0, 0, 0]

  video_text, video_color = _video_summary(live.get("video"))
  coop = web_ui.coop_view(live)
  nag = web_ui.nag_view(live)
  arm = web_ui.arm_view(live)
  decision = web_ui.steering_view(live)
  steering_line = f"PROTO {steer_proto}   |   PEDAL {pedal_str}"
  if connected and not stale and st and "harness_status" in st and not (flags & 2):
    steering_line = "CAN NOT READY" if st.get("harness_status") else "NO HARNESS"
    if st.get("can_init_diag"):
      steering_line += f"  R{st['can_init_rounds_mod256']}"
      if st["can_init_failed"]:
        steering_line += "  FAIL " + " ".join(st["can_init_failed"])
  elif decision:
    delta = decision["offset_deg"]
    offset = "DROP" if delta is None else f"{delta:+.1f}deg"
    guard = "DRIVER_OVERRIDE <2s" if decision["recent_takeover"] else decision["guard"]
    steering_line = f"DELTA {offset}  {decision['limit']}  {guard}"

  # Chart series (bounded tail)
  tail = telem_list[-max(2, int(max_chart_pts)):]
  series = {
    "fsd_deg": [_fnum(r.get("fsd_angle_deg")) for r in tail],
    "out_deg": [_fnum(r.get("out_angle_deg")) for r in tail],
    "meas_deg": [_fnum(r.get("meas_angle_deg")) for r in tail],
    "torque_nm": [_fnum(r.get("driver_torque_nm")) for r in tail],
    "speed_kph": [_fnum(r.get("v_ego_mps")) * 3.6 for r in tail],
    "set_kph": [_fnum(r.get("das_set_speed_kph")) for r in tail],
    "accel_min": [_fnum(r.get("das_accel_min_mps2")) for r in tail],
    "accel_max": [_fnum(r.get("das_accel_max_mps2")) for r in tail],
  }

  # Power display: on Comma 3 Dos, Panda ADC1_IN12 reads SOM GPIO (~28V), so prefer PMIC USB/Batt.
  usb_v = sys_info.get("usb_v")
  batt_v = sys_info.get("batt_v")
  pwr_parts = []
  if usb_v is not None:
    pwr_parts.append(f"USB {usb_v:.2f}V")
  if batt_v is not None:
    pwr_parts.append(f"BATT {batt_v:.2f}V")
  if not pwr_parts and st and st.get("voltage_mv"):
    pwr_parts.append(f"MCU {st['voltage_mv'] / 1000.0:.2f}V")
  power_text = " / ".join(pwr_parts) if pwr_parts else "PWR --"
  if usb_v is not None:
    power_short = f"USB {usb_v:.1f}V"
  elif batt_v is not None:
    power_short = f"BATT {batt_v:.1f}V"
  else:
    power_short = "PWR --"

  disk_gb = sys_info.get("disk_free_gb")
  disk_text = f"{disk_gb:.1f} GB" if isinstance(disk_gb, (int, float)) else "--"
  can_rx_total = sum(int(x or 0) for x in can_rx)
  can_fwd_total = sum(int(x or 0) for x in can_fwd)

  online = state_name not in ("STALE", "DISCONNECTED")
  sample_age = live.get("snapshot_mono_ns", 0) - last.get("mono_ns", 0)
  health = live.get("can_health") or []
  buses = []
  for i in range(3):
    b = health[i] if online and i < len(health) and health[i] else {}
    bus_state = ("离线" if b.get("bus_off") else "被动" if b.get("error_passive") else
                 "告警" if b.get("error_warning") else "—" if not b else "已收帧" if can_rx[i] else "未收帧")
    buses.append((f"CAN {i}", can_rx[i] if online else "—", can_fwd[i] if online else "—",
                  b.get("receive_error_cnt", "—"), b.get("transmit_error_cnt", "—"),
                  b.get("total_tx_lost_cnt", "—"), bus_state))
  reasons = [FAULTS.get(f, (f, ""))[0] for f in faults] if online else []
  return {
    "online": online, "buses": buses, "reasons": reasons,
    "vehicle": online and harness != "NC" and "v_ego_mps" in last and 0 <= sample_age <= 500_000_000,
    "fault_mask": fault_mask if online else 0,
    "advice": FAULTS.get(faults[0], ("", ""))[1] if reasons else "",
    "init_failed": (st or {}).get("can_init_failed", []),
    "coop_text": "未知" if coop["kind"] == "unknown" else "已开启" if coop_enabled else "已关闭",
    "connected": connected,
    "stale": stale,
    "state_name": state_name,
    "state_label": state_name.replace("_", " "),
    "state_fg": state_fg,
    "state_bg": state_bg,
    "mode_badge": "M3 COOP ARMED" if coop_enabled else "M2 PASS-THROUGH",
    "mode_short": "M3 COOP" if coop_enabled else "M2 PASS",
    "mode_color": C_GREEN if coop_enabled else C_BLUE,
    "coop_enabled": coop_enabled,
    "coop_desired": coop["desired"],
    "coop_label": coop["label"],
    "coop_kind": coop["kind"],
    "coop_color": COOP_COLORS[coop["kind"]],
    "arm_label": arm["label"],
    "arm_kind": arm["kind"],
    "arm_enabled": bool(arm["actual"]),
    "arm_desired": arm["desired"],
    "nag_view": nag,
    "nag_kind": nag["kind"],
    "nag_mode": nag.get("mode"),
    "nag_desired": nag.get("desired"),
    "nag_actual": nag.get("actual"),
    "nag_pending": nag["pending"],
    "nag_locked": nag["locked"],
    "fw_ver": fw_ver,
    "hw_name": hw_name,
    "harness": harness,
    "steer_proto": steer_proto,
    "relay_text": "SPLIT" if relay_engaged else "BYPASS",
    "relay_color": C_BLUE if relay_engaged else C_AMBER,
    "faults_text": ", ".join(faults) if faults else "NONE",
    "faults_color": C_RED if faults else C_GREEN,
    "uptime_text": _fmt_uptime((st or {}).get("uptime_s", 0)) if st else "--:--:--",
    "can_rx_total": can_rx_total,
    "can_fwd_total": can_fwd_total,
    "can_rx_text": f"B0:{can_rx[0]}  B1:{can_rx[1]}  B2:{can_rx[2]}",
    "can_fwd_text": f"B0:{can_fwd[0]}  B1:{can_fwd[1]}  B2:{can_fwd[2]}",
    "overflow_text": (
      f"RX:{(st or {}).get('rx_overflow_cnt', 0)} "
      f"TX:{(st or {}).get('tx_overflow_cnt', 0)} "
      f"TM:{(st or {}).get('telem_overflow_cnt', 0)}"
    ) if st else "--",
    "speed_kph": speed_kph,
    "set_speed_kph": set_speed_kph,
    "gear": gear,
    "brake_on": brake_on,
    "pedal_str": pedal_str,
    "blinkers": int(last.get("blinkers") or 0),
    "blindspot": int(last.get("blindspot") or 0),
    "fsd_deg": fsd_deg,
    "out_deg": out_deg,
    "meas_deg": meas_deg,
    "driver_view": live.get("driver_view", {"enabled": False}),
    "steering_line": steering_line,
    "torque_nm": torque_nm,
    "delta_deg": out_deg - fsd_deg,
    "modified_488": modified_488,
    "ctrl_type": ctrl_type,
    "ap_state": ap_state,
    "alc_state": int(last.get("das_alc_state") or 0),
    "hands_on_das": int(last.get("das_hands_on_state") or 0),
    "hands_on_epas": int(last.get("epas_hands_on_level") or 0),
    "eac_status": eac_status,
    "aeb_active": aeb_active,
    "accel_min": accel_min,
    "accel_max": accel_max,
    "series": series,
    "session": str(live.get("session") or "--"),
    "ip": str(sys_info.get("ip") or "offline"),
    "disk_text": disk_text,
    "power_text": power_text,
    "power_short": power_short,
    "clock": str(sys_info.get("clock") or "--:--:--"),
    "video_text": video_text,
    "video_color": video_color,
    "brightness_pct": int(brightness_pct),
  }


def toggle_coop(data_dir, vm, log=print):
  """Cooperative steering switch: persist the opposite of the effective desired mode for monitor_daemon.
  Returns the new desired value, or None when the firmware is an M2a image."""
  if vm["coop_kind"] in ("locked", "unknown"):
    log(f"screen_ui: coop toggle ignored: {vm['coop_label']}")
    return None
  rec = common.read_coop_control(data_dir)
  current = rec["desired_coop"] if rec else vm.get("coop_desired")
  if current is None:
    current = bool(vm.get("coop_enabled"))
  common.write_coop_control(data_dir, not current, "screen_ui")
  log(f"screen_ui: coop desired -> {'COOP' if not current else 'PASS'}")
  return not current


def toggle_arm_policy(data_dir, vm, log=print):
  """Arm-while-AP test switch: persist the opposite of the effective desired policy for monitor_daemon.
  Returns the new desired value, or None when locked (M2a / config error) or unknown."""
  if vm["arm_kind"] in ("locked", "unknown"):
    log(f"screen_ui: arm policy toggle ignored: {vm['arm_label']}")
    return None
  rec = common.read_arm_policy(data_dir)
  current = rec["arm_while_ap_active"] if rec else vm.get("arm_desired")
  if current is None:
    current = bool(vm.get("arm_enabled"))
  common.write_arm_policy(data_dir, not current, "screen_ui")
  log(f"screen_ui: arm_while_ap_active desired -> {not current}")
  return not current


def toggle_nag(data_dir, vm, target_mode, log=print):
  """Reminder mode selection: mutually exclusive. If the effective desired mode already equals target_mode write
  'off', else write target_mode. Ignored when M2a-locked or unknown. Returns the new desired mode or None."""
  if vm["nag_kind"] == "unknown" or vm["nag_locked"]:
    log(f"screen_ui: nag toggle ignored: {vm['nag_kind']}")
    return None
  rec = common.read_nag_control(data_dir)
  current = rec["desired_nag"] if rec else vm.get("nag_mode")
  if current is None:
    current = vm.get("nag_actual") or "off"
  new = "off" if current == target_mode else target_mode
  common.write_nag_control(data_dir, new, "screen_ui")
  log(f"screen_ui: nag desired -> {new}")
  return new


def hit_rect(x, y, rect, pad=0):
  rx, ry, rw, rh = rect
  return (rx - pad) <= x <= (rx + rw + pad) and (ry - pad) <= y <= (ry + rh + pad)


def pixel_shift_offset(now_mono_s, period_s=60.0, radius_px=6):
  """Slow deterministic pixel shift within [-radius_px, +radius_px] for OLED burn-in mitigation."""
  step = int(max(0.0, float(now_mono_s)) // max(1.0, float(period_s)))
  offsets = (
    (0, 0), (3, 0), (6, 2), (4, 5), (0, 6), (-4, 5),
    (-6, 2), (-3, 0), (-6, -2), (-4, -5), (0, -6), (4, -5),
  )
  dx, dy = offsets[step % len(offsets)]
  scale = radius_px / 6.0
  return int(round(dx * scale)), int(round(dy * scale))


# ------------------------------------------------------------------ raylib renderer (Comma 3 OLED)


ACCENT = (164, 204, 255, 255)
PANEL = (23, 30, 36, 255)
LINE = (44, 53, 60, 255)
INK = (10, 16, 19, 255)
FAULTS = {
  "RX_INVALID": ("车辆报文无效", "检查报文校验、计数器和车辆协议。"),
  "RX_TIMEOUT": ("车辆信号超时", "检查线束连接和各路接收帧数是否持续增加。"),
  "SPEED_MISMATCH": ("两路车速不一致", "检查驱动系统和车身稳定系统的车速信号。"),
  "OEM_AP_FAULT": ("原车辅助驾驶异常", "请查看车辆仪表上的辅助驾驶警告。"),
  "EPAS_FAULT": ("转向系统异常", "请查看车辆的转向助力警告。"),
  "LIMITER_VIOLATION": ("转向超出限制", "请停车后核对转向记录和限制参数。"),
  "RELAY_MALFUNCTION": ("继电器异常", "请停车后检查线束、继电器和接线方向。"),
  "INVALID_CONFIG": ("配置无效", "请检查固件版本和配置。"),
  "FWD_TX_FAILURE": ("CAN 转发失败", "停车后检查线束和丢帧记录。累计值不能确定首个故障。"),
}
MODES = {"off": "原车", "kill": "分级", "sl": "渐变", None: "未知"}
PAGES = ("驾驶", "功能", "排错")
NAV = ("drive", "settings", "diagnose")
CONTROLS = ("mode_btn", "driver_btn", "arm_btn", "off_btn", "kill_nag_btn", "sl_nag_btn")
SETTING_ROW_PITCH = 205  # settings page: four rows between the top bar (y 181) and the bottom edge


def compute_layout(width, height):
  return {
    **{key: (64 + i * 300, 32, 276, 118) for i, key in enumerate(NAV)},
    "dim_btn": (width - 614, 32, 298, 118), "sleep_btn": (width - 288, 32, 224, 118),
    "detail": (960, 250, 1136, 570),
    **{key: (1636, 212 + i * SETTING_ROW_PITCH, 360, 120)
       for i, key in enumerate(("mode_btn", "driver_btn", "arm_btn"))},
    "off_btn": (1156, 826, 264, 116), "kill_nag_btn": (1444, 826, 264, 116),
    "sl_nag_btn": (1732, 826, 264, 116), "page_btn": (1640, 222, 416, 114),
  }


def screen_action(page, layout, x, y):
  keys = (("detail",), CONTROLS, ("page_btn",), ("page_btn",))[page]
  return next((k for k in NAV + ("dim_btn", "sleep_btn") + keys if hit_rect(x, y, layout[k])), None)


def status_copy(v):
  state = v["state_name"]
  if state == "STALE":
    return "数据已过期", "正在等待新数据，暂不显示上次车速", C_AMBER
  if state == "DISCONNECTED":
    return "设备未连接", "请检查 C3 与控制器的连接", C_RED
  if v["fault_mask"] or state == "FAULT_BYPASS":
    title = "故障旁路" if state == "FAULT_BYPASS" else "检测到故障"
    return title, "、".join(v["reasons"]) or "请查看故障码", C_RED
  if v["harness"] == "NC":
    return "等待接车", "未检测到车辆线束", C_MUTED
  if v["init_failed"]:
    return "总线未就绪", "初始化失败  " + " / ".join(v["init_failed"]), C_AMBER
  return {
    "BOOT_BYPASS": ("启动旁路", "正在等待车辆信号", C_AMBER),
    "ARMING_WAIT": ("准备中", "正在确认车辆信号", C_AMBER),
    "PASSTHROUGH": ("正常转发", "原车转向指令正在转发", ACCENT),
    "COOP_ACTIVE": ("协同转向中", "请保持对车辆的控制", ACCENT),
    "COOP_RETURNING": ("转向回交中", "正在恢复原车转向指令", C_AMBER),
  }.get(state, ("状态未知", "请检查控制器数据", C_AMBER))


class RaylibDashboard:
  def __init__(self, rl, width, height):
    self.rl = rl
    self.layout = compute_layout(width, height)
    points = sorted(set(range(32, 127)) | {ord(c) for c in Path(__file__).read_text(encoding="utf-8") if ord(c) > 126})
    glyphs = rl.ffi.new("int[]", points)
    self.font = rl.load_font_ex(str(Path(__file__).with_name("Dashboard.ttf")), 90,
                                rl.ffi.addressof(glyphs, 0), len(points))
    rl.set_texture_filter(self.font.texture, 1)
    self.ox = self.oy = 0

  def unload(self):
    self.rl.unload_font(self.font)

  def box(self, rect, color, radius=0.22):
    x, y, w, h = rect
    self.rl.draw_rectangle_rounded(self.rl.Rectangle(x + self.ox, y + self.oy, w, h),
                                   radius, 10, self.rl.Color(*color))

  def line(self, x, y, x2, y2, color=LINE, width=2):
    rl = self.rl
    rl.draw_line_ex(rl.Vector2(x+self.ox, y+self.oy), rl.Vector2(x2+self.ox, y2+self.oy), width, rl.Color(*color))

  def label(self, text, x, cy, size=54, color=C_TEXT, align=0, limit=2000):
    rl = self.rl
    text = str(text)
    w = rl.measure_text_ex(self.font, text, size, 1).x
    if w > limit:
      size = int(size * limit / w)
      w = rl.measure_text_ex(self.font, text, size, 1).x
    pos = rl.Vector2(round(x + self.ox - align*w), round(cy + self.oy - size/2))
    rl.draw_text_ex(self.font, text, pos, size, 1, rl.Color(*color))

  def button(self, key, title, active=False, disabled=False, subtitle=None):
    x, y, w, h = self.layout[key]
    self.box((x, y, w, h), (LINE if disabled else ACCENT) if active else PANEL, 0.44)
    color = C_MUTED if disabled else INK if active else C_TEXT
    self.label(title, x+w/2, y+h/2 - (24 if subtitle else 0), 56, color, .5, w-32)
    if subtitle:
      self.label(subtitle, x+w/2, y+h/2+28, 39, color if active else C_MUTED, .5, w-32)

  def drive(self, v):
    title, detail, color = status_copy(v)
    self.line(890, 298, 890, 894)
    self.label("当前车速", 448, 321, 54, C_MUTED, .5)
    speed = str(round(abs(v["speed_kph"]))) if v["vehicle"] else "—"
    self.label(speed, 448, 566, 396, C_TEXT if v["vehicle"] else C_DIM, .5, 770)
    self.label("km/h", 448, 776, 62, C_MUTED, .5)
    gear = v["gear"] if v["vehicle"] and v["gear"] in ("D","R","P","N") else "—"
    brake = "    紧急制动" if v["aeb_active"] else "    制动中" if v["brake_on"] else ""
    self.label("挡位  " + gear + (brake if v["vehicle"] else ""), 448, 902, 60,
               C_RED if v["vehicle"] and v["aeb_active"] else C_TEXT, .5)
    self.label("系统状态", 1030, 321, 54, C_MUTED)
    self.label(title, 1020, 458, 124, color, limit=1020)
    self.label(detail, 1030, 583, 57, C_TEXT, limit=1010)
    self.label("查看排错  ›" if v["fault_mask"] else "查看详情  ›", 1030, 699, 51, ACCENT)
    self.line(1030, 794, 2050, 794)
    for i, (name, value) in enumerate((("协同转向", v["coop_text"]), ("握持提醒模式", MODES[v["nag_actual"]]))):
      x = 1030+i*525
      self.label(name, x, 864, 46, C_MUTED)
      self.label(value, x, 946, 62)

  def settings(self, v):
    rows = (("协同转向", "COOP / PASS", 405, "开启 COOP 后按条件介入转向，关闭后仅转发（PASS）"),
            ("驾驶员信息", "DRIVER VIEW", 475, "在排错页显示方向盘握持和提醒状态"),
            ("继电器接入", "ARM WHILE AP", 475, "开启后辅助驾驶运行中接入，保持到关闭（测）"),
            ("握持提醒模式", "NAG", 542, "分级和渐变会修改发送给车辆的握持信号"))
    for i, (title, tag, tag_x, desc) in enumerate(rows):
      top = 196 + i * SETTING_ROW_PITCH
      self.label(title, 104, top + 50, 68)
      self.label(tag, tag_x, top + 55, 46, C_MUTED)
      self.label(desc, 104, top + 120, 46, C_MUTED, limit=1240)
      if i:
        self.line(104, top - 10, 2056, top - 10)
    for key, on, kind, desired, lock_label in (
        ("mode_btn", v["coop_enabled"], v["coop_kind"], v["coop_desired"], v["coop_label"]),
        ("driver_btn", v["driver_view"]["enabled"], "on", None, None),
        ("arm_btn", v["arm_enabled"], v["arm_kind"], v["arm_desired"], v["arm_label"])):
      x, y, w, h = self.layout[key]
      unknown = kind == "unknown"
      locked = kind in ("locked", "unknown")
      self.box((x,y,w,h), PANEL, .5)
      self.label("未知" if unknown else "开启" if on else "关闭", x+40, y+h/2, 52, C_MUTED if locked else C_TEXT)
      self.box((x+185,y+(h-80)/2,143,80), C_DIM if locked or not on else ACCENT, 1)
      self.rl.draw_circle(x+self.ox+(288 if on and not unknown else 225), y+self.oy+h//2, 31,
                          self.rl.Color(*(INK if on and not locked else C_TEXT)))
      if kind == "pending":
        self.label("等待开启" if desired else "等待关闭", 1570, y+h/2, 50, C_AMBER, 1)
      elif locked:
        lock_msg = ("数据不可用" if unknown else "需新版本" if lock_label == "FW OLD"
                    else "配置错误" if lock_label == "CFG ERROR" else "配置已锁定")
        self.label(lock_msg, 1570, y+h/2, 50, C_AMBER, 1)
    for key, mode, name in zip(CONTROLS[3:], ("off", "kill", "sl"), ("OFF", "KILL NAG", "SL NAG")):
      self.button(key, MODES[mode], v["nag_actual"] == mode, v["nag_locked"] or v["nag_kind"] == "unknown", name)
    msg = "选择原车 OFF 可关闭修改。"
    if v["nag_pending"]:
      msg = "当前 " + MODES[v["nag_actual"]] + "   等待切换到 " + MODES[v["nag_desired"]]
    elif v["nag_locked"] or v["nag_kind"] == "unknown":
      msg = "配置错误" if v["nag_view"]["lock_label"] == "CFG ERROR" else "提醒模式已锁定" if v["nag_locked"] else "提醒模式未知"
    self.label(msg, 104, 1008, 43, C_AMBER if v["nag_pending"] else C_MUTED)

  def diagnose(self, v, graph):
    title, detail, color = status_copy(v)
    code = f"   0x{v['fault_mask']:03X}" if v["fault_mask"] else ""
    self.label((detail if code else title) + code, 104, 271, 66, color, limit=1450)
    self.button("page_btn", "返回总线" if graph else "查看曲线")
    if graph:
      self.trends(v)
      return
    self.label(v["advice"] or detail, 104, 361, 47, C_TEXT, limit=1920)
    self.box((82,433,1996,393), PANEL, .11)
    cols = (150, 565, 855, 1130, 1405, 1675, 1975)
    for j, name in enumerate(("总线","接收帧","转发帧","接收错误","发送错误","发送丢帧","总线状态")):
      self.label(name, cols[j], 490, 44, C_MUTED, int(j>0))
    for i, row in enumerate(v["buses"]):
      y = 586+i*91
      for j, value in enumerate(row):
        warn = (j in (3,4,5) and value not in (0,"—")) or (j == 6 and value in ("告警","离线","被动"))
        self.label(value, cols[j], y, 49, C_AMBER if warn else C_TEXT, int(j>0), 240)
    relay = "分离" if v["relay_text"] == "SPLIT" else "旁路"
    harness = {"NC":"未连接","FLIPPED":"反向","NORMAL":"正向"}.get(v["harness"],"未知")
    self.label(f"线束  {harness}      继电器指令  {relay}      运行  {v['uptime_text']}" if v["online"] else "控制器数据不可用",
               104, 898, 46, limit=1270)
    self.label(v["fw_ver"].removeprefix("fsd-hybrid-"), 2056, 898, 48, C_MUTED, 1, 510)
    self.label(f"地址  {v['ip']}      剩余空间  {v['disk_text']}      {v['power_short']}",104,987,43,C_MUTED,limit=1310)
    d = v["driver_view"]
    if d["enabled"] and v["online"]:
      req = {0:"无需提醒",1:"已握持",2:"未握持",3:"视觉提醒",4:"声音提醒",5:"声音提醒",6:"减速",7:"已退出",8:"已暂停"}
      self.label("握持等级 " + str(d.get("hands") if d.get("hands") is not None else "—") + "    " +
                 req.get(d.get("request"), "提醒未知"),2056,987,43,C_TEXT,1,580)

  def trends(self, v):
    if not v["vehicle"]:
      self.label("等待车辆数据", 1080, 640, 76, C_MUTED, .5)
      return
    for i, traces in enumerate(((("原车转角","fsd_deg"), ("输出转角","out_deg"), ("实际转角","meas_deg")),
                                (("车速","speed_kph"), ("设定车速","set_kph")))):
      top = 418+i*322
      values = [p for _, key in traces for p in v["series"][key]]
      lo, hi = min(values), max(values)
      for j, (name,key) in enumerate(traces):
        data = v["series"][key]
        color = (ACCENT,C_AMBER,C_PURPLE)[j]
        unit = "°" if i == 0 else " km/h"
        self.label(f"{name}  {data[-1]:.1f}{unit}",110+j*650,top,50,color)
        def point(k):
          return 112+k*1930/max(1,len(data)-1), top+235-(data[k]-lo)*158/max(1,hi-lo)
        for k in range(1,len(data)):
          self.line(*point(k-1),*point(k),color,5)
      self.line(110,top+239,2050,top+239)
    self.label("最近采样    从左到右", 110, 1024, 39, C_MUTED)

  def render_sleeping(self):
    self.rl.begin_drawing()
    self.rl.clear_background(self.rl.Color(0,0,0,255))
    self.rl.end_drawing()

  def render(self, vm, shift_xy=(0,0), tick=0, page=0):
    self.ox, self.oy = shift_xy
    self.rl.begin_drawing()
    self.rl.clear_background(self.rl.Color(*C_BG))
    for i, key in enumerate(NAV):
      self.button(key, PAGES[i], min(page,2) == i)
    if vm["fault_mask"] or vm["state_name"] in ("FAULT_BYPASS","DISCONNECTED","STALE"):
      self.rl.draw_circle(914+self.ox,54+self.oy,15,self.rl.Color(*C_RED))
    if vm["video_text"].startswith("REC"):
      self.label("录像中", 1050, 91, 43, C_MUTED)
    self.label(vm["clock"][:5], 1454, 91, 59, C_TEXT, 1)
    self.button("dim_btn", f"亮度 {vm['brightness_pct']}%")
    self.button("sleep_btn", "息屏")
    self.line(64,181,2096,181)
    if page == 0:
      self.drive(vm)
    elif page == 1:
      self.settings(vm)
    else:
      self.diagnose(vm, page == 3)
    self.rl.end_drawing()


# ------------------------------------------------------------------ main loop


def _poll_tap(rl, prev_touch_down):
  """Poll AGNOS raylib input events and detect a single tap press (x, y) or None.

  AGNOS's _raylib_cffi_comma backend does not call PollInputEvents() inside EndDrawing(), so
  callers must explicitly invoke rl.poll_input_events() each frame before reading touch/mouse state.
  """
  if hasattr(rl, "poll_input_events"):
    rl.poll_input_events()
  left_btn = getattr(getattr(rl, "MouseButton", rl), "MOUSE_BUTTON_LEFT", 0)
  if rl.is_mouse_button_pressed(left_btn):
    p = rl.get_mouse_position()
    return (float(p.x), float(p.y)), True
  cnt = rl.get_touch_point_count()
  if cnt > 0:
    if not prev_touch_down:
      p = rl.get_touch_position(0)
      return (float(p.x), float(p.y)), True
    return None, True
  return None, False


def run_screen_ui(data_dir, drm_sock=DRM_SOCK_PATH, drm_device=DRM_DEVICE_PATH, fps=10, log=print):
  import pyray as rl  # imported lazily so host unit tests run on systems without pyray

  stop = False

  def _on_sig(_sig, _frame):
    nonlocal stop
    stop = True

  signal.signal(signal.SIGTERM, _on_sig)
  signal.signal(signal.SIGINT, _on_sig)

  sock, drm_fd, drm_src = open_drm_fd(drm_sock, drm_device=drm_device, timeout_s=20.0)
  os.environ["DRM_FD"] = str(drm_fd)
  log(f"screen_ui: acquired DRM_FD={drm_fd} from {drm_src}")

  power = ScreenPowerController(data_dir)
  dash = None
  try:
    if hasattr(rl, "set_trace_log_level"):
      warn_lvl = getattr(getattr(rl, "TraceLogLevel", rl), "LOG_WARNING", 4)
      rl.set_trace_log_level(warn_lvl)
    rl.init_window(0, 0, "fsd-hybrid")
    rl.set_target_fps(max(2, int(fps)))
    w, h = rl.get_screen_width(), rl.get_screen_height()
    if w <= 0 or h <= 0:
      w, h = 2160, 1080
    power.apply_awake()
    dash = RaylibDashboard(rl, w, h)
    log(f"screen_ui: initialized {w}x{h} OLED dashboard ({fps} fps)")

    last_live_t = 0.0
    last_sys_t = 0.0
    last_tap_t = 0.0
    prev_touch = False
    live = {}
    sys_info = {}
    tick = 0
    page = 0

    while not stop and not rl.window_should_close():
      now = time.monotonic()
      tap, prev_touch = _poll_tap(rl, prev_touch)
      if tap is not None and (now - last_tap_t) >= 0.28:
        last_tap_t = now
        tx, ty = tap
        if power.sleeping:
          pct = power.wake()
          rl.set_target_fps(max(2, int(fps)))
          log(f"screen_ui: woke OLED ({pct}%) at ({tx:.0f},{ty:.0f})")
        else:
          ox, oy = pixel_shift_offset(now)
          action = screen_action(page, dash.layout, tx-ox, ty-oy)
          if action in NAV:
            page = NAV.index(action)
          elif action == "detail":
            page = 2
          elif action == "page_btn":
            page = 3 if page == 2 else 2
          elif action == "dim_btn":
            try:
              power.cycle_dim()
            except OSError as e:
              log(f"screen_ui: brightness changed but could not be saved: {e}")
          elif action == "sleep_btn":
            power.sleep()
            rl.set_target_fps(4)
          elif action in CONTROLS:
            vm = build_view_model(load_live_snapshot(data_dir), sys_info)
            try:
              if action == "mode_btn":
                toggle_coop(data_dir, vm, log)
              elif action == "driver_btn":
                common.atomic_write_json(Path(data_dir) / common.DRIVER_VIEW_FILE, not common.driver_view_enabled(data_dir))
              elif action == "arm_btn":
                toggle_arm_policy(data_dir, vm, log)
              else:
                target = {"off_btn": "off", "kill_nag_btn": "kill", "sl_nag_btn": "sl"}[action]
                if target != vm["nag_mode"]:
                  toggle_nag(data_dir, vm, target, log)
              last_live_t = 0
            except OSError as e:
              log(f"screen_ui: setting failed: {e}")

      if power.sleeping:
        dash.render_sleeping()
        continue

      if (now - last_live_t) >= 0.25:
        last_live_t = now
        live = load_live_snapshot(data_dir)
      if (now - last_sys_t) >= 2.0:
        last_sys_t = now
        sys_info = read_sys_info(data_dir)

      vm = build_view_model(live, sys_info, brightness_pct=power.brightness_pct)
      dash.render(vm, shift_xy=pixel_shift_offset(now), tick=tick // max(1, int(fps // 2)), page=page)
      if tick == 0:
        # The first DRM modeset can reset the panel backlight.
        power.apply_awake()
      tick += 1
  finally:
    if dash is not None:
      dash.unload()
    try:
      rl.close_window()
    except Exception:
      pass
    try:
      os.close(drm_fd)
    except OSError:
      pass
    if sock is not None:
      try:
        sock.close()
      except OSError:
        pass
    log("screen_ui: exited cleanly")
  return 0


def main(argv=None):
  ap = argparse.ArgumentParser(description="Comma 3 / 3X native OLED dashboard for fsd-hybrid")
  ap.add_argument("--data-dir", default="/data/fsd-hybrid")
  ap.add_argument("--drm-sock", default=DRM_SOCK_PATH)
  ap.add_argument("--drm-device", default=DRM_DEVICE_PATH)
  ap.add_argument("--fps", type=int, default=10)
  args = ap.parse_args(argv)
  return run_screen_ui(args.data_dir, drm_sock=args.drm_sock, drm_device=args.drm_device, fps=args.fps)


if __name__ == "__main__":
  sys.exit(main())
