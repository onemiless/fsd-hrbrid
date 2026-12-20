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
FONT_CANDIDATES_SANS = (
  "/usr/local/venv/lib/python3.12/site-packages/matplotlib/mpl-data/fonts/ttf/DejaVuSans.ttf",
  "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
)
FONT_CANDIDATES_BOLD = (
  "/usr/local/venv/lib/python3.12/site-packages/matplotlib/mpl-data/fonts/ttf/DejaVuSans-Bold.ttf",
  "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
)
FONT_CANDIDATES_MONO = (
  "/usr/local/venv/lib/python3.12/site-packages/matplotlib/mpl-data/fonts/ttf/DejaVuSansMono.ttf",
  "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
)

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

  def __init__(self, backlight_dir=BACKLIGHT_DIR, levels_pct=DIM_LEVELS_PCT):
    self.dir = Path(backlight_dir)
    self.levels_pct = tuple(levels_pct)
    self.level_idx = 0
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
    return self.apply_awake()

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

  return {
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


def compute_layout(width, height):
  """Large touch button rectangles for 6-inch 400 PPI Comma 3 OLED (2160x1080)."""
  pad = 32
  btn_y = 26
  btn_h = 100
  gap = 18
  sleep_w = 200
  dim_w = 260
  page_w = 260
  sleep_x = width - pad - sleep_w
  dim_x = sleep_x - gap - dim_w
  page_x = dim_x - gap - page_w
  return {
    "mode_btn": (514, btn_y, 280, btn_h),  # header MODE pill, between the STATE pill and the HW text
    "driver_btn": (width - 484, 164, 296, 54),
    # Card 3 (SYSTEM) footer: mutually exclusive nag switches (x3 = 20+600+20+816+20 = 1476)
    "kill_nag_btn": (width - 660, 374, 300, 54),
    "sl_nag_btn": (width - 344, 374, 300, 54),
    "page_btn": (page_x, btn_y, page_w, btn_h),
    "dim_btn": (dim_x, btn_y, dim_w, btn_h),
    "sleep_btn": (sleep_x, btn_y, sleep_w, btn_h),
  }


def toggle_coop(data_dir, vm, log=print):
  """MODE tap: persist the opposite of the effective desired mode for monitor_daemon (applied when parked).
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


def toggle_nag(data_dir, vm, target_mode, log=print):
  """Card 3 nag tap: mutually exclusive. If the effective desired mode already equals target_mode write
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


def nag_button_state(vm, short, mode):
  """Compute (label, color) for one Card 3 nag switch, keeping actual firmware state visible while pending."""
  nag = vm["nag_view"]
  if vm["nag_kind"] == "unknown":
    return f"{short} --", C_DIM
  if vm["nag_locked"]:
    return nag.get("lock_label") or "M2A LOCK", C_DIM
  if nag["pending"] and nag["desired"] == mode:
    return f"->{short}(P)", C_AMBER
  if nag["pending"] and nag["actual"] == mode and nag["desired"] == "off":
    return f"{short}->OFF(P)", C_AMBER
  if nag["actual"] == mode:
    return f"{short} ON", C_GREEN
  return f"{short} OFF", C_BLUE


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


class RaylibDashboard:
  """Hardware-accelerated 2160x1080 automotive HUD for 6-inch 400 PPI Comma 3 OLED."""

  def __init__(self, rl, width, height):
    self.rl = rl
    self.w = width
    self.h = height
    self.layout = compute_layout(width, height)
    # High-DPI glyph atlases so large HUD numbers stay razor-sharp at 400 PPI
    self.font_sans = self._load_font(FONT_CANDIDATES_SANS, 72)
    self.font_bold = self._load_font(FONT_CANDIDATES_BOLD, 128)
    self.font_mono = self._load_font(FONT_CANDIDATES_MONO, 72)
    self._owned_fonts = [f for f in (self.font_sans, self.font_bold, self.font_mono) if f is not None]

  def _load_font(self, candidates, size):
    rl = self.rl
    for p in candidates:
      if os.path.isfile(p):
        try:
          f = rl.load_font_ex(p, size, None, 0)
          bilinear = getattr(getattr(rl, "TextureFilter", rl), "TEXTURE_FILTER_BILINEAR", 1)
          rl.set_texture_filter(f.texture, bilinear)
          return f
        except Exception:
          pass
    return None

  def unload(self):
    for f in self._owned_fonts:
      try:
        self.rl.unload_font(f)
      except Exception:
        pass
    self._owned_fonts.clear()

  def _col(self, rgba):
    return self.rl.Color(rgba[0], rgba[1], rgba[2], rgba[3])

  def _text(self, text, x, y, size, color, font=None, spacing=1.0):
    rl = self.rl
    col = self._col(color)
    if font is not None:
      rl.draw_text_ex(font, text, rl.Vector2(float(x), float(y)), float(size), float(spacing), col)
    else:
      rl.draw_text(text, int(x), int(y), int(size), col)

  def _card(self, x, y, w, h, fill=C_CARD, border=C_BORDER, radius=0.06):
    rl = self.rl
    rect = rl.Rectangle(float(x), float(y), float(w), float(h))
    rl.draw_rectangle_rounded(rect, radius, 8, self._col(fill))
    rl.draw_rectangle_rounded_lines_ex(rect, radius, 8, 2.0, self._col(border))

  def _pill(self, text, x, y, w, h, fg, bg, size=28):
    rl = self.rl
    rect = rl.Rectangle(float(x), float(y), float(w), float(h))
    rl.draw_rectangle_rounded(rect, 0.35, 8, self._col(bg))
    rl.draw_rectangle_rounded_lines_ex(rect, 0.35, 8, 2.0, self._col(fg))
    if self.font_bold is not None:
      m = rl.measure_text_ex(self.font_bold, text, float(size), 1.0)
      tx = x + (w - m.x) * 0.5
      ty = y + (h - m.y) * 0.5
    else:
      tx = x + 18
      ty = y + (h - size) * 0.5
    self._text(text, tx, ty, size, fg, self.font_bold)

  def _measure(self, text, size, font):
    if font is not None:
      return self.rl.measure_text_ex(font, text, float(size), 1.0).x
    return len(text) * size * 0.6

  def _text_centered(self, text, cx, y, size, color, font=None):
    tw = self._measure(text, size, font)
    self._text(text, cx - tw * 0.5, y, size, color, font)

  def _draw_series_chart(self, x, y, w, h, title, traces, min_span, compact=False):
    rl = self.rl
    self._card(x, y, w, h, radius=0.04)
    title_sz = 36 if compact else 38
    leg_sz = 28 if compact else 34
    leg_gap = 42 if compact else 62
    dot_r = 8.0 if compact else 9.0
    self._text(title, x + 26, y + 20, title_sz, C_TEXT, self.font_bold)

    # Legend right-aligned on the header row so the full chart height goes to the curves
    lx = x + w - 26
    ly = y + (24 if compact else 22)
    for item in reversed(traces):
      name, vals, color = item[0], item[1], item[2]
      cur = item[3] if len(item) > 3 else (vals[-1] if vals else 0.0)
      lbl = f"{name} {cur:+.1f}" if not compact else f"{name}{cur:+.1f}"
      tw = self._measure(lbl, leg_sz, self.font_mono)
      lx -= tw + leg_gap
      rl.draw_circle(int(lx + dot_r + 2), int(ly + leg_sz * 0.52), dot_r, self._col(color))
      self._text(lbl, lx + dot_r * 2 + 8, ly, leg_sz, color, self.font_mono)

    y_lbl_sz = 28 if compact else 32
    px, py = x + (112 if compact else 128), y + 78
    pw, ph = w - (136 if compact else 160), h - 106

    all_vals = [v for item in traces for v in item[1]]
    if all_vals:
      lo, hi = min(all_vals), max(all_vals)
    else:
      lo, hi = -min_span * 0.5, min_span * 0.5
    if hi - lo < min_span:
      mid = (lo + hi) * 0.5
      lo, hi = mid - min_span * 0.5, mid + min_span * 0.5
    pad_v = (hi - lo) * 0.1
    lo -= pad_v
    hi += pad_v
    span = max(1e-6, hi - lo)

    # Horizontal grid + large Y-axis labels
    for i in range(5):
      gy = py + ph * (i / 4.0)
      val = hi - span * (i / 4.0)
      rl.draw_line_ex(rl.Vector2(float(px), gy), rl.Vector2(float(px + pw), gy), 1.5, self._col(C_GRID))
      self._text(f"{val:5.1f}", x + 14, gy - y_lbl_sz * 0.52, y_lbl_sz, C_MUTED, self.font_mono)

    if lo < 0.0 < hi:
      zy = py + ph * (hi / span)
      rl.draw_line_ex(rl.Vector2(float(px), zy), rl.Vector2(float(px + pw), zy), 2.5, self._col(C_BORDER))

    # Thick polylines (stride to <= 120/160 points for crispness & low CPU)
    max_pts = 110 if compact else 160
    line_w = 4.5 if compact else 5.0
    for item in traces:
      vals, color = item[1], item[2]
      n = len(vals)
      if n < 2:
        continue
      stride = max(1, n // max_pts)
      pts = vals[::stride]
      if pts[-1] != vals[-1]:
        pts = list(pts) + [vals[-1]]
      m = len(pts)
      col = self._col(color)
      step_x = pw / float(m - 1)
      prev_x = float(px)
      prev_y = float(py + ph * ((hi - pts[0]) / span))
      for idx in range(1, m):
        nx = float(px + idx * step_x)
        ny = float(py + ph * ((hi - pts[idx]) / span))
        rl.draw_line_ex(rl.Vector2(prev_x, prev_y), rl.Vector2(nx, ny), line_w, col)
        prev_x, prev_y = nx, ny

  def render_sleeping(self):
    rl = self.rl
    rl.begin_drawing()
    rl.clear_background(self._col((0, 0, 0, 255)))
    rl.end_drawing()

  def render(self, vm, shift_xy=(0, 0), tick=0, page=0):
    rl = self.rl
    ox, oy = shift_xy
    w = self.w

    rl.begin_drawing()
    rl.clear_background(self._col(C_BG))

    # ---- Top Header Bar (y=16..136, h=120)
    self._card(20 + ox, 16 + oy, w - 40, 120, fill=C_CARD_ALT, radius=0.14)
    self._pill(vm["state_label"], 36 + ox, 26 + oy, 460, 100, vm["state_fg"], vm["state_bg"], size=46)
    mx, my, mw, mh = self.layout["mode_btn"]
    self._pill(vm["coop_label"], mx + ox, my + oy, mw, mh, vm["coop_color"], C_CARD, size=40)
    self._text(f"{vm['hw_name']}  |  {vm['relay_text']}", 820 + ox, 54 + oy, 40, vm["relay_color"], self.font_bold)

    px, py, pw, ph = self.layout["page_btn"]
    dx, dy, dw, dh = self.layout["dim_btn"]
    sx, sy, sw, sh = self.layout["sleep_btn"]
    page_lbl = ("BOTH", "STEER", "SPEED")[page % 3]
    self._pill(page_lbl, px + ox, py + oy, pw, ph, C_BLUE, C_CARD, size=38)
    self._pill(f"DIM {vm['brightness_pct']}%", dx + ox, dy + oy, dw, dh, C_TEXT, C_CARD, size=38)
    self._pill("SLEEP", sx + ox, sy + oy, sw, sh, C_AMBER, C_CARD, size=38)

    # ---- Row 1: 3 Big-Font KPI Cards (y=154..438, h=284)
    ry, rh = 154 + oy, 284
    gap = 20

    # Card 1: SPEED (w=600)
    x1, w1 = 20 + ox, 600
    self._card(x1, ry, w1, rh, radius=0.06)
    self._text("SPEED", x1 + 28, ry + 18, 34, C_MUTED, self.font_bold)
    spd_str = f"{vm['speed_kph']:.0f}" if vm["speed_kph"] >= 10.0 else f"{vm['speed_kph']:.1f}"
    self._text(spd_str, x1 + 28, ry + 58, 128, C_TEXT, self.font_bold)
    self._text(f"SET {vm['set_speed_kph']:.0f}", x1 + 332, ry + 72, 38, C_PURPLE, self.font_mono)
    self._text("km/h", x1 + 332, ry + 128, 42, C_MUTED, self.font_sans)
    self._pill(f"GEAR {vm['gear']}", x1 + 26, ry + 202, 250, 64, C_BLUE, C_CARD_ALT, size=36)
    if vm["brake_on"]:
      self._pill("BRAKE ON", x1 + 292, ry + 202, 282, 64, C_RED, C_DARK_RED, size=36)
    else:
      self._pill("BRAKE OK", x1 + 292, ry + 202, 282, 64, C_GREEN, C_DARK_GREEN, size=36)

    # Card 2: STEERING 0x488 (w=816)
    x2, w2 = x1 + w1 + gap, 816
    self._card(x2, ry, w2, rh, radius=0.06)
    self._text("STEERING 0x488 (deg / Nm)", x2 + 28, ry + 18, 34, C_MUTED, self.font_bold)
    if vm["modified_488"]:
      self._pill("MOD", x2 + w2 - 148, ry + 14, 122, 48, C_GREEN, C_DARK_GREEN, size=30)

    self._text("FSD", x2 + 28, ry + 84, 34, C_MUTED, self.font_bold)
    self._text(f"{vm['fsd_deg']:+6.1f}", x2 + 122, ry + 66, 66, C_BLUE, self.font_mono)
    self._text("OUT", x2 + 422, ry + 84, 34, C_MUTED, self.font_bold)
    self._text(f"{vm['out_deg']:+6.1f}", x2 + 520, ry + 66, 66, C_GREEN, self.font_mono)

    trq_col = C_AMBER if abs(vm["torque_nm"]) >= 0.4 else C_TEXT
    self._text("TRQ", x2 + 28, ry + 168, 34, C_MUTED, self.font_bold)
    self._text(f"{vm['torque_nm']:+5.2f}", x2 + 122, ry + 150, 66, trq_col, self.font_mono)
    self._text("MEAS", x2 + 422, ry + 168, 32, C_MUTED, self.font_bold)
    self._text(f"{vm['meas_deg']:+6.1f}", x2 + 536, ry + 154, 60, C_TEXT, self.font_mono)

    self._text(vm["steering_line"], x2 + 28, ry + 234, 24, C_MUTED, self.font_mono)

    # Card 3: SYSTEM (w=664)
    x3 = x2 + w2 + gap
    w3 = (w - 20 + ox) - x3
    self._card(x3, ry, w3, rh, radius=0.06)
    self._text("SYSTEM", x3 + 28, ry + 18, 34, C_MUTED, self.font_bold)
    driver = vm["driver_view"]
    bx, by, bw, bh = self.layout["driver_btn"]
    self._pill("VIEW ON" if driver["enabled"] else "VIEW OFF", bx + ox, by + oy, bw, bh,
               C_BLUE if driver["enabled"] else C_MUTED, C_CARD_ALT, size=32)
    if vm["aeb_active"]:
      self._pill("AEB!", x3 + w3 - 150, ry + 14, 124, 48, C_RED, C_DARK_RED, size=32)

    ap_short = vm["ap_state"].replace("ACTIVE_", "")
    ap_col = C_GREEN if "ACTIVE" in vm["ap_state"] else C_TEXT
    self._text("AP", x3 + 28, ry + 68, 32, C_MUTED, self.font_bold)
    self._text(ap_short[:13], x3 + 210, ry + 62, 40, ap_col, self.font_mono)

    self._text("FAULT", x3 + 28, ry + 118, 32, C_MUTED, self.font_bold)
    self._text(vm["faults_text"][:13], x3 + 210, ry + 112, 40, vm["faults_color"], self.font_mono)

    self._text("CAN RX", x3 + 28, ry + 168, 32, C_MUTED, self.font_bold)
    self._text(f"{vm['can_rx_total']}  ({vm['harness']})", x3 + 210, ry + 162, 40, C_TEXT, self.font_mono)

    # Card 3 footer: mutually exclusive Tesla nag switches
    kx, kyy, kw, kh = self.layout["kill_nag_btn"]
    sxx, syy, sw2, sh2 = self.layout["sl_nag_btn"]
    k_lbl, k_col = nag_button_state(vm, "KILL", "kill")
    s_lbl, s_col = nag_button_state(vm, "SL", "sl")
    self._pill(k_lbl, kx + ox, kyy + oy, kw, kh, k_col, C_CARD_ALT, size=30)
    self._pill(s_lbl, sxx + ox, syy + oy, sw2, sh2, s_col, C_CARD_ALT, size=30)

    # ---- Row 2: Dual Side-by-Side (default) or Full-Width Live Curve Charts (y=456..966, h=510)
    s = vm["series"]
    steer_traces = [
      ("FSD", s["fsd_deg"], C_BLUE, vm["fsd_deg"]),
      ("OUT", s["out_deg"], C_GREEN, vm["out_deg"]),
      ("MEAS", s["meas_deg"], C_MUTED, vm["meas_deg"]),
      ("TRQ", [v * 10.0 for v in s["torque_nm"]], C_AMBER, vm["torque_nm"]),
    ]
    speed_traces = [
      ("SPD", s["speed_kph"], C_BLUE, vm["speed_kph"]),
      ("SET", s["set_kph"], C_PURPLE, vm["set_speed_kph"]),
      ("A+", [v * 10.0 for v in s["accel_max"]], C_GREEN, vm["accel_max"]),
      ("A-", [v * 10.0 for v in s["accel_min"]], C_RED, vm["accel_min"]),
    ]
    mode = page % 3
    if mode == 0:
      cw = (w - 40 - gap) // 2
      self._draw_series_chart(20 + ox, 456 + oy, cw, 510, "STEER", steer_traces, min_span=10.0, compact=True)
      self._draw_series_chart(20 + cw + gap + ox, 456 + oy, w - 40 - cw - gap, 510,
                              "SPEED", speed_traces, min_span=20.0, compact=True)
    elif mode == 1:
      self._draw_series_chart(20 + ox, 456 + oy, w - 40, 510,
                              "STEERING ANGLE & TORQUE (24s)", steer_traces, min_span=10.0, compact=False)
    else:
      self._draw_series_chart(20 + ox, 456 + oy, w - 40, 510,
                              "LONGITUDINAL SPEED & ACCEL (24s)", speed_traces, min_span=20.0, compact=False)

    # ---- Bottom Status Bar (y=982..1066, h=84)
    by = 982 + oy
    self._card(20 + ox, by, w - 40, 84, fill=C_CARD_ALT, radius=0.18)
    hb_col = C_GREEN if (vm["connected"] and not vm["stale"] and (tick % 2 == 0)) else (
      C_DARK_GREEN if (vm["connected"] and not vm["stale"]) else C_RED
    )
    rl.draw_circle(int(58 + ox), int(by + 42), 13.0, self._col(hb_col))
    left_txt = f"IP {vm['ip']}  |  Web :8088  |  {vm['power_short']}  |  Disk {vm['disk_text']}"

    right_txt = f"UP {vm['uptime_text']}  |  {vm['video_text'][:16]}  |  {vm['clock']}"
    size = 34
    if driver["enabled"]:
      hands = driver["hands"] if driver["hands"] is not None else "--"
      req = driver["request"] if driver["request"] is not None else "--"
      seen = driver["bus1_3fd_recent"]
      rx = "--" if seen is None else "RX" if seen else "STALE"
      exit_event = driver["last_exit"]
      reason = f"{exit_event['reason']} {exit_event['age_s']}s ago" if exit_event else "--"
      left_txt = f"HANDS {hands}   DAS {req} {driver['request_name']}   DMS UNKNOWN   3FD {rx}"
      right_txt = f"LAST COOP EXIT   {reason}"
      size = 30
    self._text(left_txt, 92 + ox, by + 24, size, C_TEXT, self.font_mono)
    rw = self._measure(right_txt, size, self.font_mono)
    self._text(right_txt, (w - 46 - rw) + ox, by + 24, size, C_MUTED, self.font_mono)

    rl.end_drawing()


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

  power = ScreenPowerController()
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
        elif hit_rect(tx, ty, dash.layout["mode_btn"], pad=8):
          try:
            toggle_coop(data_dir, build_view_model(live, sys_info), log)
          except OSError as e:
            log(f"screen_ui: coop toggle failed: {e}")
        elif hit_rect(tx, ty, dash.layout["driver_btn"]):
          try:
            common.atomic_write_json(Path(data_dir) / common.DRIVER_VIEW_FILE, not common.driver_view_enabled(data_dir))
          except OSError as e:
            log(f"screen_ui: driver view preference failed: {e}")
        elif hit_rect(tx, ty, dash.layout["kill_nag_btn"], pad=6):
          try:
            toggle_nag(data_dir, build_view_model(live, sys_info), "kill", log)
          except OSError as e:
            log(f"screen_ui: nag toggle failed: {e}")
        elif hit_rect(tx, ty, dash.layout["sl_nag_btn"], pad=6):
          try:
            toggle_nag(data_dir, build_view_model(live, sys_info), "sl", log)
          except OSError as e:
            log(f"screen_ui: nag toggle failed: {e}")
        elif hit_rect(tx, ty, dash.layout["page_btn"], pad=16):
          page = (page + 1) % 3
          mode_name = ("BOTH", "STEER", "SPEED")[page]
          log(f"screen_ui: chart -> {mode_name} at ({tx:.0f},{ty:.0f})")
        elif hit_rect(tx, ty, dash.layout["dim_btn"], pad=16):
          pct = power.cycle_dim()
          log(f"screen_ui: brightness -> {pct}% at ({tx:.0f},{ty:.0f})")
        elif hit_rect(tx, ty, dash.layout["sleep_btn"], pad=16):
          power.sleep()
          rl.set_target_fps(4)
          log(f"screen_ui: OLED sleep (tap to wake) at ({tx:.0f},{ty:.0f})")
        else:
          log(f"screen_ui: tap ({tx:.0f},{ty:.0f})")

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
