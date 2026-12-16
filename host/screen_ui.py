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
import struct
import sys
import time
from pathlib import Path

from host import common, protocol, web_ui

DRM_SOCK_PATH = "/tmp/drmfd.sock"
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

  disk_gb = sys_info.get("disk_free_gb")
  disk_text = f"{disk_gb:.1f} GB" if isinstance(disk_gb, (int, float)) else "--"

  return {
    "connected": connected,
    "stale": stale,
    "state_name": state_name,
    "state_fg": state_fg,
    "state_bg": state_bg,
    "mode_badge": "M3 COOP ARMED" if coop_enabled else "M2 PASS-THROUGH",
    "mode_color": C_GREEN if coop_enabled else C_BLUE,
    "fw_ver": fw_ver,
    "hw_name": hw_name,
    "harness": harness,
    "steer_proto": steer_proto,
    "relay_text": "SPLIT" if relay_engaged else "BYPASS",
    "relay_color": C_BLUE if relay_engaged else C_AMBER,
    "faults_text": ", ".join(faults) if faults else "NONE",
    "faults_color": C_RED if faults else C_GREEN,
    "uptime_text": _fmt_uptime((st or {}).get("uptime_s", 0)) if st else "--:--:--",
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
    "clock": str(sys_info.get("clock") or "--:--:--"),
    "video_text": video_text,
    "video_color": video_color,
    "brightness_pct": int(brightness_pct),
  }


def compute_layout(width, height):
  """Button rectangles in screen pixel coordinates (2160x1080 default)."""
  pad = 24
  btn_h = 66
  btn_y = 22
  sleep_w = 180
  dim_w = 190
  sleep_x = width - pad - sleep_w
  dim_x = sleep_x - 16 - dim_w
  return {
    "dim_btn": (dim_x, btn_y, dim_w, btn_h),
    "sleep_btn": (sleep_x, btn_y, sleep_w, btn_h),
  }


def hit_rect(x, y, rect):
  rx, ry, rw, rh = rect
  return rx <= x <= (rx + rw) and ry <= y <= (ry + rh)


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
  """Hardware-accelerated 2160x1080 landscape OLED renderer using AGNOS pyray."""

  def __init__(self, rl, width, height):
    self.rl = rl
    self.w = width
    self.h = height
    self.layout = compute_layout(width, height)
    self.font_sans = self._load_font(FONT_CANDIDATES_SANS, 48)
    self.font_bold = self._load_font(FONT_CANDIDATES_BOLD, 64)
    self.font_mono = self._load_font(FONT_CANDIDATES_MONO, 44)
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

  def _draw_series_chart(self, x, y, w, h, title, traces, min_span, unit):
    rl = self.rl
    self._card(x, y, w, h)
    self._text(title, x + 24, y + 18, 28, C_TEXT, self.font_bold)

    # Legend (top-right inside card)
    lx = x + w - 24
    for name, vals, color in reversed(traces):
      cur = vals[-1] if vals else 0.0
      lbl = f"{name} {cur:+.1f}" if unit == "deg" or unit == "Nm" else f"{name} {cur:.1f}"
      tw = rl.measure_text_ex(self.font_mono, lbl, 22.0, 1.0).x if self.font_mono else len(lbl) * 13
      lx -= tw + 26
      rl.draw_circle(int(lx + 7), int(y + 32), 6.0, self._col(color))
      self._text(lbl, lx + 20, y + 20, 22, color, self.font_mono)

    px, py = x + 76, y + 66
    pw, ph = w - 102, h - 94

    all_vals = [v for _, vals, _ in traces for v in vals]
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

    # Horizontal grid + y labels
    for i in range(5):
      gy = py + ph * (i / 4.0)
      val = hi - span * (i / 4.0)
      rl.draw_line_ex(rl.Vector2(float(px), gy), rl.Vector2(float(px + pw), gy), 1.0, self._col(C_GRID))
      self._text(f"{val:5.1f}", x + 10, gy - 11, 20, C_DIM, self.font_mono)

    # Zero line if within range
    if lo < 0.0 < hi:
      zy = py + ph * (hi / span)
      rl.draw_line_ex(rl.Vector2(float(px), zy), rl.Vector2(float(px + pw), zy), 1.5, self._col(C_BORDER))

    # Polylines
    for _, vals, color in traces:
      n = len(vals)
      if n < 2:
        continue
      col = self._col(color)
      step_x = pw / float(n - 1)
      prev_x = float(px)
      prev_y = float(py + ph * ((hi - vals[0]) / span))
      for idx in range(1, n):
        nx = float(px + idx * step_x)
        ny = float(py + ph * ((hi - vals[idx]) / span))
        rl.draw_line_ex(rl.Vector2(prev_x, prev_y), rl.Vector2(nx, ny), 3.0, col)
        prev_x, prev_y = nx, ny

  def render_sleeping(self):
    rl = self.rl
    rl.begin_drawing()
    rl.clear_background(self._col((0, 0, 0, 255)))
    rl.end_drawing()

  def render(self, vm, shift_xy=(0, 0), tick=0):
    rl = self.rl
    ox, oy = shift_xy
    w, h = self.w, self.h

    rl.begin_drawing()
    rl.clear_background(self._col(C_BG))

    # ---- Top Header Bar (y=10..112)
    self._card(16 + ox, 10 + oy, w - 32, 96, fill=C_CARD_ALT, radius=0.14)
    self._pill(vm["state_name"], 32 + ox, 24 + oy, 330, 68, vm["state_fg"], vm["state_bg"], size=32)
    self._pill(vm["mode_badge"], 380 + ox, 24 + oy, 310, 68, vm["mode_color"], C_CARD, size=26)

    meta = f"FW {vm['fw_ver']} | {vm['hw_name']} | HARNESS {vm['harness']} | PROTO {vm['steer_proto']}"
    self._text(meta, 714 + ox, 45 + oy, 24, C_TEXT, self.font_mono)

    # Touch buttons (unshifted hit targets, visually shifted slightly with layout)
    dx, dy, dw, dh = self.layout["dim_btn"]
    sx, sy, sw, sh = self.layout["sleep_btn"]
    self._pill(f"DIM {vm['brightness_pct']}%", dx + ox, dy + oy, dw, dh, C_TEXT, C_CARD, size=24)
    self._pill("SLEEP", sx + ox, sy + oy, sw, sh, C_AMBER, C_CARD, size=24)

    # ---- Row 1: 4 Telemetry Cards (y=122..386, h=264)
    gap = 18
    cw = (w - 32 - gap * 3) // 4
    cy, ch = 122 + oy, 264

    # Card 1: VEHICLE
    c1x = 16 + ox
    self._card(c1x, cy, cw, ch)
    self._text("VEHICLE", c1x + 22, cy + 16, 22, C_MUTED, self.font_bold)
    self._text(f"{vm['speed_kph']:5.1f}", c1x + 20, cy + 52, 76, C_TEXT, self.font_bold)
    self._text("km/h", c1x + 260, cy + 96, 28, C_MUTED, self.font_sans)
    self._text(f"GEAR: {vm['gear']}", c1x + 22, cy + 150, 28, C_BLUE, self.font_mono)
    brk_col = C_RED if vm["brake_on"] else C_GREEN
    self._text(f"BRAKE: {'ON' if vm['brake_on'] else 'OFF'}", c1x + 230, cy + 150, 28, brk_col, self.font_mono)
    self._text(f"ACCEL PEDAL: {vm['pedal_str']}   SET: {vm['set_speed_kph']:.0f} kph",
               c1x + 22, cy + 196, 24, C_MUTED, self.font_mono)
    self._text(f"BLINK: {vm['blinkers']}   BLINDSPOT: {vm['blindspot']}",
               c1x + 22, cy + 228, 22, C_DIM, self.font_mono)

    # Card 2: LATERAL (0x488)
    c2x = c1x + cw + gap
    self._card(c2x, cy, cw, ch)
    self._text("LATERAL (0x488)", c2x + 22, cy + 16, 22, C_MUTED, self.font_bold)
    if vm["modified_488"]:
      self._pill("MOD", c2x + cw - 110, cy + 12, 90, 34, C_GREEN, C_DARK_GREEN, size=20)
    self._text(f"FSD : {vm['fsd_deg']:+7.2f} deg", c2x + 22, cy + 58, 30, C_BLUE, self.font_mono)
    self._text(f"OUT : {vm['out_deg']:+7.2f} deg", c2x + 22, cy + 100, 30, C_GREEN, self.font_mono)
    self._text(f"MEAS: {vm['meas_deg']:+7.2f} deg", c2x + 22, cy + 142, 28, C_TEXT, self.font_mono)
    trq_col = C_AMBER if abs(vm["torque_nm"]) >= 0.4 else C_TEXT
    self._text(f"TORQ: {vm['torque_nm']:+6.2f} Nm   d={vm['delta_deg']:+.2f}",
               c2x + 22, cy + 188, 26, trq_col, self.font_mono)
    self._text(f"CTRL: {vm['ctrl_type']}", c2x + 22, cy + 226, 22, C_MUTED, self.font_mono)

    # Card 3: TESLA FSD / ADAS
    c3x = c2x + cw + gap
    self._card(c3x, cy, cw, ch)
    self._text("TESLA FSD / ADAS", c3x + 22, cy + 16, 22, C_MUTED, self.font_bold)
    if vm["aeb_active"]:
      self._pill("AEB!", c3x + cw - 110, cy + 12, 90, 34, C_RED, C_DARK_RED, size=20)
    ap_col = C_GREEN if "ACTIVE" in vm["ap_state"] else C_TEXT
    self._text(f"AP  : {vm['ap_state']}", c3x + 22, cy + 60, 26, ap_col, self.font_mono)
    self._text(f"EAC : {vm['eac_status']}", c3x + 22, cy + 104, 26, C_TEXT, self.font_mono)
    self._text(f"HANDS DAS:{vm['hands_on_das']} EPAS:{vm['hands_on_epas']} ALC:{vm['alc_state']}",
               c3x + 22, cy + 152, 22, C_MUTED, self.font_mono)
    self._text(f"ACCEL: {vm['accel_min']:+.2f} .. {vm['accel_max']:+.2f} m/s2",
               c3x + 22, cy + 194, 23, C_MUTED, self.font_mono)
    self._text(f"AEB : {'ACTIVE' if vm['aeb_active'] else 'CLEAR'}",
               c3x + 22, cy + 228, 22, C_RED if vm["aeb_active"] else C_DIM, self.font_mono)

    # Card 4: PANDA HEALTH
    c4x = c3x + cw + gap
    self._card(c4x, cy, cw, ch)
    self._text("PANDA HEALTH", c4x + 22, cy + 16, 22, C_MUTED, self.font_bold)
    self._text(f"RELAY : {vm['relay_text']}", c4x + 22, cy + 56, 28, vm["relay_color"], self.font_mono)
    self._text(f"FAULT : {vm['faults_text'][:22]}", c4x + 22, cy + 96, 26, vm["faults_color"], self.font_mono)
    self._text(f"RX  {vm['can_rx_text']}", c4x + 22, cy + 140, 22, C_TEXT, self.font_mono)
    self._text(f"FWD {vm['can_fwd_text']}", c4x + 22, cy + 170, 22, C_MUTED, self.font_mono)
    self._text(f"OVF {vm['overflow_text']}", c4x + 22, cy + 202, 22, C_DIM, self.font_mono)
    self._text(f"UPTIME: {vm['uptime_text']}", c4x + 22, cy + 230, 22, C_MUTED, self.font_mono)

    # ---- Row 2: Two Live Multi-Channel Strip Charts (y=404..968, h=564)
    chart_y, chart_h = 404 + oy, 564
    chart_w = (w - 32 - gap) // 2
    s = vm["series"]
    self._draw_series_chart(
      16 + ox, chart_y, chart_w, chart_h,
      "STEERING & TORQUE (LAST 24s)",
      [
        ("FSD", s["fsd_deg"], C_BLUE),
        ("OUT", s["out_deg"], C_GREEN),
        ("MEAS", s["meas_deg"], C_MUTED),
        ("TRQ*10", [v * 10.0 for v in s["torque_nm"]], C_AMBER),
      ],
      min_span=10.0,
      unit="deg",
    )
    self._draw_series_chart(
      16 + chart_w + gap + ox, chart_y, chart_w, chart_h,
      "LONGITUDINAL SPEED & ACCEL (LAST 24s)",
      [
        ("SPD", s["speed_kph"], C_BLUE),
        ("SET", s["set_kph"], C_PURPLE),
        ("A+*10", [v * 10.0 for v in s["accel_max"]], C_GREEN),
        ("A-*10", [v * 10.0 for v in s["accel_min"]], C_RED),
      ],
      min_span=20.0,
      unit="kph",
    )

    # ---- Bottom Status Bar (y=986..1068, h=82)
    by = 986 + oy
    self._card(16 + ox, by, w - 32, 82, fill=C_CARD_ALT, radius=0.18)
    hb_col = C_GREEN if (vm["connected"] and not vm["stale"] and (tick % 2 == 0)) else (
      C_DARK_GREEN if (vm["connected"] and not vm["stale"]) else C_RED
    )
    rl.draw_circle(int(46 + ox), int(by + 41), 10.0, self._col(hb_col))
    footer_left = f"IP {vm['ip']}  |  Web :8088  |  Sess {vm['session']}  |  Disk {vm['disk_text']} free"
    self._text(footer_left, 72 + ox, by + 28, 22, C_TEXT, self.font_mono)

    self._text(f"VIDEO: {vm['video_text']}", 1120 + ox, by + 28, 22, vm["video_color"], self.font_mono)
    right_txt = f"{vm['power_text']}   {vm['clock']}"
    rw = rl.measure_text_ex(self.font_mono, right_txt, 22.0, 1.0).x if self.font_mono else len(right_txt) * 13.5
    self._text(right_txt, (w - 36 - rw) + ox, by + 28, 22, C_MUTED, self.font_mono)

    rl.end_drawing()


# ------------------------------------------------------------------ main loop


def _poll_tap(rl, prev_touch_down):
  """Detect a single press event (returns (x, y) or None, plus updated touch-down bool)."""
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


def run_screen_ui(data_dir, drm_sock=DRM_SOCK_PATH, fps=10, log=print):
  import pyray as rl  # imported lazily so host unit tests run on systems without pyray

  stop = False

  def _on_sig(_sig, _frame):
    nonlocal stop
    stop = True

  signal.signal(signal.SIGTERM, _on_sig)
  signal.signal(signal.SIGINT, _on_sig)

  sock, drm_fd = acquire_drm_fd(drm_sock, timeout_s=20.0)
  os.environ["DRM_FD"] = str(drm_fd)
  log(f"screen_ui: acquired DRM_FD={drm_fd} from {drm_sock}")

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

    while not stop and not rl.window_should_close():
      now = time.monotonic()
      tap, prev_touch = _poll_tap(rl, prev_touch)
      if tap is not None and (now - last_tap_t) >= 0.28:
        last_tap_t = now
        tx, ty = tap
        if power.sleeping:
          pct = power.wake()
          rl.set_target_fps(max(2, int(fps)))
          log(f"screen_ui: woke OLED ({pct}%)")
        elif hit_rect(tx, ty, dash.layout["dim_btn"]):
          pct = power.cycle_dim()
          log(f"screen_ui: brightness -> {pct}%")
        elif hit_rect(tx, ty, dash.layout["sleep_btn"]):
          power.sleep()
          rl.set_target_fps(4)
          log("screen_ui: OLED sleep (tap to wake)")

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
      dash.render(vm, shift_xy=pixel_shift_offset(now), tick=tick // max(1, int(fps // 2)))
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
  ap.add_argument("--fps", type=int, default=10)
  args = ap.parse_args(argv)
  return run_screen_ui(args.data_dir, drm_sock=args.drm_sock, fps=args.fps)


if __name__ == "__main__":
  sys.exit(main())
