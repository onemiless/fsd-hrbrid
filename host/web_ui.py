"""Zero-dependency local dashboard + live/replay plotter for fsd-hybrid sessions (Python 3 stdlib only).

  python3 -m host.web_ui [--data-dir /data/fsd-hybrid] [--host 127.0.0.1] [--port 8088]

Serves one self-contained HTML page (no CDN, fonts or packages; works offline) and a JSON API:
  GET /api/live                           latest status, recent telemetry/steer events, video status
  GET /api/meta                           enum tables
  GET /api/sessions                       recorded sessions
  GET /api/sessions/<id>/telemetry        ?max_points=N (1..5000, default 5000, stride-downsampled)
  GET /api/sessions/<id>/steer_events     ?max_points=N
  GET /api/sessions/<id>/status           2 Hz FsdFwStatusV1 snapshots (status.jsonl) ?max_points=N
  GET /api/sessions/<id>/video_index      segment index (CLOCK_MONOTONIC)
  GET /api/sessions/<id>/video/<file>     HTTP Range streaming; ?at_mono_ns=T returns the JPEG frame of
                                          an MJPEG-in-AVI segment closest at or before T
  GET /api/live_frame                     latest frame of the segment being recorded
  POST /api/driver-view                   {"enabled": true|false}: local read-only display preference
  POST /api/coop                          {"enabled": true|false}: desired coop mode (coop_control.json);
                                          monitor_daemon syncs it at the next status poll
  GET/POST /api/assist                    saved ambient blind-spot and speed offset preferences
  POST /api/arm-policy                    {"enabled": true|false}: test option, arm the relay while OEM
                                          AP/FSD is active (arm_policy.json, synced through 0xA7)
Binds 127.0.0.1 by default. From a PC: `adb forward tcp:8088 tcp:8088`, then open
http://localhost:8088/ (or pass --host 0.0.0.0 to serve the LAN).
"""

import argparse
import bisect
import csv
import json
import math
import os
import re
import struct
import sys
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlsplit

from host import common, protocol
from host.video_recorder import iter_avi_frames

SESSION_RE = common.SESSION_RE
FILE_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,127}$")
CONTENT_TYPES = {".avi": "video/x-msvideo", ".mp4": "video/mp4", ".mkv": "video/x-matroska",
                 ".mjpeg": "video/x-motion-jpeg", ".webm": "video/webm"}
STREAM_CHUNK = 256 * 1024
MAX_POINTS = 5000
MAX_WORKERS = 16
REQUEST_TIMEOUT_S = 10.0
LIVE_STALE_S = 3.0  # live_state.json older than this = monitor stopped or hung
MAX_POST_BYTES = 1024


def _sanitize(o):
  if isinstance(o, float):
    return o if math.isfinite(o) else None
  if isinstance(o, dict):
    return {k: _sanitize(v) for k, v in o.items()}
  if isinstance(o, (list, tuple)):
    return [_sanitize(v) for v in o]
  return o


def json_bytes(obj):
  try:
    return json.dumps(obj, separators=(",", ":"), allow_nan=False, default=str).encode()
  except ValueError:
    return json.dumps(_sanitize(obj), separators=(",", ":"), default=str).encode()


def _num(s):
  try:
    return int(s)
  except ValueError:
    try:
      v = float(s)
    except ValueError:
      return s
    return v if math.isfinite(v) else None


def _count_lines(path):
  with open(path, "rb") as f:
    return sum(chunk.count(b"\n") for chunk in iter(lambda: f.read(1 << 20), b""))


def _stride(total, max_points):
  return max(1, math.ceil(total / max(1, max_points)))


def read_csv_columns(path, max_points=MAX_POINTS, total=None):
  """CSV -> {"columns": {name: [values]}, "rows": n_total, "stride": k}. Streams the file twice (count,
  then every k-th row), so memory is bounded by max_points, not by the recording length."""
  if total is None:
    total = max(0, _count_lines(path) - 1)
  stride = _stride(total, max_points)
  with open(path, newline="") as f:
    rd = csv.reader(f)
    header = next(rd, None)
    if header is None:
      return {"columns": {}, "rows": 0, "stride": 1}
    cols = {name: [] for name in header}
    n = rows = 0
    for i, r in enumerate(rd):
      rows = i + 1
      if i % stride or n >= max_points:
        continue
      n += 1
      for j, name in enumerate(header):
        cols[name].append(_num(r[j]) if j < len(r) else None)
  return {"columns": cols, "rows": max(rows, total), "stride": stride}


def read_jsonl(path, max_points=MAX_POINTS):
  try:
    stride = _stride(_count_lines(path), max_points)
    out = []
    with open(path) as f:
      for i, line in enumerate(f):
        if i % stride or len(out) >= max_points:
          continue
        try:
          out.append(json.loads(line))
        except ValueError:
          pass  # a torn last line of a live session
    return out
  except OSError:
    return []


def fresh_live(state, now_wall_s):
  """A live state the UI may show as healthy only if the monitor wrote it recently and is connected.
  Anything else comes back connected=false, stale=true, status=null."""
  state = dict(state or {})
  ts = state.get("snapshot_wall_s")
  stale = not isinstance(ts, (int, float)) or abs(now_wall_s - ts) > LIVE_STALE_S
  if stale or not state.get("connected"):
    state.update(status=None, stale=stale, connected=False if stale else bool(state.get("connected")))
    if stale:
      state.update(telemetry=[], steer_events=[], can_summary=None)
  else:
    state["stale"] = False
  return state


HANDS_REQUEST = {0: "NOT REQUIRED", 1: "DETECTED", 2: "NOT DETECTED", 3: "VISUAL", 4: "CHIME 1",
                 5: "CHIME 2", 6: "SLOWING", 7: "STRUCK OUT", 8: "SUSPENDED", 15: "SNA"}


def driver_view(live, data_dir):
  if not common.driver_view_enabled(data_dir):
    return {"enabled": False}
  view = {"enabled": True, "hands": None, "request": None, "request_name": "UNKNOWN",
          "dms": "UNKNOWN", "bus1_3fd_recent": None, "last_exit": None}
  if not live.get("connected") or live.get("stale") or not live.get("status") or not live.get("snapshot_mono_ns"):
    return view
  now = live["snapshot_mono_ns"]
  seen = live.get("driver_seen", {})

  def recent(source, seconds):
    return source in seen and 0 <= now - seen[source] <= seconds * 1e9

  view["bus1_3fd_recent"] = recent("bus1_3fd", 2)
  rows = live.get("telemetry")
  if rows and 0 <= now - rows[-1]["mono_ns"] <= 500_000_000:
    if recent("epas", 0.5):
      view["hands"] = rows[-1]["epas_hands_on_level"]
    if recent("das", 1.5):
      view["request"] = rows[-1]["das_hands_on_state"]
      view["request_name"] = HANDS_REQUEST.get(view["request"], "UNKNOWN")
  event = live.get("last_coop_exit")
  if event:
    view["last_exit"] = {"reason": event["reason"], "age_s": max(0, (now - event["mono_ns"]) // 1_000_000_000)}
  return view


def steering_view(live):
  if not live.get("connected") or live.get("stale"):
    return None
  now = live.get("snapshot_mono_ns", 0)
  events = live.get("steer_events") or []
  if not events or not 0 <= now - events[-1]["mono_ns"] <= 500_000_000:
    return None
  e = events[-1]
  diag = e.get("steer_diag", 0)
  limits = [label for bit, label in enumerate(("CAP", "ISO", "FINAL")) if diag & (1 << bit)]
  takeover = any(r["guard_reason"] == 8 and now - r["mono_ns"] <= 2_000_000_000 for r in reversed(events))
  return {"torque_nm": e["driver_torque_cnm"] / 100,
          "offset_deg": (e["out_angle_01deg"] - e["orig_angle_01deg"]) / 10 if e["dest_bus"] >= 0 else None,
          "limit": ("+".join(limits) or "FREE") if diag & 0x8000 else "--",
          "hands": (diag >> 4) & 3 if diag & 0x8000 else None,
          "guard": protocol.GUARD_NAMES.get(e["guard_reason"], "UNKNOWN"), "recent_takeover": takeover}


def coop_view(live):
  """Coop toggle label shared by the web page and the C3 screen. kind: on/off/pending/locked/unknown.
  desired = coop_control.json's value (None = never set), actual = firmware COOP_ENABLED flag."""
  cc = live.get("coop_control") if isinstance(live.get("coop_control"), dict) else {}
  st = live.get("status") if isinstance(live.get("status"), dict) else None
  info = live.get("info") if isinstance(live.get("info"), dict) else {}
  desired = cc.get("desired") if isinstance(cc.get("desired"), bool) else None
  if live.get("stale") or not live.get("connected") or st is None or "flags" not in st:
    return {"label": "MODE --", "kind": "unknown", "desired": desired, "actual": None}
  actual = bool(int(st.get("flags") or 0) & (1 << 3))  # STATUS_FLAG COOP_ENABLED
  if str(info.get("fw_version") or "").startswith("fsd-hybrid-m2a") or cc.get("last_gate") == 2:
    label, kind = "M2A LOCK", "locked"  # M2a image: 0xA6 refuses enabled != 0 (DISABLED_IN_ROUTE1)
  elif cc.get("last_gate") == 3:
    label, kind = "CFG ERROR", "locked"
  elif desired is not None and desired != actual:
    label, kind = ("SYNC COOP" if desired else "SYNC PASS"), "pending"
  elif actual and st.get("state") in (0, 5):
    label, kind = "BYPASS", "waiting"
  elif actual and st.get("state") in (1, 2):
    label, kind = "ARMING" if st["state"] == 1 else "READY", "waiting"
  elif st.get("state") == 4:
    label, kind = "RETURN", "waiting"
  else:
    label, kind = ("COOP ON", "on") if actual else ("PASS ONLY", "off")
  return {"label": label, "kind": kind, "desired": desired, "actual": actual}


def nag_view(live):
  """Nag toggle state shared by the web page and the C3 screen; mirrors coop_view.
  mode/desired/actual are 'off'|'kill'|'sl'. kind: on (kill or sl active) / off / pending / locked / unknown."""
  nc = live.get("nag_control") if isinstance(live.get("nag_control"), dict) else {}
  st = live.get("status") if isinstance(live.get("status"), dict) else None
  info = live.get("info") if isinstance(live.get("info"), dict) else {}
  desired = nc.get("desired") if nc.get("desired") in common.NAG_MODES else None
  if live.get("stale") or not live.get("connected") or st is None or "flags" not in st:
    return {"mode": None, "desired": desired, "actual": None, "pending": False, "kind": "unknown",
            "locked": False, "lock_label": None}
  flags = int(st.get("flags") or 0)
  actual = "kill" if (flags & (1 << 8)) else ("sl" if (flags & (1 << 9)) else "off")
  if str(info.get("fw_version") or "").startswith("fsd-hybrid-m2a") or nc.get("last_gate") == 2:
    return {"mode": actual, "desired": desired, "actual": actual, "pending": False, "kind": "locked",
            "locked": True, "lock_label": "M2A LOCK"}  # M2a image: 0xA6 refuses nag_mode != 0 (DISABLED_IN_ROUTE1)
  if nc.get("last_gate") == 3:
    return {"mode": actual, "desired": desired, "actual": actual, "pending": False, "kind": "locked",
            "locked": True, "lock_label": "CFG ERROR"}
  pending = desired is not None and desired != actual
  mode = desired if pending else actual
  kind = "pending" if pending else ("on" if actual in ("kill", "sl") else "off")
  return {"mode": mode, "desired": desired, "actual": actual, "pending": pending, "kind": kind,
          "locked": False, "lock_label": None}


def arm_view(live):
  """Arm-while-AP test toggle shared by the web page and the C3 screen; mirrors coop_view.
  desired = arm_policy.json's value (None = never set), actual = firmware ARM_WHILE_AP flag (bit 10).
  kind: on/off/pending/locked/unknown."""
  ac = live.get("arm_control") if isinstance(live.get("arm_control"), dict) else {}
  st = live.get("status") if isinstance(live.get("status"), dict) else None
  info = live.get("info") if isinstance(live.get("info"), dict) else {}
  desired = ac.get("desired") if isinstance(ac.get("desired"), bool) else None
  if live.get("stale") or not live.get("connected") or st is None or "flags" not in st:
    return {"label": "ARM --", "kind": "unknown", "desired": desired, "actual": None}
  actual = bool(int(st.get("flags") or 0) & (1 << 10))  # STATUS_FLAG ARM_WHILE_AP
  if ac.get("supported") is False or not protocol.fw_supports_arm_policy(info.get("fw_version")):
    label, kind = "FW OLD", "locked"  # Older firmware (< M3.2.8): 0xA7 unsupported
  elif str(info.get("fw_version") or "").startswith("fsd-hybrid-m2a") or ac.get("last_gate") == 2:
    label, kind = "M2A LOCK", "locked"  # M2a image: 0xA7 refuses enabling (DISABLED_IN_ROUTE1)
  elif ac.get("last_gate") == 3:
    label, kind = "CFG ERROR", "locked"
  elif desired is not None and desired != actual:
    label, kind = ("SYNC DIRECT" if desired else "SYNC IDLE"), "pending"
  else:
    label, kind = ("DIRECT", "on") if actual else ("OEM IDLE", "off")
  return {"label": label, "kind": kind, "desired": desired, "actual": actual}


class FrameCache:
  """Frame offsets of AVI segments, rescanned when a file grows (live segment)."""

  def __init__(self):
    self.lock = threading.Lock()
    self.cache = {}

  def frames(self, path):
    st = path.stat()
    key = str(path)
    with self.lock:
      hit = self.cache.get(key)
      if hit and hit[0] == (st.st_size, st.st_mtime_ns):
        return hit[1]
    with open(path, "rb") as f:
      offs = list(iter_avi_frames(f))
    with self.lock:
      if len(self.cache) > 64:
        self.cache.clear()
      self.cache[key] = ((st.st_size, st.st_mtime_ns), offs)
    return offs


def read_frame_ts(path):
  try:
    data = path.read_bytes()
  except OSError:
    return None
  n = len(data) // 8
  return list(struct.unpack(f"<{n}Q", data[:n * 8]))


class Dashboard:
  def __init__(self, data_dir, live_fn=None):
    self.data_dir = Path(data_dir)
    self.live_fn = live_fn
    self.frames = FrameCache()
    self.count_cache = {}

  # ---- sessions
  def find_session(self, sid):
    if not SESSION_RE.match(sid or ""):
      return None
    for sub in (common.SESSIONS_DIR, common.VIDEO_SESSIONS_DIR):
      d = self.data_dir / sub / sid
      if d.is_dir() and not d.is_symlink():
        return d
    return None

  def _count_rows(self, path):
    try:
      st = path.stat()
    except OSError:
      return 0
    key = (str(path), st.st_size, st.st_mtime_ns)
    if key not in self.count_cache:
      if len(self.count_cache) > 256:
        self.count_cache.clear()
      self.count_cache[key] = max(0, _count_lines(path) - 1)
    return self.count_cache[key]

  def video_index(self, d):
    out = []
    try:
      with open(d / "video_index.jsonl") as f:
        for line in f:
          try:
            e = json.loads(line)
          except ValueError:
            continue
          if isinstance(e, dict) and FILE_RE.match(str(e.get("file", ""))):
            out.append(e)
    except OSError:
      pass
    return sorted(out, key=lambda e: e.get("start_mono_ns", 0))

  def list_sessions(self):
    out = []
    active = common.read_active_session(self.data_dir)
    for sub, kind in ((common.SESSIONS_DIR, "panda"), (common.VIDEO_SESSIONS_DIR, "video")):
      root = self.data_dir / sub
      if not root.is_dir():
        continue
      for d in root.iterdir():
        if not d.is_dir() or not SESSION_RE.match(d.name):
          continue
        meta = common.read_json(d / "session.json", {}) or {}
        vids = self.video_index(d)
        start = meta.get("start_mono_ns") or (vids[0]["start_mono_ns"] if vids else None)
        end = meta.get("end_mono_ns") or (vids[-1]["end_mono_ns"] if vids else None)
        if vids and end is not None:
          end = max(end, vids[-1].get("end_mono_ns", end))
        out.append({
          "id": d.name, "kind": kind, "active": active is not None and active.name == d.name,
          "start_mono_ns": start, "end_mono_ns": end,
          "start_wall_ns": meta.get("start_wall_ns") or (vids[0].get("start_wall_ns") if vids else None),
          "duration_s": (end - start) / 1e9 if start and end else None,
          "hw_type": meta.get("hw_type"), "hw_name": meta.get("hw_name"), "fw_version": meta.get("fw_version"),
          "uid": meta.get("uid"),
          "telemetry_rows": self._count_rows(d / "telemetry.csv"),
          "steer_event_rows": self._count_rows(d / "steer_events.csv"),
          "can_frames": max(0, ((d / "can.canlog").stat().st_size - 8) // 16) if (d / "can.canlog").exists() else 0,
          "video_clips": len(vids), "video_frames": sum(int(v.get("frames", 0)) for v in vids),
        })
    return sorted(out, key=lambda s: s["id"], reverse=True)

  # ---- live
  def live(self):
    if self.live_fn is not None:
      state = self.live_fn()
    else:
      state = common.read_json(common.live_state_path(self.data_dir), None)
    state = fresh_live(state, time.time())
    state["video"] = common.read_json(self.data_dir / common.VIDEO_STATUS_FILE, None)
    state["driver_view"] = driver_view(state, self.data_dir)
    state["coop_view"] = coop_view(state)
    state["nag_view"] = nag_view(state)
    state["arm_view"] = arm_view(state)
    state["assist_saved"] = common.read_assist(self.data_dir)
    state["steering_view"] = steering_view(state)
    return state

  def live_frame_path(self):
    st = common.read_json(self.data_dir / common.VIDEO_STATUS_FILE, None) or {}
    if st.get("status") != "recording" or not FILE_RE.match(str(st.get("file", ""))):
      return None
    d = Path(str(st.get("session_dir", ""))).resolve()
    roots = [(self.data_dir / s).resolve() for s in (common.SESSIONS_DIR, common.VIDEO_SESSIONS_DIR)]
    if d.parent not in roots or not SESSION_RE.match(d.name):
      return None
    p = d / st["file"]
    return p if p.suffix == ".avi" and p.is_file() else None

  def frame_at(self, path, index_entry, at_mono_ns):
    """JPEG bytes of the frame shown at at_mono_ns (None = last frame)."""
    offs = self.frames.frames(path)
    if not offs:
      return None
    k = len(offs) - 1
    if at_mono_ns is not None:
      ts = read_frame_ts(path.with_name(path.name + ".ts"))
      if ts:
        k = bisect.bisect_right(ts, at_mono_ns) - 1
      elif index_entry and index_entry.get("end_mono_ns", 0) > index_entry.get("start_mono_ns", 0):
        s, e = index_entry["start_mono_ns"], index_entry["end_mono_ns"]
        k = round((at_mono_ns - s) / (e - s) * (len(offs) - 1))
      k = max(0, min(k, len(offs) - 1))
    off, n = offs[k]
    with open(path, "rb") as f:
      f.seek(off)
      return f.read(n)


class Handler(BaseHTTPRequestHandler):
  server_version = "fsd-hybrid-webui/1"
  dash = None  # set by make_server
  timeout = REQUEST_TIMEOUT_S  # per-request socket timeout (slow / idle clients cannot pin a worker)

  def log_message(self, fmt, *args):
    pass

  def _send(self, code, body, ctype="application/json", extra=None):
    self.send_response(code)
    self.send_header("Content-Type", ctype)
    self.send_header("Content-Length", str(len(body)))
    self.send_header("Cache-Control", "no-store")
    for k, v in (extra or {}).items():
      self.send_header(k, v)
    self.end_headers()
    if self.command != "HEAD":
      self.wfile.write(body)

  def _json(self, obj, code=200):
    self._send(code, json_bytes(obj))

  def _err(self, code, msg):
    self._json({"error": msg}, code)

  def do_HEAD(self):
    self.do_GET()

  def do_GET(self):
    try:
      self._route()
    except (BrokenPipeError, ConnectionResetError):
      pass
    except Exception as e:  # noqa: BLE001 - never take the server down
      try:
        self._err(500, f"{type(e).__name__}: {e}")
      except OSError:
        pass

  def do_POST(self):
    try:
      path = urlsplit(self.path).path
      if path not in ("/api/coop", "/api/driver-view", "/api/nag", "/api/arm-policy", "/api/assist", "/api/reset-settings"):
        return self._err(404, "not found")
      # application/json forces a CORS preflight, so a foreign web page cannot flip the mode
      if self.headers.get("Content-Type", "").split(";")[0].strip().lower() != "application/json":
        return self._err(415, "Content-Type must be application/json")
      try:
        n = int(self.headers.get("Content-Length", ""))
      except ValueError:
        return self._err(411, "Content-Length required")
      if not 0 < n <= MAX_POST_BYTES:
        return self._err(413, f"body must be 1..{MAX_POST_BYTES} bytes")
      try:
        body = json.loads(self.rfile.read(n))
      except ValueError:
        return self._err(400, "invalid JSON")
      if path == "/api/reset-settings":
        live = self.dash.live()
        token = live.get("assist", {}).get("reset_token")
        if not live["connected"] or not token or body != {"reset_token": token}:
          return self._err(409, "请重新连接并确认当前 Panda")
        st = live["status"]
        if not st or st["state"] != 0 or st["relay_driven"] or st["flags"] & 4:
          return self._err(409, "请停车并进入旁路后再恢复设置")
        common.atomic_write_json(self.dash.data_dir / common.RESET_SETTINGS_FILE, token)
        return self._json({"queued": True})
      if path == "/api/assist":
        try:
          common.write_assist(self.dash.data_dir, body)
        except ValueError as e:
          return self._err(400, str(e))
        return self._json({"ok": True})
      if path == "/api/nag":
        if not isinstance(body, dict) or body.get("mode") not in common.NAG_MODES:
          return self._err(400, 'expected {"mode": "off"|"kill"|"sl"}')
        rec = common.write_nag_control(self.dash.data_dir, body["mode"], "web_ui")
        return self._json({"ok": True, "nag_control": rec})
      if not isinstance(body, dict) or not isinstance(body.get("enabled"), bool):
        return self._err(400, 'expected {"enabled": true|false}')
      if path == "/api/driver-view":
        common.atomic_write_json(self.dash.data_dir / common.DRIVER_VIEW_FILE, body["enabled"])
        return self._json({"ok": True, "enabled": body["enabled"]})
      if path == "/api/arm-policy":
        rec = common.write_arm_policy(self.dash.data_dir, body["enabled"], "web_ui")
        return self._json({"ok": True, "arm_policy": rec})
      rec = common.write_coop_control(self.dash.data_dir, body["enabled"], "web_ui")
      return self._json({"ok": True, "coop_control": rec})
    except (BrokenPipeError, ConnectionResetError):
      pass
    except Exception as e:  # noqa: BLE001 - never take the server down
      try:
        self._err(500, f"{type(e).__name__}: {e}")
      except OSError:
        pass

  def _route(self):
    url = urlsplit(self.path)
    raw = url.path
    if ".." in unquote(raw) or "\\" in unquote(raw):
      return self._err(400, "bad path")
    parts = [unquote(p) for p in raw.split("/") if p]
    q = parse_qs(url.query)
    dash = self.dash
    if not parts:
      return self._send(200, INDEX_HTML.encode(), "text/html; charset=utf-8")
    if parts[0] != "api":
      return self._err(404, "not found")
    if parts[1:] == ["live"]:
      return self._json(dash.live())
    if parts[1:] == ["assist"]:
      return self._json(common.read_assist(dash.data_dir))
    if parts[1:] == ["meta"]:
      return self._json({"enums": {k: {str(n): v for n, v in t.items()} for k, t in protocol.ENUMS.items()}})
    if parts[1:] == ["sessions"]:
      return self._json(dash.list_sessions())
    if parts[1:] == ["live_frame"]:
      p = dash.live_frame_path()
      jpeg = dash.frame_at(p, None, None) if p else None
      return self._send(200, jpeg, "image/jpeg") if jpeg else self._err(404, "no live frame")
    if len(parts) < 4 or parts[1] != "sessions":
      return self._err(404, "not found")
    d = dash.find_session(parts[2])
    if d is None:
      return self._err(404, "no such session")
    what = parts[3]
    try:
      max_points = max(1, min(MAX_POINTS, int(q.get("max_points", [str(MAX_POINTS)])[0] or MAX_POINTS)))
    except ValueError:
      return self._err(400, "bad max_points")
    if what in ("telemetry", "steer_events") and len(parts) == 4:
      path = d / f"{what}.csv"
      if not path.exists():
        return self._json({"columns": {}, "rows": 0, "stride": 1})
      return self._json(read_csv_columns(path, max_points, dash._count_rows(path)))
    if what == "status" and len(parts) == 4:
      return self._json(read_jsonl(d / "status.jsonl", max_points))
    if what == "video_index" and len(parts) == 4:
      return self._json(dash.video_index(d))
    if what == "video" and len(parts) == 5:
      name = parts[4]
      if not FILE_RE.match(name):
        return self._err(400, "bad file name")
      path = d / name
      if not path.is_file() or path.resolve().parent != d.resolve():
        return self._err(404, "no such file")
      if "at_mono_ns" in q:
        entry = next((e for e in dash.video_index(d) if e["file"] == name), None)
        jpeg = dash.frame_at(path, entry, int(q["at_mono_ns"][0])) if path.suffix == ".avi" else None
        return self._send(200, jpeg, "image/jpeg") if jpeg else self._err(404, "no frame")
      return self._stream(path)
    return self._err(404, "not found")

  def _stream(self, path):
    size = path.stat().st_size
    ctype = CONTENT_TYPES.get(path.suffix.lower(), "application/octet-stream")
    start, end, code = 0, size - 1, 200
    rng = self.headers.get("Range")
    if rng:
      m = re.match(r"^bytes=(\d*)-(\d*)$", rng.strip())
      if not m or (m.group(1) == "" and m.group(2) == ""):
        return self._send(416, b"", ctype, {"Content-Range": f"bytes */{size}"})
      if m.group(1) == "":
        start = max(0, size - int(m.group(2)))
      else:
        start = int(m.group(1))
        end = min(int(m.group(2)), size - 1) if m.group(2) else size - 1
      if start >= size or start > end:
        return self._send(416, b"", ctype, {"Content-Range": f"bytes */{size}"})
      code = 206
    self.send_response(code)
    self.send_header("Content-Type", ctype)
    self.send_header("Accept-Ranges", "bytes")
    self.send_header("Content-Length", str(end - start + 1))
    if code == 206:
      self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
    self.end_headers()
    if self.command == "HEAD":
      return
    with open(path, "rb") as f:
      f.seek(start)
      left = end - start + 1
      while left > 0:
        chunk = f.read(min(STREAM_CHUNK, left))
        if not chunk:
          break
        self.wfile.write(chunk)
        left -= len(chunk)


class BoundedHTTPServer(ThreadingHTTPServer):
  """ThreadingHTTPServer with at most max_workers request threads; extra connections get a 503."""

  daemon_threads = True

  def __init__(self, addr, handler, max_workers=MAX_WORKERS):
    super().__init__(addr, handler)
    self.slots = threading.BoundedSemaphore(max_workers)

  def process_request(self, request, client_address):
    if not self.slots.acquire(blocking=False):
      try:
        request.settimeout(1.0)
        request.sendall(b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nRetry-After: 1\r\n"
                        b"Connection: close\r\n\r\n")
      except OSError:
        pass
      self.shutdown_request(request)
      return
    try:
      super().process_request(request, client_address)
    except BaseException:
      self.slots.release()
      raise

  def process_request_thread(self, request, client_address):
    try:
      super().process_request_thread(request, client_address)
    finally:
      self.slots.release()


def make_server(data_dir, host="127.0.0.1", port=8088, live_fn=None, max_workers=MAX_WORKERS):
  handler = type("BoundHandler", (Handler,), {"dash": Dashboard(data_dir, live_fn)})
  return BoundedHTTPServer((host, port), handler, max_workers)


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
  ap.add_argument("--data-dir", default="/data/fsd-hybrid")
  ap.add_argument("--host", default="127.0.0.1", help="bind address (0.0.0.0 = every interface)")
  ap.add_argument("--port", type=int, default=8088)
  args = ap.parse_args(argv)
  Path(args.data_dir).mkdir(parents=True, exist_ok=True)
  srv = make_server(args.data_dir, args.host, args.port)
  print(f"web_ui: http://{args.host}:{args.port}/ (data {args.data_dir})", flush=True)
  try:
    srv.serve_forever()
  except KeyboardInterrupt:
    pass
  return 0


INDEX_HTML = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>fsd-hybrid monitor</title>
<style>
:root{color-scheme:dark;--bg:#111;--surface:#191919;--line:#2c2c2c;--grid:#262626;--text:#efefef;--muted:#9c9c9c;
--s1:#338ced;--s2:#e76624;--s3:#00a888;--s4:#d28e05;--s5:#e24d8b;--s6:#0aac23;--s7:#9887ef;--s8:#eb6263;
--good:#0aac23;--warn:#fbb315;--serious:#f18a59;--crit:#dc3c3d}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:13px/1.4 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
header{display:flex;gap:12px;align-items:center;padding:8px 14px;background:var(--surface);border-bottom:1px solid var(--line);flex-wrap:wrap}
h1{font-size:15px;margin:0 8px 0 0;font-weight:600}
button,select{background:#222;color:var(--text);border:1px solid #3a3a3a;border-radius:6px;padding:4px 10px;font:inherit;cursor:pointer}
button.on{background:#1b64be;border-color:#338ced}button:focus-visible,select:focus-visible{outline:2px solid var(--s1);outline-offset:1px}
#bar{display:flex;flex-wrap:wrap;gap:6px;padding:8px 14px;border-bottom:1px solid var(--line);background:#151515}
.b{display:inline-flex;gap:5px;align-items:center;padding:2px 8px;border-radius:10px;background:#222;border:1px solid #333;white-space:nowrap}
.b .k{color:var(--muted)}.b.good{border-color:var(--good)}.b.warn{border-color:var(--warn)}.b.crit{border-color:var(--crit);background:#2a1515}
.b.good::before,.b.warn::before,.b.crit::before{content:"";width:7px;height:7px;border-radius:50%}
.b.good::before{background:var(--good)}.b.warn::before{background:var(--warn)}.b.crit::before{background:var(--crit)}
main{display:grid;grid-template-columns:minmax(0,1fr) 420px;gap:12px;padding:12px 14px}
@media(max-width:1100px){main{grid-template-columns:1fr}}
.card{background:var(--surface);border:1px solid var(--line);border-radius:8px;padding:8px 10px;margin-bottom:12px}
.card h2{font-size:12px;font-weight:600;margin:0 0 4px;color:var(--text)}
.legend{display:flex;flex-wrap:wrap;gap:4px 12px;font-size:12px;color:var(--text);margin-bottom:4px}
.legend span{cursor:pointer;user-select:none}.legend span.off{opacity:.35}
.legend i{display:inline-block;width:12px;height:3px;border-radius:2px;margin-right:5px;vertical-align:middle}
.legend b{font-weight:500;color:var(--muted);margin-left:4px;font-variant-numeric:tabular-nums}
canvas{display:block;width:100%;touch-action:none}
#video img,#video video{width:100%;background:#000;border-radius:6px;min-height:120px;display:block}
#vmsg{color:var(--muted);font-size:12px;margin-top:4px;white-space:pre-wrap}
table{border-collapse:collapse;width:100%;font-size:12px;font-variant-numeric:tabular-nums}
td,th{padding:2px 6px;border-bottom:1px solid #262626;text-align:left}th{color:var(--muted);font-weight:500}
.muted{color:var(--muted)}#hint{color:var(--muted);font-size:12px}
#ctl{display:flex;gap:8px;align-items:center;margin-top:6px}#ctl input{flex:1}
body.stale #charts,body.stale aside>.card:not(#assist){opacity:.4;filter:grayscale(1)}
#coop.on{background:#0d4a1a;border-color:var(--good)}#coop.waiting,#coop.pending{border-color:var(--warn);color:var(--warn)}#coop.locked{opacity:.6}
#armPolicy.on{background:#4a3a0d;border-color:var(--warn)}#armPolicy.pending{border-color:var(--warn);color:var(--warn)}#armPolicy.locked{opacity:.6}
#killNag.on,#slNag.on{background:#0d4a1a;border-color:var(--good)}#killNag.pending,#slNag.pending{border-color:var(--warn);color:var(--warn)}#killNag.locked,#slNag.locked{opacity:.6}
#assist{font-size:14px;padding:12px;accent-color:#a4ccff}
#assist summary{cursor:pointer;font-weight:600;color:#a4ccff}
#assist label{display:flex;align-items:center;gap:6px;padding:7px 0}
#assist input[type=checkbox]{width:18px;height:18px}
#assist input[type=number]{width:62px;background:#111;color:inherit;border:1px solid #555;border-radius:5px;font:inherit;padding:6px}
#assist td,#assist th{text-align:center;padding:5px 2px}
#assist button{min-height:34px;padding:4px 9px;font-size:14px}
#assist button:disabled{opacity:.5;cursor:default}
#assistSave{float:right;background:#a4ccff;color:#111}
#assistState,#assistMsg{display:block;margin:8px 0;color:var(--warn)}
#assistState.synced{color:#a4ccff}
#assistRows{font-size:14px}
#assistRows td:nth-child(2){white-space:nowrap}
#assist table{margin:10px 0}
#assist fieldset{margin:0;padding:0;border:0;min-width:0}
#assist .lights{display:flex;align-items:center;flex-wrap:wrap;gap:6px 12px}
#assist input[type=color]{width:42px;height:34px;border:none;background:none;cursor:pointer}
#assist .swatch{width:32px;border-radius:50%;border:2px solid #555}
#assist .swatch[aria-pressed=true]{outline:2px solid #a4ccff}
#lightState,#savedRules{display:block;color:#bbb;margin:6px 0;overflow-wrap:anywhere}
#changeHint{color:var(--warn)}
body.settings{background:#10141b;--surface:#181e28;--line:#303a49;--muted:#a5b2c4;--good:#48d6aa}
.settings :is(#charts,#hint,#mLive,#mReplay,#armPolicy,#driverView,#savedRules,aside>.card:not(#assist)){display:none}
.settings header,.settings main,.settings #bar{max-width:940px;margin:auto;background:none;border:none}
.settings header{padding-top:28px}.settings h1{font-size:22px;margin-right:auto}
.settings main{display:block}.settings #bar{padding-block:0;color:var(--good)}
.settings #assist{border-radius:16px;padding:20px;line-height:1.65}
.settings #assist summary{font-size:17px}.settings fieldset{border:none;margin:0;padding:0;min-width:0}
.settings button{border-radius:8px;background:#242e3e;border-color:#3a495e;padding:8px 12px}
.settings button:hover:enabled{border-color:#a4ccff}.settings #assist input[type=number]{text-align:center;background:#10151e;border-color:#3a495e}
.settings #assist label{font-size:15px}.settings #assist label:has(input[type=checkbox]){border-top:1px solid var(--line);padding-top:16px;margin-top:18px;font-weight:600}
.settings #assist table{margin-top:14px;font-size:14px}.settings #assist td{border-color:var(--line)}
.settings #assist td:nth-child(3){font-weight:600;color:#a4ccff;font-size:16px}
.settings #assist tr:hover{background:#202a39}
.settings #assist .actions{position:sticky;bottom:0;background:var(--surface);padding:14px 0;border-top:1px solid var(--line)}
.settings #assistSave{padding-inline:24px;font-weight:600}
.settings #assistMsg{position:sticky;bottom:62px;background:var(--surface);margin:0}
.settings #assistState.synced{color:var(--good)}
@media(max-width:540px){.settings #assist{padding:9px}.settings #assist input[type=number]{width:46px;padding:5px 0}.settings #assist td button{padding:3px 6px}}
</style></head><body>
<header><h1>fsd-hybrid monitor</h1>
<button id="mLive" class="on">Live</button><button id="mReplay">Session replay</button>
<select id="sess" hidden aria-label="Session"></select>
<button disabled id="coop" title="Coop steering mode">Mode: -</button>
<button disabled id="driverView" aria-pressed="false" title="Read-only driver signals on Web and OLED">Driver view: OFF</button>
<button disabled id="killNag" title="Tesla hands-on KillNag">KillNag: -</button>
<button disabled id="slNag" title="Tesla hands-on SLNag">SLNag: -</button>
<button disabled id="armPolicy" title="Relay arming: wait for OEM idle, or arm directly while AP/FSD is active (test)">Arm: -</button>
<span id="hint">Wheel = zoom · drag = pan · double-click = reset · click = move cursor</span></header>
<div id="bar" aria-live="polite"></div>
<main><section id="charts"></section>
<aside>
<details class="card" id="assist" lang="zh">
<summary>驾驶设置 · Panda</summary>
<output id="assistState">等待读取</output>
<output id="savedRules"></output>
<button type="button" id="assistReload">重新读取</button> <span id="changeHint"></span>
<button type="button" id="resetSettings" hidden>恢复出厂设置</button>
<output id="resetResult"></output>
<form id="assistForm"><fieldset id="assistFields" disabled>
<label><input type="checkbox" id="ambient">氛围灯盲区提醒 · Blind Spot</label>
<div class="lights">
<label>白天 <input id="dayPct" type="number" min="0" max="100" step="5" required>%</label>
<label>夜间 <input id="nightPct" type="number" min="0" max="100" step="5" required>%</label>
</div>
<div class="lights" id="lightColors">
<label>颜色 <input id="lightColor" type="color" value="#ff0000"><output id="colorHex"></output></label>
</div>
<output id="lightState"></output>
<label><input type="checkbox" id="autoSpeed">自动调速 · Auto Speed</label>
<div class="muted">按车辆融合限速设置偏移量，每档 5 km/h。目标 = 限速 + 偏移量。仅在 FSD 激活且巡航有效时向上调整。停车后同步，断电前请确认已持久化。</div>
<table><thead><tr><th>限速</th><th>偏移量</th><th>目标</th><th>操作</th></tr></thead><tbody id="assistRows"></tbody></table>
<div class="actions"><button type="button" id="assistAdd">＋ 添加限速</button>
<button id="assistSave" disabled>保存设置</button></div>
</fieldset><output id="assistMsg"></output>
</form>
</details>
<div class="card" id="video"><h2>Video</h2><img id="vimg" alt="video frame" hidden><video id="vvid" muted playsinline hidden></video>
<div id="ctl"><button id="play">Play</button><input id="scrub" type="range" min="0" max="1000" value="0" aria-label="Timeline"><span id="tlab" class="muted">-</span></div>
<div id="vmsg"></div></div>
<div class="card"><h2>Detected ADAS / vehicle signals (at cursor)</h2><table id="sig"></table></div>
<div class="card" id="cancard"><h2>Live CAN summary</h2><table id="can"></table></div>
</aside></main>
<script>
"use strict";
const $=id=>document.getElementById(id);
const settingsPage=new URLSearchParams(location.search).has("settings");
const COL=["--s1","--s2","--s3","--s4","--s5","--s6","--s7","--s8"].map(v=>getComputedStyle(document.documentElement).getPropertyValue(v).trim());
let ENUMS={};
const CHARTS=[
 {id:"lat",title:"Lateral: steering angle (deg)",series:[["fsd_angle_deg","FSD command"],["out_angle_deg","Output"],["meas_angle_deg","Measured"],["override_angle_deg","Override"]],guards:true},
 {id:"trq",title:"Lateral: driver torque (Nm)",series:[["driver_torque_nm","Driver torque"]]},
 {id:"spd",title:"Longitudinal: speed (km/h)",series:[["v_ego_kph","v_ego"],["v_esp_kph","v_esp"],["das_set_speed_kph","DAS set speed"],["fused_speed_limit_kph","Fused speed limit"]]},
 {id:"acc",title:"Longitudinal: DAS accel limits (m/s²)",series:[["das_accel_min_mps2","Accel min"],["das_accel_max_mps2","Accel max"]]},
 {id:"ped",title:"Longitudinal: accelerator pedal (%)",series:[["accel_pedal_pct","Pedal"]]},
];
const LANES=[["state","Hybrid state","state"],["guard_reason","Guard (0x488)","guard_reason"],["das_autopilot_state","DAS autopilot","das_autopilot_state"],
 ["das_alc_state","DAS ALC",null],["das_acc_state","DAS ACC",null],["das_aeb_event","DAS AEB event",null],["das_hands_on_state","DAS hands-on",null],
 ["epas_hands_on_level","EPAS hands-on lvl",null],["epas_eac_status","EPAS EAC status","epas_eac_status"],["epas_eac_error","EPAS EAC error",null],
 ["gear","Gear","gear"],["steer_ctrl_type","Steer ctrl type","steer_ctrl_type"],["blinkers","Blinkers","blinkers"],["blindspot","Blindspot","blindspot"],
 ["f_brake","Brake",null],["f_gas","Gas",null],["f_standstill","Standstill",null],["f_aeb","AEB active",null],["f_relay","Relay intercept",null],["f_mod","0x488 modified",null]];
const FLAGS={f_relay:0,f_brake:2,f_gas:3,f_standstill:4,f_aeb:5,f_mod:9};
const S={mode:"live",t:null,st:null,view:null,cursor:null,session:null,vidx:[],playing:false,liveT:[],liveS:[]};

function name(table,v){if(v==null)return"-";if(table==="blinkers")return["off","L","R","L+R"][v&3];
 if(table==="blindspot")return v?`L${v&3}/R${(v>>2)&3}`:"none";const t=table&&ENUMS[table];return t&&t[v]!=null?t[v]:String(v)}
function derive(c){const n=(c.mono_ns||[]).length,k=x=>x==null?null:x*3.6;
 c.v_ego_kph=(c.v_ego_mps||[]).map(k);c.v_esp_kph=(c.v_esp_mps||[]).map(k);
 c.accel_pedal_pct=(c.accel_pedal_pos_pct||[]).map(v=>v===255?null:v);
 for(const[f,b]of Object.entries(FLAGS))c[f]=(c.flags||[]).map(v=>v==null?null:(v>>b)&1);
 c.x=(c.mono_ns||[]).map(v=>v/1e9);return n}
function rowsToCols(rows){const c={};if(!rows.length)return c;for(const k of Object.keys(rows[0]))c[k]=rows.map(r=>r[k]);return c}

// ---------- charts
function mkCard(title){const d=document.createElement("div");d.className="card";d.innerHTML=`<h2>${title}</h2><div class="legend"></div><canvas></canvas>`;$("charts").appendChild(d);return d}
class Chart{constructor(cfg){this.cfg=cfg;this.el=mkCard(cfg.title);this.cv=this.el.querySelector("canvas");this.lg=this.el.querySelector(".legend");
 this.hidden=new Set();this.h=cfg.lanes?LANES.length*17+22:170;this.cv.style.height=this.h+"px";
 if(!cfg.lanes){this.lg.innerHTML=cfg.series.map((s,i)=>`<span data-k="${s[0]}" role="button" tabindex="0"><i style="background:${COL[i]}"></i>${s[1]}<b></b></span>`).join("");
  this.lg.querySelectorAll("span").forEach(sp=>{const t=()=>{const k=sp.dataset.k;this.hidden.has(k)?this.hidden.delete(k):this.hidden.add(k);sp.classList.toggle("off");drawAll()};
   sp.onclick=t;sp.onkeydown=e=>{if(e.key==="Enter"||e.key===" "){e.preventDefault();t()}}})}else this.lg.remove();
 bindPointer(this)}
 get pad(){return{l:this.cfg.lanes?118:48,r:10,t:6,b:18}}
 draw(){const cv=this.cv,dpr=devicePixelRatio||1,W=cv.clientWidth,H=this.h;if(!W)return;cv.width=W*dpr;cv.height=H*dpr;
  const g=cv.getContext("2d");g.setTransform(dpr,0,0,dpr,0,0);g.clearRect(0,0,W,H);const p=this.pad,v=S.view;if(!v)return;
  const X=t=>p.l+(t-v[0])/(v[1]-v[0])*(W-p.l-p.r);this.X=X;g.font="11px system-ui,sans-serif";
  this.cfg.lanes?this.drawLanes(g,X,W,H,p):this.drawLines(g,X,W,H,p);
  g.fillStyle="#9c9c9c";g.textAlign="center";const step=niceStep((v[1]-v[0])/Math.max(2,(W-p.l)/90));
  const t0=S.t0||0;for(let t=Math.ceil((v[0]-t0)/step)*step+t0;t<=v[1];t+=step){g.fillText(fmtT(t-t0),X(t),H-4)}
  if(S.cursor!=null&&S.cursor>=v[0]&&S.cursor<=v[1]){g.strokeStyle="#efefef";g.lineWidth=1;g.beginPath();g.moveTo(X(S.cursor)+.5,p.t);g.lineTo(X(S.cursor)+.5,H-p.b);g.stroke()}}
 drawLines(g,X,W,H,p){const c=S.tc,v=S.view;let lo=Infinity,hi=-Infinity;const xs=c&&c.x||[];
  const i0=Math.max(0,lb(xs,v[0])-1),i1=Math.min(xs.length,lb(xs,v[1])+1);
  for(const[k]of this.cfg.series){if(this.hidden.has(k))continue;const a=c&&c[k]||[];for(let i=i0;i<i1;i++){const y=a[i];if(y!=null){if(y<lo)lo=y;if(y>hi)hi=y}}}
  if(!isFinite(lo)){lo=-1;hi=1}if(hi-lo<1e-6){lo-=1;hi+=1}const m=(hi-lo)*.08;lo-=m;hi+=m;
  const Y=y=>p.t+(hi-y)/(hi-lo)*(H-p.t-p.b);g.strokeStyle="#262626";g.fillStyle="#9c9c9c";g.textAlign="right";g.lineWidth=1;
  const st=niceStep((hi-lo)/4);for(let y=Math.ceil(lo/st)*st;y<=hi;y+=st){g.beginPath();g.moveTo(p.l,Y(y)+.5);g.lineTo(W-p.r,Y(y)+.5);g.stroke();g.fillText(+y.toFixed(3),p.l-4,Y(y)+4)}
  if(this.cfg.guards&&S.sc&&S.sc.x){const sx=S.sc.x,gr=S.sc.guard_reason||[];g.fillStyle="#dc3c3d";
   for(let i=Math.max(0,lb(sx,v[0])),n=lb(sx,v[1]);i<n;i++){const r=gr[i];if(r&&r!==10)g.fillRect(X(sx[i])-1,H-p.b-6,2,6)}}
  this.cfg.series.forEach(([k],si)=>{if(this.hidden.has(k))return;const a=c&&c[k]||[];g.strokeStyle=COL[si];g.lineWidth=2;g.lineJoin="round";g.beginPath();let pen=false;
   const step=Math.max(1,Math.floor((i1-i0)/(W*2)));
   for(let i=i0;i<i1;i+=step){const y=a[i];if(y==null){pen=false;continue}const px=X(xs[i]),py=Y(y);pen?g.lineTo(px,py):g.moveTo(px,py);pen=true}g.stroke()})}
 drawLanes(g,X,W,H,p){const v=S.view;LANES.forEach(([k,label,table],li)=>{const src=k==="guard_reason"?S.sc:S.tc;const y=p.t+li*17;
  g.fillStyle="#efefef";g.textAlign="right";g.fillText(label,p.l-6,y+12);if(!src||!src.x)return;const xs=src.x,a=src[k]||[];
  let i=Math.max(0,lb(xs,v[0])-1);const n=Math.min(xs.length,lb(xs,v[1])+1);
  while(i<n){let j=i;while(j+1<n&&a[j+1]===a[i])j++;const x0=Math.max(p.l,X(xs[i])),x1=Math.min(W-p.r,j+1<xs.length?X(xs[j+1]):X(xs[j]));
   const val=a[i];if(val!=null&&x1>x0){const flag=k.startsWith("f_");if(!(flag&&!val)){g.fillStyle=flag?COL[0]:laneColor(val);g.fillRect(x0,y+2,Math.max(1,x1-x0-2),13);
    const t=flag?"":name(table,val);if(t&&x1-x0>g.measureText(t).width+8){g.fillStyle="#111";g.textAlign="left";g.fillText(t,x0+4,y+12)}}}i=j+1}})}}
function laneColor(v){return COL[((v%8)+8)%8]}
function lb(a,x){let lo=0,hi=a.length;while(lo<hi){const m=(lo+hi)>>1;a[m]<x?lo=m+1:hi=m}return lo}
function niceStep(r){const p=Math.pow(10,Math.floor(Math.log10(r||1))),f=r/p;return(f<1.5?1:f<3?2:f<7?5:10)*p}
function fmtT(s){if(S.mode==="live")return s.toFixed(Math.abs(s)<10?1:0)+"s";const m=Math.floor(s/60);return m?`${m}:${String((s%60).toFixed(0)).padStart(2,"0")}`:s.toFixed(1)+"s"}
function bindPointer(ch){const cv=ch.cv;let drag=null;
 cv.onwheel=e=>{if(!S.view)return;e.preventDefault();const r=cv.getBoundingClientRect(),p=ch.pad,f=(e.clientX-r.left-p.l)/(r.width-p.l-p.r),v=S.view,
  span=(v[1]-v[0])*(e.deltaY>0?1.25:0.8),c=v[0]+f*(v[1]-v[0]);S.view=[c-f*span,c+(1-f)*span];S.follow=false;drawAll()};
 cv.onpointerdown=e=>{drag={x:e.clientX,v:S.view,moved:false};cv.setPointerCapture(e.pointerId)};
 cv.onpointermove=e=>{const r=cv.getBoundingClientRect(),p=ch.pad,v=S.view;if(!v)return;const t=v[0]+(e.clientX-r.left-p.l)/(r.width-p.l-p.r)*(v[1]-v[0]);
  if(drag){const dx=e.clientX-drag.x;if(Math.abs(dx)>3)drag.moved=true;if(drag.moved){const dt=dx/(r.width-p.l-p.r)*(drag.v[1]-drag.v[0]);S.view=[drag.v[0]-dt,drag.v[1]-dt];S.follow=false;drawAll()}}
  else hover(t)};
 cv.onpointerup=e=>{const r=cv.getBoundingClientRect(),p=ch.pad,v=S.view;if(drag&&!drag.moved&&v){setCursor(v[0]+(e.clientX-r.left-p.l)/(r.width-p.l-p.r)*(v[1]-v[0]))}drag=null};
 cv.ondblclick=()=>{S.follow=true;fitView();drawAll()}}
function hover(t){for(const ch of CH){if(ch.cfg.lanes)continue;const c=S.tc;if(!c||!c.x)continue;const i=Math.min(c.x.length-1,Math.max(0,lb(c.x,t)));
 ch.lg.querySelectorAll("span").forEach(sp=>{const a=c[sp.dataset.k]||[],y=a[i];sp.querySelector("b").textContent=y==null?"-":(+y).toFixed(2)})}}
let CH=[];
function drawAll(){for(const c of CH)c.draw();updateSignals();updateScrub();if(S.mode==="replay"&&S.session)replayBar()}
function replayBar(){const R=S.stRows||[];let i=-1;if(S.cursor!=null){let lo=0,hi=R.length;while(lo<hi){const m=(lo+hi)>>1;R[m].mono_ns/1e9<=S.cursor?lo=m+1:hi=m}i=lo-1}
 renderBar(i>=0?R[i]:null,S.sessBadges,i>0?R[i-1]:null)}
function fitView(){const xs=(S.tc&&S.tc.x)||[],ss=(S.sc&&S.sc.x)||[];if(S.mode==="live"){const last=Math.max(xs[xs.length-1]||0,ss[ss.length-1]||0,S.liveNow||0);S.view=[last-60,last];return}
 const lo=S.bounds?S.bounds[0]:Math.min(xs[0]??Infinity,ss[0]??Infinity),hi=S.bounds?S.bounds[1]:Math.max(xs[xs.length-1]??-Infinity,ss[ss.length-1]??-Infinity);S.view=isFinite(lo)&&hi>lo?[lo,hi]:[0,1]}
function setCursor(t){S.cursor=t;drawAll();showVideo()}

// ---------- side panels
function updateSignals(){const c=S.tc;if(!c||!c.x||!c.x.length){$("sig").innerHTML='<tr><td class="muted">no telemetry</td></tr>';return}
 const t=S.cursor??c.x[c.x.length-1],i=Math.max(0,Math.min(c.x.length-1,lb(c.x,t+1e-9)-1)),g=k=>(c[k]||[])[i];
 const rows=[["Hybrid state",name("state",g("state"))],["Steer protocol",name("steer_proto",g("steer_proto"))],["Steer ctrl type",name("steer_ctrl_type",g("steer_ctrl_type"))],
  ["DAS autopilot",name("das_autopilot_state",g("das_autopilot_state"))],["DAS ALC / ACC",`${g("das_alc_state")} / ${g("das_acc_state")}`],["DAS AEB event",g("das_aeb_event")],
  ["EPAS EAC status / error",`${name("epas_eac_status",g("epas_eac_status"))} / ${g("epas_eac_error")}`],["EPAS hands-on level",g("epas_hands_on_level")],
  ["Gear",name("gear",g("gear"))],["Blinkers",name("blinkers",g("blinkers"))],["Blindspot",name("blindspot",g("blindspot"))],["Fused speed limit",`${g("fused_speed_limit_kph")} km/h`],
  ["v_ego / v_esp",`${fx(g("v_ego_kph"))} / ${fx(g("v_esp_kph"))} km/h`],["Pedal",g("accel_pedal_pct")==null?"SNA":g("accel_pedal_pct")+" %"],
  ["Faults",bits(g("fault_mask"),"fault_bits")||"none"],["Flags",bits(g("flags"),"tflags")||"none"]];
 $("sig").innerHTML=rows.map(([k,v])=>`<tr><th>${k}</th><td>${esc(v)}</td></tr>`).join("")}
function fx(v){return v==null?"-":(+v).toFixed(1)}
function bits(m,t){if(m==null)return"";const tb=ENUMS[t]||{};return Object.keys(tb).filter(b=>m&(1<<b)).map(b=>tb[b]).join(", ")}
function esc(s){return String(s).replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]))}
function badge(k,v,cls){return`<span class="b ${cls||""}"><span class="k">${k}</span>${esc(v)}</span>`}
function renderBar(st,extra,ps){const b=[];if(!st){$("bar").innerHTML=(S.mode==="live"?badge("Panda","DISCONNECTED / STALE","crit"):"")+(extra||"");return}
 const sc={0:"warn",1:"warn",2:"good",3:"good",4:"good",5:"crit"}[st.state];b.push(badge("State",name("state",st.state),sc));
 b.push(badge("HW",name("hw_type",st.hw_type)));b.push(badge("Steer proto",name("steer_proto",st.steer_proto)));
 const f=bits(st.fault_mask,"fault_bits");b.push(badge("Faults",f||"none",f?"crit":"good"));
 b.push(badge("Relay",st.relay_driven?"driven (split)":"released"));b.push(badge("Harness",name("harness_status",st.harness_status)));
 b.push(badge("Voltage",st.voltage_mv===0?"N/A":(st.voltage_mv/1000).toFixed(2)+" V"));b.push(badge("Uptime",fmtDur(st.uptime_s)));
 const dt=ps?(st.mono_ns-ps.mono_ns)/1e9:0;let rates=`rx ${st.can_rx_cnt.join("/")} total`;
 if(ps&&dt>0&&st.uptime_s>=ps.uptime_s){const r=k=>st[k].map((v,i)=>Math.max(0,(v-ps[k][i])/dt).toFixed(0)).join("/");rates=`rx ${r("can_rx_cnt")} · fwd ${r("can_fwd_cnt")} fps`}
 b.push(badge("CAN b0/b1/b2",rates));b.push(badge("Host rejected",st.host_rejected_cnt,st.host_rejected_cnt?"warn":""));
 b.push(badge("Mirror drops",st.rx_overflow_cnt,st.rx_overflow_cnt?"warn":""));$("bar").innerHTML=b.join("")+(extra||"")}
function fmtDur(s){const h=Math.floor(s/3600),m=Math.floor(s%3600/60);return h?`${h}h${m}m`:`${m}m${s%60}s`}
function steeringBadges(L){
 const st=L.status;
 const d=L.steering_view;
 const tx=(L.can_health||[]).map(h=>h?.total_tx_lost_cnt??"-").join("/");
 let b=tx&&L.status.hw_type===6?badge("TX error/arb",tx):"";
 if(!(st.flags&2))b+=badge("Bypass",st.harness_status?"CAN not ready":"No harness","warn");
 if(st.can_init_diag)b+=badge("CAN retry",st.can_init_rounds_mod256+" / "+st.can_init_causes.join(",")+(st.can_init_failed.length?" / failed "+st.can_init_failed.join(","):""),"warn");
 if(!d)return b+badge("Steering","No fresh 0x488");
 b+=badge("Torque",d.torque_nm.toFixed(2)+" Nm")+badge("Offset",d.offset_deg==null?"DROP":d.offset_deg.toFixed(1)+" deg");
 b+=badge("Limit",d.limit)+badge("Hands",d.hands??"-")+badge("Guard",d.guard);
 return d.recent_takeover?b+badge("Last 2s","DRIVER_OVERRIDE","warn"):b}
function videoBadge(v){if(!v)return badge("Video","recorder not running","warn");const ok=v.status==="recording";
 return badge("Video",v.status.replace(/_/g," "),ok?"good":"warn")}

// ---------- video
let vBusy=false,vWant=null;
function segAt(t){const ns=t*1e9;let best=null;for(const e of S.vidx){if(e.start_mono_ns<=ns+5e8&&ns<=e.end_mono_ns+5e8)best=e}return best}
function showVideo(){if(S.mode==="live")return;const t=S.cursor;const e=t==null?null:segAt(t);const img=$("vimg"),vid=$("vvid");
 if(!S.vidx.length){$("vmsg").textContent="No video in this session.";img.hidden=vid.hidden=true;return}
 if(!e){$("vmsg").textContent="No video at the cursor time.";return}
 const url=`/api/sessions/${S.session}/video/${encodeURIComponent(e.file)}`;$("vmsg").textContent=`${e.file} · ${e.backend} ${e.width}x${e.height}@${(+e.fps).toFixed(0)} · ${e.device}`;
 if(e.file.endsWith(".avi")){vid.hidden=true;img.hidden=false;vWant=`${url}?at_mono_ns=${Math.round(t*1e9)}`;pump()}
 else{img.hidden=true;vid.hidden=false;if(!vid.src.endsWith(url))vid.src=url;const o=(t*1e9-e.start_mono_ns)/1e9;if(Math.abs(vid.currentTime-o)>0.3)vid.currentTime=Math.max(0,o)}}
function pump(){if(vBusy||!vWant)return;const u=vWant;vWant=null;vBusy=true;const im=new Image();
 im.onload=im.onerror=()=>{if(im.complete&&im.naturalWidth)$("vimg").src=im.src;vBusy=false;pump()};im.src=u}
$("play").onclick=()=>{S.playing=!S.playing;$("play").textContent=S.playing?"Pause":"Play";$("play").classList.toggle("on",S.playing);if(S.playing){if(S.cursor==null||!S.bounds||S.cursor>=S.bounds[1])S.cursor=S.bounds?S.bounds[0]:0;S.lastF=performance.now();requestAnimationFrame(tick)}};
function tick(now){if(!S.playing||S.mode!=="replay")return;S.cursor+=(now-S.lastF)/1000;S.lastF=now;if(S.bounds&&S.cursor>=S.bounds[1]){S.cursor=S.bounds[1];$("play").click()}
 const v=S.view;if(v&&(S.cursor>v[1]||S.cursor<v[0])){const w=v[1]-v[0];S.view=[S.cursor-w*.1,S.cursor+w*.9]}drawAll();showVideo();requestAnimationFrame(tick)}
$("scrub").oninput=e=>{if(!S.bounds)return;setCursor(S.bounds[0]+(S.bounds[1]-S.bounds[0])*e.target.value/1000)};
function updateScrub(){const b=S.bounds;if(S.mode!=="replay"||!b||S.cursor==null){$("tlab").textContent="-";return}$("scrub").value=Math.round((S.cursor-b[0])/(b[1]-b[0])*1000);$("tlab").textContent=fmtT(S.cursor-S.t0)}

// ---------- live / replay
// One live poll timer, one AbortController and a generation token: a mode or session switch aborts the
// in-flight fetches and any late reply of an older generation is dropped.
let pollTimer=null,ctrl=null,GEN=0,lastLiveOkMs=0;
function newGen(){clearTimeout(pollTimer);pollTimer=null;if(ctrl)ctrl.abort();ctrl=new AbortController();return ++GEN}
async function getJSON(u,timeoutMs){const ac=new AbortController();const p=ctrl;const onA=()=>ac.abort();if(p){if(p.signal.aborted)ac.abort();else p.signal.addEventListener("abort",onA,{once:true})}const tm=timeoutMs?setTimeout(()=>ac.abort(),timeoutMs):null;try{const r=await fetch(u,{signal:ac.signal,cache:"no-store"});if(!r.ok)throw new Error(`${u}: ${r.status}`);return await r.json()}finally{if(tm)clearTimeout(tm);if(p)p.signal.removeEventListener("abort",onA)}}
function aborted(e){return e&&e.name==="AbortError"}
const driverBtn=$("driverView");
function driverDisplay(v){
 driverBtn.disabled=!v;driverBtn.setAttribute("aria-pressed",String(!!v?.enabled));
 driverBtn.textContent="Driver view: "+(!v?"--":v.enabled?"ON":"OFF");driverBtn.classList.toggle("on",!!v?.enabled);
 if(!v?.enabled)return "";
 const exit=v.last_exit;
 return badge("Hands",v.hands??"--")+badge("DAS",(v.request??"--")+" "+v.request_name)+badge("DMS",v.dms)
  +badge("Bus 1 / 3FD",v.bus1_3fd_recent==null?"--":v.bus1_3fd_recent?"recent":"not recent")
  +badge("Last coop exit",exit?exit.reason+" "+exit.age_s+"s ago":"--")}
driverBtn.onclick=async()=>{
 if(S.mode!=="live"||driverBtn.disabled)return;
 const enabled=driverBtn.getAttribute("aria-pressed")!=="true";driverBtn.disabled=true;
 try{const r=await fetch("/api/driver-view",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({enabled})});
 if(!r.ok)throw Error(r.status)}catch(e){alert("Driver view: "+e.message)}finally{driverBtn.disabled=false;pollLive(GEN)}};
let NAG=null;
function nagBtns(L){NAG=(L&&L.nag_view)||null;const v=NAG,kb=$("killNag"),sb=$("slNag");
 const unk=!v||v.kind==="unknown",lock=!!(v&&v.locked),lockLbl=(v&&v.lock_label)||"M2A LOCK";
 kb.disabled=sb.disabled=unk||lock;
 function set(btn,name,mode){let label,cls="";
  if(unk){label=name+": --"}
  else if(lock){label=lockLbl;cls="locked"}
  else if(v.pending&&v.desired===mode){label=name+": syncing";cls="pending"}
  else if(v.pending&&v.actual===mode&&v.desired==="off"){label=name+": syncing OFF";cls="pending"}
  else if(v.actual===mode){label=name+": ON";cls="on"}
  else{label=name+": OFF"}
  btn.textContent=label;btn.className=cls;
  btn.title=cls==="locked"?(lockLbl==="CFG ERROR"?"Config rejected by Panda":"M2a image: nag disabled"):cls==="pending"?"Syncing with Panda":name}
 set(kb,"KillNag","kill");set(sb,"SLNag","sl")}
function nagClick(mode){return async()=>{if(!NAG||S.mode!=="live")return;const want=NAG.mode===mode?"off":mode;
 const msg=want==="off"?"Disable Tesla nag?":"Enable Tesla "+(want==="kill"?"KillNag":"SLNag")+" — mutually exclusive?";
 if(!confirm(msg))return;
 try{const r=await fetch("/api/nag",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({mode:want})});
  if(!r.ok)throw new Error((await r.json()).error||r.status)}catch(e){alert("Nag change failed: "+e.message)}}}
$("killNag").onclick=nagClick("kill");$("slNag").onclick=nagClick("sl");
let COOP=null;
function coopBtn(L){COOP=(L&&L.coop_view)||null;const b=$("coop"),v=COOP||{label:"MODE --",kind:"unknown"};
 b.textContent="Mode: "+v.label;b.className=v.kind;b.disabled=v.kind==="locked"||v.kind==="unknown";
 b.title=v.kind==="pending"?"Syncing with Panda":v.kind==="locked"?v.label:"Coop steering mode"}
$("coop").onclick=async()=>{if(!COOP||S.mode!=="live")return;const want=!(COOP.desired??COOP.actual);
 if(!confirm(want?"Enable cooperative steering?":"Switch to pass-through only?"))return;
 try{const r=await fetch("/api/coop",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({enabled:want})});
  if(!r.ok)throw new Error((await r.json()).error||r.status);$("coop").textContent="Mode: syncing"}catch(e){alert("Mode change failed: "+e.message)}};
let ARM=null;
function armBtn(L){ARM=(L&&L.arm_view)||null;const b=$("armPolicy"),v=ARM||{label:"ARM --",kind:"unknown"};
 b.textContent="Arm: "+v.label;b.className=v.kind;b.disabled=v.kind==="locked"||v.kind==="unknown";
 b.title=v.kind==="pending"?"Syncing with Panda":v.kind==="locked"?v.label:"Relay arming: wait for OEM idle, or arm directly while AP/FSD is active (test; saved in arm_policy.json until turned off)"}
$("armPolicy").onclick=async()=>{if(!ARM||S.mode!=="live")return;const want=!(ARM.desired??ARM.actual);
 if(!confirm(want?"TEST: arm the relay directly while Autopilot/FSD is active?\nSaved in arm_policy.json and re-applied across reconnects/drives until turned off.":"Wait for OEM idle before arming?"))return;
 try{const r=await fetch("/api/arm-policy",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({enabled:want})});
  if(!r.ok)throw new Error((await r.json()).error||r.status);$("armPolicy").textContent="Arm: syncing"}catch(e){alert("Arm policy change failed: "+e.message)}};
let assistLive=null, baseline=null, dirty=false, assistSaving=false;
const picker=$("lightColor");
function showColor(){
  $("colorHex").textContent=picker.value.toUpperCase();
  for(const b of $("lightColors").querySelectorAll("button"))
    b.setAttribute("aria-pressed",b.value===picker.value);
}
for(const [name,value] of Object.entries({"红色":"#ff0000","橙色":"#ff8000","黄色":"#ffff00","淡蓝":"#a4ccff","白色":"#ffffff"})){
  const b=document.createElement("button");
  b.type="button";b.title=name;b.setAttribute("aria-label",name);b.className="swatch";
  b.value=value;b.style.background=value;
  b.onclick=()=>{picker.value=value;picker.dispatchEvent(new Event("input",{bubbles:true}))};
  $("lightColors").append(b);
}
picker.oninput=showColor;
for(const key of ["dayPct","nightPct"]){
  const pct=$(key);
  for(const sign of [-1,1]){
    const step=document.createElement("button");
    step.type="button";step.textContent=sign<0?"−5%":"+5%";
    step.onclick=()=>{
      if(sign<0)pct.stepDown();else pct.stepUp();
      pct.dispatchEvent(new Event("input",{bubbles:true}));
    };
    pct.parentElement.append(step);
  }
}
$("assistForm").oninput=()=>{dirty=true;$("changeHint").textContent="修改未保存";$("assistMsg").textContent=""};
function assistStatus(live){
  assistLive=live;
  const a=live?.assist, actual=a?.actual, state=$("assistState");
  $("assistFields").disabled=$("assistSave").disabled=!baseline||assistSaving;
  $("assistReload").disabled=assistSaving;
  $("resetSettings").hidden=!a?.reset_token;
  const bypass=live?.status?.state===0&&!live.status.relay_driven&&!(live.status.flags&4);
  $("resetSettings").disabled=assistSaving||!!resetPending||!bypass;
  $("resetSettings").title=bypass?"":"停车并进入旁路后可恢复设置";
  if(resetPending&&resetPending!==a?.reset_token){
    $("resetResult").textContent=a?.reset_gate===0?"已恢复默认设置":a?.reset_gate?"恢复请求被拒绝，请确认停车状态":"连接已变更，请检查回读";
    resetPending=null;
  }
  $("lightState").textContent=!a?.lighting_supported?"亮度与颜色可预设，需 Panda 3.3.1 或更新版本同步":
    actual?"Panda 回读 · 白天 "+actual.day_pct+"% / 夜间 "+actual.night_pct+"% / "+actual.color:"等待灯光参数回读";
  state.classList.toggle("synced",!!a?.supported&&!!actual&&!a.pending);
  if(!live) state.textContent="Panda 离线 · 支持断电保存的 Black Panda 重连时以设备配置为准";
  else if(!a?.supported) state.textContent="当前固件不支持";
  else if(!actual) state.textContent="等待 Panda 回读";
  else state.textContent=(a.pending?"待同步":"已同步")+" · Panda 盲区灯"+(actual.ambient?"开":"关")+
    " / 自动调速"+(actual.auto_speed?"开":"关")+" / "+Object.keys(actual.offsets).length+" 条规则";
  if(a?.flash_state!=null){
    const waiting=a.pending||live.coop_control?.pending||live.nag_control?.pending||assistSaving;
    if(a.flash_state||!waiting)state.textContent+=" · "+["设备当前设置已持久化","等待停车并进入旁路后写入 Flash","Flash 写入失败，断电可能丢失修改"][a.flash_state];
    if(a.flash_state)state.classList.remove("synced");
  }
  if(actual && (actual.ambient || actual.auto_speed)){
    const flags=live.status?.flags||0;
    const reason=(flags&4096)?"CAN 1 异常":!(flags&2048)?"等待 CAN 1 就绪":(flags&8192)?"调速暂停":"";
    if(!reason&&actual.auto_speed&&live.status.state===1&&!live.status.relay_driven)state.textContent+=" · 独立调速通道就绪";
    if(reason){state.textContent+=" · "+reason;state.classList.remove("synced")}
  }
}
const rows=$("assistRows");
function addRule(limit,delta){
  const tr=rows.insertRow();
  tr.innerHTML='<td><input aria-label="地图限速" type="number" min="5" max="145" step="5" required></td>'+
    '<td><button type="button" aria-label="减 5">−</button> <input aria-label="偏移量" type="number" min="-30" max="30" step="5" required> <button type="button" aria-label="加 5">＋</button></td>'+
    '<td></td><td><button type="button">删除</button></td>';
  const [l,d]=tr.querySelectorAll("input"), [minus,plus,remove]=tr.querySelectorAll("button");
  l.value=limit;d.value=delta;
  function preview(){
    const target=l.valueAsNumber+d.valueAsNumber;
    const valid=l.validity.valid&&d.validity.valid&&target>=5&&target<=145;
    tr.cells[2].textContent=valid?target:"—";
    minus.disabled=d.valueAsNumber<=-30||target<=5;
    plus.disabled=d.valueAsNumber>=30||target>=145;
  }
  tr.oninput=preview;
  minus.onclick=()=>{d.stepDown();preview();$("assistForm").oninput()};
  plus.onclick=()=>{d.stepUp();preview();$("assistForm").oninput()};
  remove.onclick=()=>{tr.remove();$("assistForm").oninput()};
  preview();
}
$("assistAdd").onclick=()=>{
  const used=new Set([...rows.rows].map(tr=>tr.querySelector("input").valueAsNumber));
  for(let limit of [30,...Array.from({length:29},(_,i)=>5*(i+1))]){
    if(!used.has(limit)){addRule(limit,0);$("assistForm").oninput();return}
  }
  $("assistMsg").textContent="已添加所有限速";
};
function savedSettings(conf){
  const rules=Object.entries(conf.offsets).map(([l,d])=>l+(d<0?"":"+")+d+" → "+(+l+d));
  $("savedRules").textContent="主机记录 "+rules.length+" 条规则"+(rules.length?" · "+rules.join("， "):"");
  if(assistSaving||JSON.stringify(conf)===baseline)return;
  if(dirty){
    $("changeHint").textContent="设备配置已更新，保留了未保存修改";
    return;
  }
  baseline=JSON.stringify(conf);
  $("ambient").checked=conf.ambient;$("autoSpeed").checked=conf.auto_speed;
  $("dayPct").value=conf.day_pct;$("nightPct").value=conf.night_pct;
  picker.value=conf.color;showColor();
  rows.replaceChildren();
  for(const [limit,offset] of Object.entries(conf.offsets))addRule(limit,offset);
  $("changeHint").textContent=$("assistMsg").textContent="";
  assistStatus(assistLive);
}
async function reloadAssist(force){
  try{
    const conf=await getJSON("/api/assist");
    if(force&&dirty&&!confirm("放弃未保存修改，重新读取设备配置？"))return;
    if(force){dirty=false;baseline=null}
    savedSettings(conf);
  }catch(e){$("assistMsg").textContent="读取失败 "+e.message}
}
$("assistReload").onclick=()=>reloadAssist(true);
let resetPending=null;
$("resetSettings").onclick=async()=>{
  const token=assistLive?.assist?.reset_token;
  if(!token||!confirm("恢复当前 Panda 的混控、提醒模式、速度编排和氛围灯出厂设置？未保存的修改将丢失。"))return;
  $("resetSettings").disabled=true;
  try{
    const res=await fetch("/api/reset-settings",{method:"POST",headers:{"Content-Type":"application/json"},
      body:JSON.stringify({reset_token:token})});
    if(!res.ok)throw new Error((await res.json()).error);
    dirty=false;baseline=null;resetPending=token;
    $("resetResult").textContent="等待 Panda 确认";
  }catch(e){$("resetResult").textContent=e.message}
};
$("assist").ontoggle=()=>{if($("assist").open)reloadAssist(false)};
$("assistForm").onsubmit=async e=>{
  e.preventDefault();
  if($("assistSave").disabled)return;
  const offsets={},msg=$("assistMsg");
  for(const tr of rows.rows){
    const [limit,offset]=[...tr.querySelectorAll("input")].map(el=>el.valueAsNumber);
    if(limit in offsets){msg.textContent="重复限速 "+limit;return}
    if(limit+offset<5||limit+offset>145){msg.textContent="目标须在 5 至 145 之间";return}
    offsets[limit]=offset;
  }
  const config={ambient:$("ambient").checked,auto_speed:$("autoSpeed").checked,offsets,
    day_pct:$("dayPct").valueAsNumber,night_pct:$("nightPct").valueAsNumber,color:picker.value.toUpperCase()};
  if(config.auto_speed&&!rows.rows.length){msg.textContent="请先添加限速";return}
  if(config.auto_speed&&!confirm("保存自动调速设置？同步后仅在 FSD 激活且巡航有效时按匹配规则调整设定车速。"))return;
  assistSaving=true;assistStatus(assistLive);
  try{
    const current=await getJSON("/api/assist");
    if(JSON.stringify(current)!==baseline&&!confirm("设备设置已更新。要用当前表单覆盖设备设置吗？"))return;
    const res=await fetch("/api/assist",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(config)});
    if(!res.ok)throw new Error((await res.json()).error);
    dirty=false;assistSaving=false;baseline=null;savedSettings(config);
    if(assistLive?.assist?.reset_token)assistLive={...assistLive,assist:{...assistLive.assist,pending:true}};
    msg.textContent=assistLive?.assist?.supported?"已提交，请检查 Panda 回读和写入状态":"已记录主机预设";
  }catch(e){msg.textContent="保存失败 "+e.message}
  finally{assistSaving=false;assistStatus(assistLive)}
};
function showStale(L){assistStatus(null);driverDisplay(L&&L.driver_view);coopBtn(null);armBtn(null);nagBtns(L);lastLiveOkMs=0;S.liveT=[];S.liveS=[];S.tc=S.sc=null;S.prevSt=S.barPrev=null;document.body.classList.add("stale");
 $("sig").innerHTML='<tr><td class="muted">DISCONNECTED / STALE: no live Panda data</td></tr>';$("can").innerHTML="";
 renderBar(null,videoBadge(L&&L.video));drawAll()}
function merge(buf,rows,keep){const last=buf.length?buf[buf.length-1].mono_ns:-1;for(const r of rows||[])if(r.mono_ns>last)buf.push(r);
 const cut=(buf.length?buf[buf.length-1].mono_ns:0)-keep*1e9;while(buf.length&&buf[0].mono_ns<cut)buf.shift()}
setInterval(()=>{if(S.mode==="live"&&lastLiveOkMs>0&&Date.now()-lastLiveOkMs>3500){showStale(null);renderBar(null,badge("Web API","live feed stalled","crit"))}},1000);
async function pollLive(g){if(S.mode!=="live"||g!==GEN)return;try{const L=await getJSON("/api/live",2500);if(S.mode!=="live"||g!==GEN)return;
  if($("assist").open && L.assist_saved)savedSettings(L.assist_saved);
  assistStatus(L);coopBtn(L);armBtn(L);nagBtns(L);if(!L.connected||L.stale||!L.status){showStale(L);liveVideo(L.video);return}
  lastLiveOkMs=Date.now();document.body.classList.remove("stale");
  if(settingsPage){
   $("bar").textContent="USB 已连接 · "+L.info.fw_version+" · "+(L.status.state===0?"旁路":L.status.state_name);
   return;
 }
 merge(S.liveT,L.telemetry,60);merge(S.liveS,L.steer_events,60);S.tc=rowsToCols(S.liveT);derive(S.tc);S.sc=rowsToCols(S.liveS);derive(S.sc);
  S.liveNow=L.mono_ns/1e9;S.t0=S.liveNow;S.cursor=null;if(S.follow!==false)fitView();
  if(!S.prevSt||L.status.mono_ns!==S.prevSt.mono_ns){S.barPrev=S.prevSt;S.prevSt=L.status}renderBar(L.status,driverDisplay(L.driver_view)+steeringBadges(L)+videoBadge(L.video),S.barPrev);
  liveVideo(L.video);liveCan(L.can_summary);drawAll()}catch(e){if(g!==GEN)return;if(aborted(e)&&ctrl&&ctrl.signal.aborted)return;showStale(null);renderBar(null,badge("Web API",aborted(e)?"request timed out":e.message,"crit"))}
 finally{if(g===GEN&&S.mode==="live"){clearTimeout(pollTimer);pollTimer=setTimeout(()=>pollLive(g),1000)}}}
function liveVideo(v){const img=$("vimg");$("vvid").hidden=true;
 if(v&&v.status==="recording"){img.hidden=false;vWant="/api/live_frame?_="+Date.now();pump();$("vmsg").textContent=`${v.backend} ${v.device||""} → ${v.file||""}`}
 else{img.hidden=true;$("vmsg").textContent=v?`Recorder: ${v.status}${v.detail?"\n"+v.detail:""}${v.nodes&&v.nodes.length?"\nV4L2 nodes: "+v.nodes.map(n=>`${n.node} (${n.name})`).join(", "):""}`:"Video recorder is not running."}}
function liveCan(cs){if(!cs){$("can").innerHTML="";return}const m=(cs.messages||[]).slice().sort((a,b)=>b.hz-a.hz).slice(0,40);
 $("can").innerHTML="<tr><th>Bus</th><th>Addr</th><th>Hz</th><th>Count</th><th>Data</th></tr>"+m.map(r=>`<tr><td>${r.bus}</td><td>0x${r.addr.toString(16).toUpperCase()}</td><td>${r.hz}</td><td>${r.count}</td><td>${r.data}</td></tr>`).join("")}
async function loadSessions(g){const list=await getJSON("/api/sessions");if(g!==GEN)return;const sel=$("sess");
 sel.innerHTML=list.length?list.map(s=>`<option value="${s.id}">${s.id}${s.active?" (recording)":""} · ${s.kind} · ${s.duration_s?s.duration_s.toFixed(0)+"s":"?"} · ${s.telemetry_rows} telem · ${s.video_clips} clips</option>`).join(""):"<option value=''>no sessions</option>";
 S.sessions=list;if(list.length)openSession(list[0].id)}
async function openSession(id){if(!id)return;const g=newGen();S.session=id;const meta=(S.sessions||[]).find(s=>s.id===id)||{};
 let t,s,v,st;try{[t,s,v,st]=await Promise.all([getJSON(`/api/sessions/${id}/telemetry`),getJSON(`/api/sessions/${id}/steer_events?max_points=5000`),getJSON(`/api/sessions/${id}/video_index`),getJSON(`/api/sessions/${id}/status`)])}
 catch(e){if(!aborted(e)&&g===GEN)renderBar(null,badge("Web API",e.message,"crit"));return}
 if(g!==GEN||S.mode!=="replay"||S.session!==id)return;
 S.stRows=st;
 S.tc=t.columns;derive(S.tc);S.sc=s.columns;derive(S.sc);S.vidx=v;S.t0=(meta.start_mono_ns||0)/1e9;
 S.bounds=meta.start_mono_ns&&meta.end_mono_ns?[meta.start_mono_ns/1e9,meta.end_mono_ns/1e9]:null;fitView();if(!S.bounds)S.bounds=S.view.slice();
 S.cursor=S.bounds[0];
 S.sessBadges=badge("Session",id)+badge("Firmware",meta.fw_version||"-")+badge("Telemetry rows",t.rows)+badge("Steer events",s.rows)+badge("Video clips",v.length);
 drawAll();showVideo()}
function setMode(m){$("assist").hidden=m!=="live";assistStatus(null);driverDisplay(null);coopBtn(null);armBtn(null);nagBtns(null);const g=newGen();document.body.classList.remove("stale");S.mode=m;S.playing=false;$("play").textContent="Play";$("mLive").classList.toggle("on",m==="live");$("mReplay").classList.toggle("on",m==="replay");
 $("sess").hidden=m!=="replay";$("cancard").hidden=m!=="live";$("ctl").style.display=m==="replay"?"flex":"none";S.follow=true;S.tc=S.sc=null;S.vidx=[];
 if(m==="live"){S.liveT=[];S.liveS=[];pollLive(g)}else loadSessions(g).catch(e=>{if(!aborted(e)&&g===GEN)renderBar(null,badge("Web API",e.message,"crit"))})}
$("mLive").onclick=()=>setMode("live");$("mReplay").onclick=()=>setMode("replay");$("sess").onchange=e=>openSession(e.target.value);
addEventListener("resize",drawAll);
if(settingsPage){
  document.body.classList.add("settings");
  document.documentElement.lang="zh-CN";
  document.title=document.querySelector("h1").textContent="Black Panda 设置";
  $("assist").open=true;
  setMode("live");
}else (async()=>{try{ENUMS=(await getJSON("/api/meta")).enums}catch(e){}CH=CHARTS.map(c=>new Chart(c));CH.push(new Chart({title:"Detected ADAS / vehicle state (lanes)",lanes:true}));setMode(location.hash==="#replay"?"replay":"live")})();
</script></body></html>
"""

if __name__ == "__main__":
  sys.exit(main())
