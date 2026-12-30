"""Headless Panda monitor + session logger for the C3/C3X 845 (Python 3 stdlib only).

  python3 -m host.monitor_daemon [--data-dir /data/fsd-hybrid] [--transport auto|usb|spi] [--uid UID]
      [--host 127.0.0.1] [--port 8088 | --no-http] [--min-free-mb 1024] [--alive-ping]

Per Panda connection it records <data-dir>/sessions/<YYYYMMDD_HHMMSS>/:
  can.canlog          FSDCANL1 + "<IBHB8s" records (ts_us = CLOCK_MONOTONIC us mod 2^32), replayable
                      with tools/rlog_replay.py (classic standard-ID received frames only)
  telemetry.csv       10 Hz FsdTelemetryV1 (mono_ns, wall_ns, all fields)
  steer_events.csv    50 Hz FsdSteerEventV1 (mono_ns, wall_ns, all fields)
  status.jsonl        2 Hz FsdFwStatusV1 and per-bus CAN health snapshots
  session.json        metadata + clock anchor
The Panda never depends on this process: a crash, restart or unplug changes nothing on the CAN side.
The monitor syncs coop_control.json and nag_control.json through the firmware's 0xA6 runtime gate,
and the arm_policy.json test option through 0xA7.
"""

import argparse
import csv
import json
import math
import os
import secrets
import signal
import struct
import sys
import threading
import time
from collections import deque
from pathlib import Path

from host import common, protocol
from host import panda_client as pc

CANLOG_MAGIC = b"FSDCANL1"  # tools/rlog_replay.py
CANLOG_REC = struct.Struct("<IBHB8s")
U32 = 0xFFFFFFFF

STATUS_PERIOD_S = 0.5
TELEM_PERIOD_S = 0.1
STEER_PERIOD_S = 0.02
PING_PERIOD_S = 1.0
LIVE_WRITE_PERIOD_S = 0.5
META_PERIOD_S = 10.0
QUOTA_PERIOD_S = 30.0
LIVE_TELEM_S = 60
LIVE_FILE_TELEM = 100   # last 10 s of telemetry in the live file
LIVE_FILE_STEER = 100   # last 2 s of steer events in the live file
MAX_CAN_ADDRS = 256
DRIVER_SOURCES = {(0, 0x370): "epas", (2, 0x39B): "das", (1, 0x3FD): "bus1_3fd"}
FLAG_COOP_ENABLED = 1 << 3
FLAG_MAINT_UNLOCKED = 1 << 4
FLAG_ASSIST_SAVE_READY = 1 << 14
FLAG_NAG_KILL = 1 << 8
FLAG_NAG_SL = 1 << 9
FLAG_ARM_WHILE_AP = 1 << 10
NAG_MODE_INT = {"off": 0, "kill": 1, "sl": 2}


def coop_idle(rec=None):
  rec = rec or {}
  return {"desired": rec.get("desired_coop"), "actual": None, "pending": False, "maint_unlocked": None,
          "last_gate": None, "last_gate_name": None, "updated_wall_s": rec.get("updated_wall_s"),
          "source": rec.get("source")}


def nag_idle(rec=None):
  rec = rec or {}
  return {"desired": rec.get("desired_nag"), "actual": None, "pending": False, "maint_unlocked": None,
          "last_gate": None, "last_gate_name": None, "updated_wall_s": rec.get("updated_wall_s"),
          "source": rec.get("source")}


def arm_idle(rec=None):
  rec = rec or {}
  return {"desired": rec.get("arm_while_ap_active"), "actual": None, "pending": False, "supported": True,
          "last_gate": None, "last_gate_name": None, "updated_wall_s": rec.get("updated_wall_s"),
          "source": rec.get("source")}


def nag_actual(flags):
  if flags & FLAG_NAG_KILL:
    return "kill"
  if flags & FLAG_NAG_SL:
    return "sl"
  return "off"


def clock():
  return time.monotonic_ns(), time.time_ns()


def _clean(v):
  return None if isinstance(v, float) and not math.isfinite(v) else v


class SessionWriter:
  def __init__(self, data_dir, meta, now):
    root = Path(data_dir) / common.SESSIONS_DIR
    root.mkdir(parents=True, exist_ok=True)
    self.id = common.session_id_now(root)
    self.dir = root / self.id
    self.dir.mkdir()
    self.active = common.ActiveMarker(self.dir, "monitor")  # pins the directory against pruning
    mono, wall = now
    self.meta = dict(meta, id=self.id, start_mono_ns=mono, start_wall_ns=wall, end_mono_ns=mono,
                     end_wall_ns=wall, counts={"can": 0, "can_skipped": 0, "telemetry": 0, "steer_events": 0,
                                               "status": 0})
    self.can = open(self.dir / "can.canlog", "wb")
    self.can.write(CANLOG_MAGIC)
    self._tf = open(self.dir / "telemetry.csv", "w", newline="")
    self.telem = csv.writer(self._tf)
    self.telem.writerow(["mono_ns", "wall_ns"] + protocol.TELEMETRY_CSV_FIELDS)
    self._sf = open(self.dir / "steer_events.csv", "w", newline="")
    self.steer = csv.writer(self._sf)
    self.steer.writerow(["mono_ns", "wall_ns"] + protocol.STEER_EVENT_CSV_FIELDS)
    self.status = open(self.dir / "status.jsonl", "w")
    self.write_meta()
    tmp = Path(data_dir) / f".{common.ACTIVE_SESSION_FILE}.tmp"
    tmp.write_text(self.id)
    os.replace(tmp, Path(data_dir) / common.ACTIVE_SESSION_FILE)
    self.data_dir = Path(data_dir)

  def write_meta(self):
    common.atomic_write_json(self.dir / "session.json", self.meta)

  def add_can(self, mono_ns, f):
    if f.extended or f.returned or f.fd or len(f.data) > 8 or f.addr > 0x7FF:
      self.meta["counts"]["can_skipped"] += 1  # not representable in FSDCANL1 (classic standard RX only)
      return
    self.can.write(CANLOG_REC.pack((mono_ns // 1000) & U32, f.bus, f.addr, len(f.data), f.data.ljust(8, b"\0")))
    self.meta["counts"]["can"] += 1

  def add_telemetry(self, now, t):
    self.telem.writerow([now[0], now[1]] + [t[k] for k in protocol.TELEMETRY_CSV_FIELDS])
    self.meta["counts"]["telemetry"] += 1

  def add_steer(self, now, e):
    self.steer.writerow([now[0], now[1]] + [e[k] for k in protocol.STEER_EVENT_CSV_FIELDS])
    self.meta["counts"]["steer_events"] += 1

  def add_status(self, now, st):
    self.status.write(json.dumps(dict(st, mono_ns=now[0], wall_ns=now[1]), allow_nan=False) + "\n")
    self.meta["counts"]["status"] += 1

  def flush(self, now):
    for f in (self.can, self._tf, self._sf, self.status):
      f.flush()
    self.meta["end_mono_ns"], self.meta["end_wall_ns"] = now
    self.write_meta()

  def close(self, now):
    try:
      self.flush(now)
      for f in (self.can, self._tf, self._sf, self.status):
        f.close()
    finally:
      self.active.release()
    active = self.data_dir / common.ACTIVE_SESSION_FILE
    try:
      if active.read_text().strip() == self.id:
        active.unlink()
    except OSError:
      pass


class LiveState:
  """Thread-safe rolling view for the web UI: last 60 s of telemetry and steer events, latest
  status and a per-(bus, addr) CAN summary."""

  def __init__(self):
    self.lock = threading.Lock()
    self.telemetry = deque(maxlen=LIVE_TELEM_S * 10)
    self.steer = deque(maxlen=LIVE_TELEM_S * 50)
    self.status = None
    self.can_health = None
    self.info = {}
    self.connected = False
    self.disconnected_at_mono_ns = None
    self.session = None
    self.errors = {"protocol": 0, "transport": 0, "can_checksum": 0}
    self.can = {}       # (bus, addr) -> [count, last_mono_ns, data_hex, hz]
    self.can_total = [0, 0, 0]
    self.coop_control = coop_idle()
    self.nag_control = nag_idle()
    self.arm_control = arm_idle()
    self.assist = {"actual": None, "supported": False, "pending": False}
    self.driver_seen = {}
    self.last_coop_exit = None

  def add_can(self, mono_ns, f):
    if f.bus < 3:
      self.can_total[f.bus] += 1
    key = (f.bus, f.addr)
    # The general CAN table can fill before the first low-frequency DAS frame.
    if key in DRIVER_SOURCES and len(f.data) == 8 and not (f.returned or f.rejected or f.extended or f.fd):
      self.driver_seen[DRIVER_SOURCES[key]] = mono_ns
    e = self.can.get(key)
    if e is None:
      if len(self.can) >= MAX_CAN_ADDRS:
        return
      self.can[key] = e = [0, mono_ns, "", 0.0]
    dt = (mono_ns - e[1]) / 1e9
    if e[0] and dt > 0:
      e[3] = 0.9 * e[3] + 0.1 / dt if e[3] else 1.0 / dt
    e[0] += 1
    e[1] = mono_ns
    e[2] = f.data.hex()

  def mark_disconnected(self, mono_ns):
    """Drop every live value of the lost link, so nothing stale can look healthy. Call with lock held."""
    self.connected = False
    self.disconnected_at_mono_ns = mono_ns
    self.session = None
    self.status = None
    self.can_health = None
    self.telemetry.clear()
    self.steer.clear()
    self.driver_seen.clear()
    self.last_coop_exit = None
    self.can = {}
    self.can_total = [0, 0, 0]
    cc = self.coop_control
    self.coop_control = coop_idle({"desired_coop": cc["desired"], "updated_wall_s": cc["updated_wall_s"],
                                   "source": cc["source"]})
    nc = self.nag_control
    self.nag_control = nag_idle({"desired_nag": nc["desired"], "updated_wall_s": nc["updated_wall_s"],
                                 "source": nc["source"]})
    self.assist = {"actual": None, "supported": False, "pending": False}
    ac = self.arm_control
    self.arm_control = arm_idle({"arm_while_ap_active": ac["desired"], "updated_wall_s": ac["updated_wall_s"],
                                 "source": ac["source"]})

  def snapshot(self, telem_n=None, steer_n=None):
    with self.lock:
      telem = list(self.telemetry)[-telem_n:] if telem_n else list(self.telemetry)
      steer = list(self.steer)[-steer_n:] if steer_n else list(self.steer)
      can = [{"bus": b, "addr": a, "count": e[0], "hz": round(e[3], 1), "data": e[2]}
             for (b, a), e in sorted(self.can.items())]
      mono, wall = time.monotonic_ns(), time.time_ns()
      return {"connected": self.connected, "stale": False, "info": dict(self.info), "session": self.session,
              "status": self.status if self.connected else None, "telemetry": telem, "steer_events": steer,
              "can_health": self.can_health if self.connected else None,
              "errors": dict(self.errors), "can_summary": {"rx_total": list(self.can_total), "messages": can},
              "disconnected_at_mono_ns": self.disconnected_at_mono_ns, "mono_ns": mono, "wall_ns": wall,
              "snapshot_mono_ns": mono, "snapshot_wall_s": wall / 1e9,
              "driver_seen": dict(self.driver_seen), "last_coop_exit": self.last_coop_exit,
              "coop_control": dict(self.coop_control), "nag_control": dict(self.nag_control),
              "arm_control": dict(self.arm_control), "assist": dict(self.assist)}


class MonitorDaemon:
  def __init__(self, data_dir, transport="auto", open_fn=None, min_free_mb=1024, alive_ping=False,
               clock_fn=clock, log=print, uid=None, settings_only=False):
    self.data_dir = Path(data_dir)
    self.data_dir.mkdir(parents=True, exist_ok=True)
    self.open_fn = open_fn or (lambda: pc.open_transport(transport, (pc.APP_PID,), uid))
    self.settings_only = settings_only
    self.min_free_mb = min_free_mb
    self.alive_ping = alive_ping
    self.clock = clock_fn
    self.log = log
    self.live = LiveState()
    self.live_path = common.live_state_path(self.data_dir)
    self.client = None
    self.session = None
    self.parser = protocol.CanStreamParser()
    self.next = {}
    self.bad_records = 0
    self.coop_latched = None  # (request key, gate) the firmware refused for good on this link
    self.nag_latched = None   # same, for nag_control
    self.arm_latched = None   # same, for arm_policy (0xA7)
    self.arm_supported = True  # set False per connection when firmware lacks 0xA7
    self.arm_clear_pending = False  # retry clearing rejected arm_policy.json after OSError

  # ---- connection
  def connect(self):
    self.client = pc.PandaMonitorClient(self.open_fn())
    c = self.client
    if not self.settings_only:
      c.reset_mirror()  # start the mirror stream on a record boundary
    self.parser.reset()
    info = {"hw_type": c.get_hw_type(), "fw_version": c.get_version(), "uid": c.get_uid(),
            "transport": c.transport_kind}
    info["hw_name"] = protocol.HW_TYPE_NAMES.get(info["hw_type"], str(info["hw_type"]))
    now = self.clock()
    panda_ts = c.get_micros()
    if not self.settings_only and self._quota_ok():
      try:
        self.session = SessionWriter(self.data_dir, dict(info, panda_ts_us=panda_ts), now)
      except OSError as e:
        self.log(f"monitor: cannot start session: {e}")
    with self.live.lock:
      self.live.info, self.live.connected = info, True
      self.live.disconnected_at_mono_ns = None
      self.live.session = self.session.id if self.session else None
    self.next = {"quota": now[0] / 1e9 + QUOTA_PERIOD_S}  # connect() just checked it
    self.bad_records = 0
    self.coop_latched = None
    self.nag_latched = None
    self.arm_latched = None
    self.assist_supported = protocol.fw_supports_assist(info["fw_version"])
    self.lighting_supported = protocol.fw_supports_assist(info["fw_version"], minimum=(3, 1))
    self.assist_refused = None
    persistent = info["hw_type"] == 3 and protocol.fw_supports_assist(info["fw_version"], minimum=(4, 8))
    self.reset_token = secrets.token_hex(16) if persistent else None
    self.reset_gate = None
    self.arm_supported = protocol.fw_supports_arm_policy(info["fw_version"])
    self.arm_clear_pending = not self.arm_supported
    self.log(f"monitor: connected {info} session={self.live.session}")

  def disconnect(self):
    if self.session:
      try:
        self.session.close(self.clock())
      except OSError:
        pass
      self.session = None
    if self.client:
      try:
        self.client.close()
      except Exception:  # noqa: BLE001 - a dead link may fail any way
        pass
      self.client = None
    with self.live.lock:
      self.live.mark_disconnected(time.monotonic_ns())

  def _quota_ok(self):
    keep = [self.session.dir] if self.session else []
    try:
      common.prune_oldest(self.data_dir, self.min_free_mb, keep=keep, log=self.log)
      free = common.free_mb(self.data_dir)
    except OSError as e:
      self.log(f"monitor: quota check failed: {e}")
      return False
    if free < self.min_free_mb / 4:
      self.log(f"monitor: only {free:.0f} MB free, not recording")
      return False
    return True

  def _due(self, name, now_s, period):
    if now_s >= self.next.get(name, 0.0):
      self.next[name] = now_s + period
      return True
    return False

  def _session_call(self, fn, *args):
    if self.session:
      try:
        fn(*args)
      except OSError as e:  # disk full or removed: keep monitoring, stop recording
        self.log(f"monitor: session write failed, recording stopped: {e}")
        try:
          self.session.close(self.clock())
        except (OSError, ValueError):  # ValueError: a file already closed by the failing call
          pass
        self.session = None
        with self.live.lock:
          self.live.session = None

  def _record_error(self):
    self.bad_records += 1
    with self.live.lock:
      self.live.errors["protocol"] += 1
    if self.bad_records > 50:
      raise pc.TransportError("too many corrupt records")

  # ---- one scheduler step (called every few ms)
  def step(self):
    c, live = self.client, self.live
    now = self.clock()
    now_s = now[0] / 1e9

    if self.settings_only:
      st = self._sync_config(c, protocol.describe_status(c.get_status()))
      with live.lock:
        live.status = dict(st, mono_ns=now[0], wall_ns=now[1])
      return

    # CAN mirror: drain until a short read (bounded per step)
    for _ in range(8):
      chunk = c.read_can_mirror()
      if chunk:
        frames = self.parser.feed(chunk)
        mono = self.clock()[0]
        with live.lock:
          for f in frames:
            live.add_can(mono, f)
        for f in frames:
          self._session_call(self.session and self.session.add_can, mono, f)
        if self.parser.needs_reset:
          with live.lock:
            live.errors["can_checksum"] += 1
          c.reset_mirror()
          self.parser.reset()
      if len(chunk) < 1024:
        break

    if self._due("steer", now_s, STEER_PERIOD_S):
      for _ in range(64):
        try:
          e = c.pop_steer_event()
        except protocol.ProtocolError:
          self._record_error()
          continue
        if e is None:
          break
        t = self.clock()
        row = dict(e, mono_ns=t[0], wall_ns=t[1])
        with live.lock:
          if live.steer and live.steer[-1]["state"] in (3, 4) and e["state"] not in (3, 4):
            if ((e["seq"] - live.steer[-1]["seq"]) & 0xFFFFFFFF) == 1:
              reason = protocol.GUARD_NAMES.get(e["guard_reason"], "UNKNOWN") if e["guard_reason"] else "RETURNED"
              live.last_coop_exit = {"mono_ns": t[0], "reason": reason}
          live.steer.append(row)
        self._session_call(self.session and self.session.add_steer, t, e)

    if self._due("telemetry", now_s, TELEM_PERIOD_S):
      for _ in range(16):
        try:
          tm = c.pop_telemetry()
        except protocol.ProtocolError:
          self._record_error()
          continue
        if tm is None:
          break
        t = self.clock()
        row = {k: _clean(v) for k, v in tm.items()}
        row.update(mono_ns=t[0], wall_ns=t[1])
        with live.lock:
          live.telemetry.append(row)
        self._session_call(self.session and self.session.add_telemetry, t, tm)

    if self._due("status", now_s, STATUS_PERIOD_S):
      try:
        st = protocol.describe_status(c.get_status())
      except protocol.ProtocolError:
        self._record_error()
      else:
        health = []
        for bus in range(3):
          try:
            health.append(c.get_can_health(bus))
          except protocol.ProtocolError:
            self._record_error()
            health.append(None)
        st = self._sync_config(c, st)
        t = self.clock()
        with live.lock:
          prev = live.status
          if prev and prev.get("state") in (3, 4) and st.get("state") in (0, 5):
            # Fault / bypass exit with no steer event emitted: still record why coop dropped.
            faults = st.get("faults") or []
            live.last_coop_exit = {"mono_ns": t[0], "reason": faults[0] if faults else "BYPASS"}
          live.status = dict(st, mono_ns=t[0], wall_ns=t[1])
          live.can_health = health
        self._session_call(self.session and self.session.add_status, t, dict(st, can_health=health))

    if self.alive_ping and self._due("ping", now_s, PING_PERIOD_S):
      c.send_alive_ping()

    if self._due("live", now_s, LIVE_WRITE_PERIOD_S):
      self.write_live()
    if self._due("meta", now_s, META_PERIOD_S):
      self._session_call(self.session and self.session.flush, now)
    if self._due("quota", now_s, QUOTA_PERIOD_S):
      if not self._quota_ok() and self.session:
        try:
          self.session.close(now)
        except (OSError, ValueError):
          pass
        self.session = None
        with live.lock:
          live.session = None

  def _sync_config(self, c, st):
    """Sync mode changes in one 0xA6 request and refresh status on success.
    Gate 2/3 latches per request key until a new request or reconnect."""
    adopt = self.reset_token and self.live.assist["actual"] is None
    if self.reset_token and common.read_json(self.data_dir / common.RESET_SETTINGS_FILE) == self.reset_token:
      # One request per token, never replayed on reconnect or with another Panda.
      self.reset_token = secrets.token_hex(16)
      self.reset_gate = c.reset_settings()
      if self.reset_gate == 0:
        st = protocol.describe_status(c.get_status())
        adopt = True
    cc = coop_idle(common.read_coop_control(self.data_dir))
    nc = nag_idle(common.read_nag_control(self.data_dir))
    ac = arm_idle(common.read_arm_policy(self.data_dir))

    def refresh(status):
      cc["actual"] = bool(status["flags"] & FLAG_COOP_ENABLED)
      nc["actual"] = nag_actual(status["flags"])
      ac["actual"] = bool(status["flags"] & FLAG_ARM_WHILE_AP)
      cc["maint_unlocked"] = nc["maint_unlocked"] = bool(status["flags"] & FLAG_MAINT_UNLOCKED)
    refresh(st)

    # A Black Panda owns its persisted settings. Only a subsequent host edit is a command.
    if self.reset_token:
      if (adopt or cc["actual"] != self.live.coop_control["actual"]) and cc["desired"] != cc["actual"]:
        rec = common.write_coop_control(self.data_dir, cc["actual"], "panda")
        cc.update(desired=cc["actual"], source="panda", updated_wall_s=rec["updated_wall_s"])
      if (adopt or nc["actual"] != self.live.nag_control["actual"]) and nc["desired"] != nc["actual"]:
        rec = common.write_nag_control(self.data_dir, nc["actual"], "panda")
        nc.update(desired=nc["actual"], source="panda", updated_wall_s=rec["updated_wall_s"])

    coop_change = cc["desired"] is not None and cc["desired"] != cc["actual"]
    nag_change = nc["desired"] is not None and nc["desired"] != nc["actual"]
    if coop_change or nag_change:
      coop_key = (cc["desired"], cc["updated_wall_s"])
      nag_key = (nc["desired"], nc["updated_wall_s"])
      coop_gate = nag_gate = None
      coop_latched = coop_change and self.coop_latched is not None and self.coop_latched[0] == coop_key
      nag_latched = nag_change and self.nag_latched is not None and self.nag_latched[0] == nag_key
      if coop_latched:
        coop_gate = self.coop_latched[1]
      if nag_latched:
        nag_gate = self.nag_latched[1]

      updates = {}
      if coop_change and not coop_latched:
        updates["enabled"] = 1 if cc["desired"] else 0
      if nag_change and not nag_latched:
        updates["nag_mode"] = NAG_MODE_INT[nc["desired"]]

      if updates:
        try:
          gate = pc.set_runtime_modes(c._t, **updates)
        except protocol.ProtocolError:
          self._record_error()
          gate = None
        self.log(f"monitor: config {updates}: gate {gate}")
        if "enabled" in updates:
          coop_gate = gate
        if "nag_mode" in updates:
          nag_gate = gate
        if gate == 0:
          try:
            st = protocol.describe_status(c.get_status())
          except protocol.ProtocolError:
            self._record_error()
          refresh(st)
        elif gate in (2, 3):  # permanent for this request: no retry loop
          if "enabled" in updates:
            self.coop_latched = (coop_key, gate)
          if "nag_mode" in updates:
            self.nag_latched = (nag_key, gate)

      if coop_change:
        cc["last_gate"] = coop_gate
        cc["last_gate_name"] = protocol.GATE_NAMES.get(coop_gate) if coop_gate is not None else None
        cc["pending"] = cc["desired"] != cc["actual"]
      if nag_change:
        nc["last_gate"] = nag_gate
        nc["last_gate_name"] = protocol.GATE_NAMES.get(nag_gate) if nag_gate is not None else None
        nc["pending"] = nc["desired"] != nc["actual"]

    ac["supported"] = self.arm_supported
    if self.arm_supported and ac["desired"] is not None and ac["desired"] != ac["actual"]:
      arm_key = (ac["desired"], ac["updated_wall_s"])
      if self.arm_latched is not None and self.arm_latched[0] == arm_key:
        gate = self.arm_latched[1]
      else:
        try:
          gate = pc.set_arm_policy(c._t, ac["desired"])
        except protocol.ProtocolError:
          self._record_error()
          gate = -1
        if gate is None:
          self.arm_supported = False
          ac["supported"] = False
          if ac["desired"]:
            self.arm_clear_pending = True
          self.log("monitor: arm_while_ap_active (0xA7) unsupported by firmware; disabling toggle")
        else:
          self.log(f"monitor: arm_while_ap_active {ac['desired']}: gate {gate if gate >= 0 else None}")
          if gate == 0:
            try:
              st = protocol.describe_status(c.get_status())
            except protocol.ProtocolError:
              self._record_error()
            refresh(st)
          elif gate in (2, 3):  # permanent for this request: no retry loop
            self.arm_latched = (arm_key, gate)
      if self.arm_supported:
        ac["last_gate"] = gate if gate is not None and gate >= 0 else None
        ac["last_gate_name"] = protocol.GATE_NAMES.get(ac["last_gate"]) if ac["last_gate"] is not None else None
        ac["pending"] = ac["desired"] != ac["actual"]
    if self.arm_clear_pending:
      if not ac["desired"]:
        self.arm_clear_pending = False
      else:
        try:
          common.write_arm_policy(self.data_dir, False, "unsupported_fw")
        except OSError as e:
          self.log(f"monitor: failed to clear unsupported arm_policy.json: {e}")
          ac["clear_error"] = str(e)
        else:
          self.arm_clear_pending = False
          ac["desired"] = False

    actual = desired = None
    if self.assist_supported:
      desired = common.read_assist(self.data_dir)
      try:
        actual = pc.read_assist(c._t, self.lighting_supported)
        if self.reset_token:
          previous = self.live.assist["actual"]
          # Touch toggles win without discarding pending parked-only table/colour edits.
          merged = actual if adopt else dict(desired, **{k: v for k, v in actual.items() if v != previous[k]})
          if merged != desired or not (self.data_dir / common.ASSIST_FILE).exists():
            desired = common.write_assist(self.data_dir, merged)
        elif self.live.info["hw_type"] == 3 and not (self.data_dir / common.ASSIST_FILE).exists():
          desired = actual
        target = desired if self.lighting_supported else dict(desired, **common.LIGHT_DEFAULTS)
        if st["harness_status"] and not (st["flags"] & (FLAG_MAINT_UNLOCKED | FLAG_ASSIST_SAVE_READY)):
          # A pending edit must not block an independent request to turn a feature off.
          target = dict(actual, ambient=actual["ambient"] and desired["ambient"],
                        auto_speed=actual["auto_speed"] and desired["auto_speed"])
        now = self.clock()[0]
        if target == actual:
          self.assist_refused = None
        elif self.assist_refused != target or now >= self.assist_retry_ns:
          if pc.set_assist(c._t, target, self.lighting_supported) == 0:
            self.assist_refused = None
            actual = pc.read_assist(c._t, self.lighting_supported)
          else:
            self.assist_refused = target
            self.assist_retry_ns = now + 5_000_000_000
      except protocol.ProtocolError:
        # Do not reconnect a healthy monitor repeatedly on a mismatched optional protocol.
        self.assist_supported = False
        actual = None
        self._record_error()

    persistence = {}
    if self.reset_token and self.assist_supported:
      persistence = {"flash_state": c.settings_status(), "reset_token": self.reset_token, "reset_gate": self.reset_gate}
    with self.live.lock:
      self.live.assist = {"actual": actual, "supported": self.assist_supported, **persistence,
                          "lighting_supported": self.assist_supported and self.lighting_supported,
                          "pending": self.assist_supported and actual != desired}
      self.live.coop_control = cc
      self.live.nag_control = nc
      self.live.arm_control = ac
    return st

  def write_live(self):
    try:
      common.atomic_write_json(self.live_path, self.live.snapshot(LIVE_FILE_TELEM, LIVE_FILE_STEER))
    except (OSError, ValueError) as e:
      self.log(f"monitor: live state write failed: {e}")

  def run(self, stop):
    backoff = 0.5
    while not stop.is_set():
      try:
        if self.client is None:
          self.connect()
          backoff = 0.5
        self.step()
        stop.wait(STATUS_PERIOD_S if self.settings_only else 0.005)
      except (pc.TransportError, protocol.ProtocolError, OSError) as e:
        if self.client is not None:
          self.log(f"monitor: link lost: {e}")
        with self.live.lock:
          self.live.errors["transport"] += 1
        self.disconnect()
        self.write_live()
        stop.wait(backoff)
        backoff = min(backoff * 2, 5.0)
    self.disconnect()
    self.write_live()


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
  ap.add_argument("--data-dir", default="/data/fsd-hybrid")
  ap.add_argument("--transport", choices=["auto", "usb", "spi"], default="auto")
  ap.add_argument("--host", default="127.0.0.1", help="web UI bind address (0.0.0.0 = every interface)")
  ap.add_argument("--port", type=int, default=8088)
  ap.add_argument("--settings-only", action="store_true", help="poll settings without recording CAN sessions")
  ap.add_argument("--no-http", action="store_true", help="do not embed the web UI (run host.web_ui separately)")
  ap.add_argument("--min-free-mb", type=float, default=1024)
  ap.add_argument("--alive-ping", action="store_true", help="send 0xF3 at 1 Hz (C3 bootkick only)")
  ap.add_argument("--uid", help="MCU UID (USB serial) of the Panda to monitor when several are attached")
  args = ap.parse_args(argv)

  daemon = MonitorDaemon(args.data_dir, args.transport, min_free_mb=args.min_free_mb, alive_ping=args.alive_ping,
                         log=lambda m: print(m, flush=True), uid=args.uid, settings_only=args.settings_only)
  stop = threading.Event()
  for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, lambda *_: stop.set())
  if not args.no_http:
    from host import web_ui
    srv = web_ui.make_server(args.data_dir, args.host, args.port, live_fn=daemon.live.snapshot)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"monitor: web UI on http://{args.host}:{args.port}/", flush=True)
  daemon.run(stop)
  return 0


if __name__ == "__main__":
  sys.exit(main())
