"""Small shared helpers for the host processes (stdlib only)."""

import fcntl
import json
import math
import os
import re
import shutil
import threading
import time
from pathlib import Path

SESSIONS_DIR = "sessions"
VIDEO_SESSIONS_DIR = "video_sessions"
ACTIVE_SESSION_FILE = "active_session"
VIDEO_STATUS_FILE = "video_status.json"
DRIVER_VIEW_FILE = "driver_view.json"
COOP_CONTROL_FILE = "coop_control.json"  # user's desired coop mode; monitor_daemon applies it while parked
NAG_CONTROL_FILE = "nag_control.json"    # user's desired nag mode; monitor_daemon applies it while parked
ARM_POLICY_FILE = "arm_policy.json"      # test option: arm the relay while OEM AP/FSD is active (0xA7)
ASSIST_FILE = "assist.json"
RESET_SETTINGS_FILE = "panda_reset.json"
NAG_MODES = ("off", "kill", "sl")
QUIET_S = 120.0  # a directory with a file written in the last QUIET_S seconds is still in use
SESSION_RE = re.compile(r"^\d{8}_\d{6}(?:_\d+)?$")
PRUNE_LOCK_FILE = ".prune.lock"
ACTIVE_PREFIX = ".active_"  # <session>/.active_<writer>: held with flock(LOCK_SH) while writing


def session_id_now(root=None):
  """YYYYMMDD_HHMMSS (local time), suffixed _N if that directory already exists under root."""
  base = time.strftime("%Y%m%d_%H%M%S")
  if root is None:
    return base
  sid, n = base, 1
  while (Path(root) / sid).exists():
    sid, n = f"{base}_{n}", n + 1
  return sid


def live_state_path(data_dir):
  return Path(os.environ.get("FSD_LIVE_STATE") or Path(data_dir) / "live_state.json")


def atomic_write_json(path, obj, *, durable=False):
  path = Path(path)
  tmp = path.with_name(f".{path.name}.{os.getpid()}.{threading.get_ident()}.tmp")
  with open(tmp, "w") as f:
    json.dump(obj, f, separators=(",", ":"), allow_nan=False, default=str)
    if durable:
      f.flush()
      os.fsync(f.fileno())
  os.replace(tmp, path)
  if durable:
    directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
      os.fsync(directory)
    finally:
      os.close(directory)


def read_json(path, default=None):
  try:
    with open(path) as f:
      return json.load(f)
  except (OSError, ValueError):
    return default


LIGHT_DEFAULTS = dict(day_pct=100, night_pct=30, color="#FF0000")


def validate_assist(obj):
  if (not isinstance(obj, dict) or set(obj) != {"ambient", "auto_speed", "offsets", *LIGHT_DEFAULTS}
      or type(obj["ambient"]) is not bool or type(obj["auto_speed"]) is not bool
      or not isinstance(obj["offsets"], dict)):
    raise ValueError("invalid assist settings")
  if (any(type(obj[k]) is not int or obj[k] not in range(0, 101, 5) for k in ("day_pct", "night_pct"))
      or not isinstance(obj["color"], str) or not re.fullmatch("#[0-9A-F]{6}", obj["color"])):
    raise ValueError("invalid light brightness or RGB color")
  for key, offset in obj["offsets"].items():
    if not isinstance(key, str) or not re.fullmatch(r"[1-9][0-9]{0,2}", key) or int(key) not in range(5, 146, 5):
      raise ValueError("speed limit must be 5..145 km/h in steps of 5")
    if type(offset) is not int or offset not in range(-30, 31, 5) or not 5 <= int(key) + offset <= 145:
      raise ValueError("offset must be -30..30 in steps of 5 and target 5..145 km/h")


def read_assist(data_dir):
  obj = read_json(Path(data_dir) / ASSIST_FILE)
  if isinstance(obj, dict) and set(obj) == {"ambient", "auto_speed", "offsets"}:
    obj.update(LIGHT_DEFAULTS)
  try:
    validate_assist(obj)
  except ValueError:
    return {"ambient": False, "auto_speed": False, "offsets": {}, **LIGHT_DEFAULTS}
  return obj


def write_assist(data_dir, obj):
  validate_assist(obj)
  atomic_write_json(Path(data_dir) / ASSIST_FILE, obj, durable=True)
  return obj


def driver_view_enabled(data_dir):
  return read_json(Path(data_dir) / DRIVER_VIEW_FILE) is True


def write_coop_control(data_dir, desired, source):
  """Persist the user's coop toggle; returns the written record."""
  rec = {"desired_coop": bool(desired), "updated_wall_s": time.time(), "source": str(source)}
  atomic_write_json(Path(data_dir) / COOP_CONTROL_FILE, rec)
  return rec


def read_coop_control(data_dir):
  """The validated coop_control.json record, or None when missing or malformed."""
  rec = read_json(Path(data_dir) / COOP_CONTROL_FILE)
  if not isinstance(rec, dict) or not isinstance(rec.get("desired_coop"), bool):
    return None
  ts = rec.get("updated_wall_s")
  return {"desired_coop": rec["desired_coop"],
          "updated_wall_s": float(ts) if type(ts) in (int, float) and math.isfinite(ts) else None,
          "source": str(rec.get("source", ""))}


def write_nag_control(data_dir, mode, source):
  """Persist the user's nag mode ('off' | 'kill' | 'sl'); returns the written record."""
  mode = str(mode)
  if mode not in NAG_MODES:
    raise ValueError(f"nag mode must be one of {NAG_MODES}, got {mode!r}")
  rec = {"desired_nag": mode, "updated_wall_s": time.time(), "source": str(source)}
  atomic_write_json(Path(data_dir) / NAG_CONTROL_FILE, rec)
  return rec


def read_nag_control(data_dir):
  """The validated nag_control.json record, or None when missing or malformed."""
  rec = read_json(Path(data_dir) / NAG_CONTROL_FILE)
  if not isinstance(rec, dict) or rec.get("desired_nag") not in NAG_MODES:
    return None
  ts = rec.get("updated_wall_s")
  return {"desired_nag": rec["desired_nag"],
          "updated_wall_s": float(ts) if type(ts) in (int, float) and math.isfinite(ts) else None,
          "source": str(rec.get("source", ""))}


def write_arm_policy(data_dir, enabled, source):
  """Persist the arm-while-AP-active test option; returns the written record."""
  rec = {"arm_while_ap_active": bool(enabled), "updated_wall_s": time.time(), "source": str(source)}
  atomic_write_json(Path(data_dir) / ARM_POLICY_FILE, rec)
  return rec


def read_arm_policy(data_dir):
  """The validated arm_policy.json record, or None when missing or malformed."""
  rec = read_json(Path(data_dir) / ARM_POLICY_FILE)
  if not isinstance(rec, dict) or not isinstance(rec.get("arm_while_ap_active"), bool):
    return None
  ts = rec.get("updated_wall_s")
  return {"arm_while_ap_active": rec["arm_while_ap_active"],
          "updated_wall_s": float(ts) if type(ts) in (int, float) and math.isfinite(ts) else None,
          "source": str(rec.get("source", ""))}


def read_active_session(data_dir):
  """The monitor daemon's current session directory, or None."""
  try:
    sid = (Path(data_dir) / ACTIVE_SESSION_FILE).read_text().strip()
  except OSError:
    return None
  d = Path(data_dir) / SESSIONS_DIR / sid
  return d if SESSION_RE.match(sid) and d.is_dir() and not d.is_symlink() else None


def free_mb(path):
  return shutil.disk_usage(path).free / (1024 * 1024)


class ActiveMarker:
  """<session_dir>/.active_<writer>, flock(LOCK_SH)-held while a writer uses the directory.
  Acquisition is serialized with <data_dir>/.prune.lock (LOCK_SH vs prune_oldest's LOCK_EX),
  closing the race where a writer could register after prune_oldest's is_active() check."""

  def __init__(self, d, writer, data_dir=None):
    d = Path(d)
    lock_root = Path(data_dir) if data_dir is not None else d.parent.parent
    self.path = d / f"{ACTIVE_PREFIX}{writer}"
    self.f = None
    with open(lock_root / PRUNE_LOCK_FILE, "a") as prune_lock:
      fcntl.flock(prune_lock, fcntl.LOCK_SH)
      if not d.is_dir() or d.is_symlink():
        raise FileNotFoundError(f"session directory gone or symlink: {d}")
      self.f = open(self.path, "a")
      try:
        fcntl.flock(self.f, fcntl.LOCK_SH)
      except BaseException:
        self.f.close()
        self.f = None
        raise

  def release(self):
    if self.f is not None:
      try:
        self.path.unlink()
      except OSError:
        pass
      self.f.close()  # drops the lock
      self.f = None


def is_active(d):
  """True when a writer holds a .active_* marker lock in d."""
  for m in Path(d).glob(f"{ACTIVE_PREFIX}*"):
    if m.is_symlink() or not m.is_file():
      continue
    try:
      with open(m) as f:
        try:
          fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
          return True
    except OSError:
      return True  # cannot tell: treat as in use
  return False


def _last_write(d):
  newest = d.stat().st_mtime
  for p in d.iterdir():
    try:
      newest = max(newest, p.lstat().st_mtime)
    except OSError:
      pass
  return newest


def session_dirs(data_dir, log=print):
  """Real (non-symlink) session directories directly under sessions/ and video_sessions/, or None when
  data_dir or a sessions root is a symlink (then nothing may be pruned)."""
  data_dir = Path(data_dir)
  if data_dir.is_symlink():
    log(f"quota: {data_dir} is a symlink, refusing to prune")
    return None
  out = []
  for sub in (SESSIONS_DIR, VIDEO_SESSIONS_DIR):
    root = data_dir / sub
    if root.is_symlink():
      log(f"quota: {root} is a symlink, refusing to prune")
      return None
    if not root.is_dir():
      continue
    real_root = root.resolve()
    for d in root.iterdir():
      if (SESSION_RE.match(d.name) and not d.is_symlink() and d.is_dir()
              and d.resolve().parent == real_root):
        out.append(d)
  return out


def prune_oldest(data_dir, min_free_mb, keep=(), now=None, free_fn=free_mb, log=print):
  """Delete the oldest completed session directories (sessions/ and video_sessions/) until free
  space >= min_free_mb. Only real YYYYMMDD_HHMMSS[_N] directories are candidates. Never deletes a
  directory in `keep`, one with a locked .active_* marker (monitor or video recorder writing) or one
  written to in the last QUIET_S seconds. Serialized across processes by <data_dir>/.prune.lock.
  Returns the deleted paths."""
  data_dir = Path(data_dir)
  now = time.time() if now is None else now
  deleted = []
  if free_fn(data_dir) >= min_free_mb:
    return deleted
  if data_dir.is_symlink():
    log(f"quota: {data_dir} is a symlink, refusing to prune")
    return deleted
  keep = {Path(k).resolve() for k in keep if k}
  with open(data_dir / PRUNE_LOCK_FILE, "a") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX)
    dirs = session_dirs(data_dir, log)
    for d in sorted(dirs or [], key=lambda p: p.name):  # session ids sort chronologically
      if free_fn(data_dir) >= min_free_mb:
        break
      try:
        if d.resolve() in keep or is_active(d) or now - _last_write(d) < QUIET_S:
          continue
      except OSError:
        continue
      shutil.rmtree(d, ignore_errors=True)
      deleted.append(d)
      log(f"quota: pruned {d} (free < {min_free_mb} MB)")
  return deleted
