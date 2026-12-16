"""Small shared helpers for the host processes (stdlib only)."""

import json
import os
import shutil
import time
from pathlib import Path

SESSIONS_DIR = "sessions"
VIDEO_SESSIONS_DIR = "video_sessions"
ACTIVE_SESSION_FILE = "active_session"
VIDEO_STATUS_FILE = "video_status.json"
QUIET_S = 120.0  # a directory with a file written in the last QUIET_S seconds is still in use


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


def atomic_write_json(path, obj):
  path = Path(path)
  tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
  with open(tmp, "w") as f:
    json.dump(obj, f, separators=(",", ":"), allow_nan=False, default=str)
  os.replace(tmp, path)


def read_json(path, default=None):
  try:
    with open(path) as f:
      return json.load(f)
  except (OSError, ValueError):
    return default


def read_active_session(data_dir):
  """The monitor daemon's current session directory, or None."""
  try:
    sid = (Path(data_dir) / ACTIVE_SESSION_FILE).read_text().strip()
  except OSError:
    return None
  d = Path(data_dir) / SESSIONS_DIR / sid
  return d if sid and "/" not in sid and d.is_dir() else None


def free_mb(path):
  return shutil.disk_usage(path).free / (1024 * 1024)


def _last_write(d):
  newest = d.stat().st_mtime
  for p in d.iterdir():
    try:
      newest = max(newest, p.stat().st_mtime)
    except OSError:
      pass
  return newest


def prune_oldest(data_dir, min_free_mb, keep=(), now=None, free_fn=free_mb, log=print):
  """Delete the oldest completed session directories (sessions/ and video_sessions/) until free
  space >= min_free_mb. Never deletes a directory in `keep` or one written to in the last QUIET_S
  seconds (in use by the monitor daemon or the video recorder). Returns the deleted paths."""
  data_dir = Path(data_dir)
  now = time.time() if now is None else now
  keep = {Path(k).resolve() for k in keep if k}
  deleted = []
  if free_fn(data_dir) >= min_free_mb:
    return deleted
  dirs = []
  for sub in (SESSIONS_DIR, VIDEO_SESSIONS_DIR):
    root = data_dir / sub
    if root.is_dir():
      dirs += [d for d in root.iterdir() if d.is_dir() and not d.is_symlink()]
  for d in sorted(dirs, key=lambda p: p.name):  # session ids sort chronologically
    if free_fn(data_dir) >= min_free_mb:
      break
    if d.resolve() in keep or now - _last_write(d) < QUIET_S:
      continue
    shutil.rmtree(d, ignore_errors=True)
    deleted.append(d)
    log(f"quota: pruned {d} (free < {min_free_mb} MB)")
  return deleted
