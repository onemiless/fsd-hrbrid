"""Independent segmented dashcam recorder for the C3/C3X 845 (Python 3 stdlib only).

  python3 -m host.video_recorder [--data-dir /data/fsd-hybrid] [--segment-s 60]
      [--backend auto|v4l2|ffmpeg|synthetic] [--device auto] [--min-free-mb 1024] [--max-segment-mb 128]

Runs in its own process, with no dependency on the monitor daemon or the Panda. Each segment is
written into the monitor's active session directory (<data-dir>/active_session) when there is one,
otherwise into <data-dir>/video_sessions/<YYYYMMDD_HHMMSS>/. Every finished segment appends one line
to video_index.jsonl in that directory:
  {file, start_mono_ns, end_mono_ns, start_wall_ns, backend, device, width, height, fps, frames, bytes}
Times are CLOCK_MONOTONIC, the same clock as mono_ns in telemetry.csv and the can.canlog ts_us.
v4l2 / synthetic segments also get <file>.ts: one u64 LE CLOCK_MONOTONIC ns per frame.

Backends:
  v4l2       pure-stdlib V4L2 mmap capture of a UVC MJPEG camera -> MJPEG-in-AVI segments.
  ffmpeg     `ffmpeg -f v4l2 -input_format mjpeg ... -c:v copy` per segment, if ffmpeg is on PATH.
  synthetic  generated MJPEG-in-AVI frames (offline / CI).
  auto       ffmpeg or v4l2 when a UVC capture node exists. The C3's own cameras are Qualcomm CSI
             (cam-req-mgr), which are not plain V4L2 capture nodes: without a UVC camera the
             recorder stays up in standby and reports status "no_uvc_camera_csi_detected".
Disk: a segment starts only with >= --min-free-mb free (after pruning old sessions); free space is
re-checked every RESERVE_CHECK_FRAMES frames / ~1 s while recording, and a segment is cut at
--max-segment-mb.
Status: <data-dir>/video_status.json.
"""

import argparse
import fcntl
import json
import mmap
import os
import select
import shutil
import signal
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

from host import common

SKIP_NODE_NAMES = ("cam-req-mgr", "cam_sync", "sde_rotator", "venus", "vidc", "qcom", "msm_vidc", "cam-cpas")
STANDBY_RESCAN_S = 30.0
RESERVE_CHECK_FRAMES = 10

# ------------------------------------------------------------------ MJPEG-in-AVI writer


def _chunk(fourcc, data):
  return fourcc + struct.pack("<I", len(data)) + data + (b"\0" if len(data) & 1 else b"")


class AviWriter:
  """Minimal AVI 1.0 (RIFF) MJPEG writer. Headers are rewritten on close; an unfinished file is
  still readable chunk by chunk (host.web_ui does that for the live frame)."""

  HDRL_SIZE = 4 + 8 + 56 + 12 + 8 + 56 + 8 + 40  # 'hdrl' + avih + LIST strl(strh + strf)

  def __init__(self, path, width, height, fps, ts_path=None):
    self.path, self.w, self.h, self.fps = Path(path), width, height, fps
    self.f = open(self.path, "wb")
    self.ts = open(ts_path, "wb") if ts_path else None
    self.index = []
    self.max_size = 0
    self._write_headers()
    self.f.write(b"LIST" + struct.pack("<I", 0) + b"movi")
    self.movi_pos = self.f.tell() - 4

  def _write_headers(self):
    n = len(self.index)
    us = int(round(1e6 / self.fps)) if self.fps else 0
    avih = struct.pack("<IIIIIIIIII4I", us, 0, 0, 0x10, n, 0, 1, self.max_size, self.w, self.h, 0, 0, 0, 0)
    strh = struct.pack("<4s4sIHHIIIIIIIIhhhh", b"vids", b"MJPG", 0, 0, 0, 0, 1000, int(round(self.fps * 1000)),
                       0, n, self.max_size, 0xFFFFFFFF, 0, 0, 0, self.w, self.h)
    strf = struct.pack("<IiiHH4sIiiII", 40, self.w, self.h, 1, 24, b"MJPG", self.w * self.h * 3, 0, 0, 0, 0)
    hdrl = b"hdrl" + _chunk(b"avih", avih) + _chunk(b"LIST", b"strl" + _chunk(b"strh", strh) + _chunk(b"strf", strf))
    assert len(hdrl) == self.HDRL_SIZE
    self.f.seek(0)
    self.f.write(b"RIFF" + struct.pack("<I", 0) + b"AVI " + b"LIST" + struct.pack("<I", len(hdrl)) + hdrl)

  def projected_size(self, next_jpeg_len):
    """Exact final AVI byte size if one more JPEG of next_jpeg_len bytes is appended and closed."""
    frame_chunk = 8 + next_jpeg_len + (next_jpeg_len & 1)
    idx1_chunk = 8 + (len(self.index) + 1) * 16
    return self.f.tell() + frame_chunk + idx1_chunk

  def add(self, jpeg, mono_ns):
    off = self.f.tell() - self.movi_pos
    self.f.write(_chunk(b"00dc", jpeg))
    self.index.append((off, len(jpeg)))
    self.max_size = max(self.max_size, len(jpeg))
    if self.ts:
      self.ts.write(struct.pack("<Q", mono_ns))

  def flush(self):
    self.f.flush()
    if self.ts:
      self.ts.flush()

  def close(self):
    end = self.f.tell()
    idx = b"".join(struct.pack("<4sIII", b"00dc", 0x10, off, n) for off, n in self.index)
    self.f.write(_chunk(b"idx1", idx))
    total = self.f.tell()
    self._write_headers()
    self.f.seek(self.movi_pos - 4)
    self.f.write(struct.pack("<I", end - self.movi_pos))
    self.f.seek(4)
    self.f.write(struct.pack("<I", total - 8))
    self.f.close()
    if self.ts:
      self.ts.close()
    return total


def iter_avi_frames(f, start=0):
  """Yield (offset, length) of each video frame chunk ('##dc'/'##db') of an AVI open in binary
  mode, including a file still being written (placeholder sizes are read as 'to end of file')."""
  size = os.fstat(f.fileno()).st_size

  def walk(pos, end):
    while pos + 8 <= end:
      f.seek(pos)
      fourcc, n = struct.unpack("<4sI", f.read(8))
      if fourcc in (b"LIST", b"RIFF"):
        f.seek(pos + 8)
        kind = f.read(4)
        sub_end = end if n == 0 or pos + 8 + n > end else pos + 8 + n
        if kind in (b"movi", b"rec ", b"AVI ", b"AVIX"):
          yield from walk(pos + 12, sub_end)
        pos = sub_end if n == 0 else pos + 8 + n + (n & 1)
        continue
      if fourcc[2:] in (b"dc", b"db") and pos + 8 + n <= end:
        yield pos + 8, n
      elif pos + 8 + n > end:
        return
      pos += 8 + n + (n & 1)

  yield from walk(start, size)


# ------------------------------------------------------------------ synthetic JPEG (DC-only baseline)

def _huff_table(bits, vals):
  codes, code, k = {}, 0, 0
  for length, count in enumerate(bits, 1):
    for _ in range(count):
      codes[vals[k]] = (code, length)
      code, k = code + 1, k + 1
    code <<= 1
  return codes


_DC_BITS = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0]
_DC_VALS = list(range(12))
_DC_CODES = _huff_table(_DC_BITS, _DC_VALS)
_AC_BITS = [1] + [0] * 15  # one symbol: EOB (0x00), code '0'


def encode_gray_jpeg(blocks, bw, bh):
  """Baseline grayscale JPEG whose 8x8 blocks are flat with the given 0..255 levels (row-major,
  bw x bh blocks). DC-only, so it is tiny and needs no DCT."""
  out = bytearray(b"\xff\xd8")
  out += b"\xff\xdb" + struct.pack(">HB", 67, 0) + bytes([8] + [1] * 63)
  out += b"\xff\xc0" + struct.pack(">HBHHBBBB", 11, 8, bh * 8, bw * 8, 1, 1, 0x11, 0)
  out += b"\xff\xc4" + struct.pack(">HB", 3 + 16 + 12, 0x00) + bytes(_DC_BITS) + bytes(_DC_VALS)
  out += b"\xff\xc4" + struct.pack(">HB", 3 + 16 + 1, 0x10) + bytes(_AC_BITS) + b"\x00"
  out += b"\xff\xda" + struct.pack(">HBBBBBB", 8, 1, 1, 0x00, 0, 63, 0)
  acc, nbits, prev, data = 0, 0, 0, bytearray()

  def put(value, length):
    nonlocal acc, nbits
    acc = (acc << length) | value
    nbits += length
    while nbits >= 8:
      nbits -= 8
      byte = (acc >> nbits) & 0xFF
      data.append(byte)
      if byte == 0xFF:
        data.append(0)
    acc &= (1 << nbits) - 1

  for level in blocks:
    dc = max(0, min(255, level)) - 128  # quantized DC with q=8: (mean-128)*8/8
    diff, prev = dc - prev, dc
    cat = abs(diff).bit_length()
    put(*_DC_CODES[cat])
    if cat:
      put(diff if diff > 0 else diff + (1 << cat) - 1, cat)
    put(0, 1)  # EOB
  if nbits:
    put((1 << (8 - nbits)) - 1, 8 - nbits)
  return bytes(out + data + b"\xff\xd9")


def synthetic_frame(i, bw=40, bh=30):
  """A moving bar over a gradient, with the frame number in binary along the top row."""
  bar = i % bw
  blocks = []
  for y in range(bh):
    for x in range(bw):
      if y == 0 and x < 32:
        blocks.append(255 if (i >> (31 - x)) & 1 else 0)
      elif x == bar:
        blocks.append(240)
      else:
        blocks.append(40 + (x * 4 + y * 2) % 120)
  return encode_gray_jpeg(blocks, bw, bh)


# ------------------------------------------------------------------ V4L2 (stdlib ioctl + mmap)

VIDIOC_QUERYCAP = 0x80685600
VIDIOC_S_FMT = 0xC0D05605        # 64-bit layout (aarch64 / x86_64)
VIDIOC_REQBUFS = 0xC0145608
VIDIOC_QUERYBUF = 0xC0585609
VIDIOC_QBUF = 0xC058560F
VIDIOC_DQBUF = 0xC0585611
VIDIOC_STREAMON = 0x40045612
VIDIOC_STREAMOFF = 0x40045613
VIDIOC_S_PARM = 0xC0CC5616
V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_MEMORY_MMAP = 1
V4L2_CAP_VIDEO_CAPTURE = 0x1
V4L2_CAP_STREAMING = 0x04000000
V4L2_PIX_FMT_MJPEG = 0x47504A4D  # 'MJPG'
V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC = 0x2000
V4L2_BUF_FLAG_TIMESTAMP_MASK = 0xE000
BUF_FMT = "<IIIII4xqq16sIIQII8x"  # struct v4l2_buffer, 64-bit (88 B)
assert struct.calcsize(BUF_FMT) == 88


def querycap(path):
  fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
  try:
    buf = bytearray(104)
    fcntl.ioctl(fd, VIDIOC_QUERYCAP, buf)
  finally:
    os.close(fd)
  driver = bytes(buf[0:16]).split(b"\0")[0].decode(errors="replace")
  card = bytes(buf[16:48]).split(b"\0")[0].decode(errors="replace")
  caps, device_caps = struct.unpack_from("<II", buf, 84)
  return {"driver": driver, "card": card, "device_caps": device_caps or caps}


def scan_video_nodes(sysfs="/sys/class/video4linux", dev="/dev", cap_fn=querycap):
  """All V4L2 nodes with their sysfs name; `capture` marks usable UVC-style capture nodes."""
  nodes = []
  root = Path(sysfs)
  if not root.is_dir():
    return nodes
  for d in sorted(root.glob("video*"), key=lambda p: (len(p.name), p.name)):
    try:
      name = (d / "name").read_text().strip()
    except OSError:
      name = ""
    node = {"node": f"{dev}/{d.name}", "name": name, "capture": False}
    if not any(s in name.lower() for s in SKIP_NODE_NAMES):
      try:
        cap = cap_fn(node["node"])
        node.update(driver=cap["driver"], card=cap["card"])
        need = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING
        node["capture"] = (cap["device_caps"] & need) == need
      except OSError as e:
        node["error"] = str(e)
    nodes.append(node)
  return nodes


class V4l2Capture:
  def __init__(self, path, width, height, fps, nbufs=4):
    self.path = path
    self.maps = []
    self.fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
    try:
      self._setup(width, height, fps, nbufs)
    except BaseException:
      self.close()
      raise

  def _setup(self, width, height, fps, nbufs):
    fmt = bytearray(208)
    struct.pack_into("<I", fmt, 0, V4L2_BUF_TYPE_VIDEO_CAPTURE)
    struct.pack_into("<IIII", fmt, 8, width, height, V4L2_PIX_FMT_MJPEG, 1)  # field = NONE
    fcntl.ioctl(self.fd, VIDIOC_S_FMT, fmt)
    self.width, self.height, pixfmt = struct.unpack_from("<III", fmt, 8)
    if pixfmt != V4L2_PIX_FMT_MJPEG:
      raise OSError(f"{self.path}: camera does not offer MJPEG")
    parm = bytearray(204)
    struct.pack_into("<I", parm, 0, V4L2_BUF_TYPE_VIDEO_CAPTURE)
    struct.pack_into("<II", parm, 12, 1, int(fps))
    try:
      fcntl.ioctl(self.fd, VIDIOC_S_PARM, parm)
      num, den = struct.unpack_from("<II", parm, 12)
      self.fps = den / num if num else float(fps)
    except OSError:
      self.fps = float(fps)
    req = bytearray(struct.pack("<III8x", nbufs, V4L2_BUF_TYPE_VIDEO_CAPTURE, V4L2_MEMORY_MMAP))
    fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req)
    for i in range(struct.unpack_from("<I", req, 0)[0]):
      b = bytearray(struct.pack(BUF_FMT, i, V4L2_BUF_TYPE_VIDEO_CAPTURE, 0, 0, 0, 0, 0, b"", 0, V4L2_MEMORY_MMAP,
                                0, 0, 0))
      fcntl.ioctl(self.fd, VIDIOC_QUERYBUF, b)
      f = struct.unpack(BUF_FMT, b)
      # V4L2 streaming I/O: map PROT_READ | PROT_WRITE, MAP_SHARED (some drivers refuse read-only maps)
      self.maps.append(mmap.mmap(self.fd, f[11], mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE,
                                 offset=f[10] & 0xFFFFFFFF))
      fcntl.ioctl(self.fd, VIDIOC_QBUF, b)
    fcntl.ioctl(self.fd, VIDIOC_STREAMON, struct.pack("<I", V4L2_BUF_TYPE_VIDEO_CAPTURE))

  def read(self, timeout_s=2.0):
    """(jpeg bytes, CLOCK_MONOTONIC ns) of the next frame."""
    if not select.select([self.fd], [], [], timeout_s)[0]:
      raise OSError(f"{self.path}: no frame within {timeout_s} s")
    b = bytearray(struct.pack(BUF_FMT, 0, V4L2_BUF_TYPE_VIDEO_CAPTURE, 0, 0, 0, 0, 0, b"", 0, V4L2_MEMORY_MMAP,
                              0, 0, 0))
    fcntl.ioctl(self.fd, VIDIOC_DQBUF, b)
    f = struct.unpack(BUF_FMT, b)
    index, used, flags, sec, usec = f[0], f[2], f[3], f[5], f[6]
    data = self.maps[index][:used]
    fcntl.ioctl(self.fd, VIDIOC_QBUF, b)
    mono = time.monotonic_ns()
    if (flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC and sec > 0:
      mono = sec * 1_000_000_000 + usec * 1000
    return data, mono

  def close(self):
    if self.fd is None:
      return
    try:
      fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, struct.pack("<I", V4L2_BUF_TYPE_VIDEO_CAPTURE))
    except OSError:
      pass
    for m in self.maps:
      m.close()
    self.maps = []
    os.close(self.fd)
    self.fd = None


class SyntheticCapture:
  def __init__(self, width=320, height=240, fps=10):
    self.width, self.height, self.fps = width - width % 8, height - height % 8, float(fps)
    self.i = 0
    self.next = time.monotonic()

  def read(self, timeout_s=None):
    self.next += 1.0 / self.fps
    delay = self.next - time.monotonic()
    if delay > 0:
      time.sleep(delay)
    jpeg = synthetic_frame(self.i, self.width // 8, self.height // 8)
    self.i += 1
    return jpeg, time.monotonic_ns()

  def close(self):
    pass


# ------------------------------------------------------------------ recorder


class VideoRecorder:
  def __init__(self, data_dir, segment_s=60.0, backend="auto", device="auto", min_free_mb=1024, width=1280,
               height=720, fps=30, log=print, scan_fn=scan_video_nodes, max_segment_mb=128.0,
               free_fn=common.free_mb):
    self.data_dir = Path(data_dir)
    self.data_dir.mkdir(parents=True, exist_ok=True)
    self.segment_s = segment_s
    self.backend, self.device = backend, device
    self.min_free_mb = min_free_mb
    self.max_segment_bytes = int(max_segment_mb * 1024 * 1024)
    self.free_fn = free_fn
    self.width, self.height, self.fps = width, height, fps
    self.log = log
    self.scan_fn = scan_fn
    self.standalone_dir = None
    self.status = {}
    self.segments = 0

  def set_status(self, status, **kw):
    self.status = dict(status=status, backend=self.backend, pid=os.getpid(), updated_wall_ns=time.time_ns(),
                       updated_mono_ns=time.monotonic_ns(), segments=self.segments, **kw)
    try:
      common.atomic_write_json(self.data_dir / common.VIDEO_STATUS_FILE, self.status)
    except OSError as e:
      self.log(f"video: status write failed: {e}")

  def target_dir(self):
    d = common.read_active_session(self.data_dir)
    if d is not None:
      return d
    if self.standalone_dir is None or not self.standalone_dir.is_dir():
      root = self.data_dir / common.VIDEO_SESSIONS_DIR
      root.mkdir(parents=True, exist_ok=True)
      self.standalone_dir = root / common.session_id_now(root)
      self.standalone_dir.mkdir()
    return self.standalone_dir

  def resolve(self):
    """(backend, device, nodes). backend None = standby."""
    if self.backend == "synthetic":
      return "synthetic", "synthetic", []
    nodes = self.scan_fn()
    dev = self.device
    if dev == "auto":
      cams = [n for n in nodes if n["capture"]]
      cams.sort(key=lambda n: n.get("driver") != "uvcvideo")
      dev = cams[0]["node"] if cams else None
    if dev is None:
      return None, None, nodes
    if self.backend == "auto":
      return ("ffmpeg" if shutil.which("ffmpeg") else "v4l2"), dev, nodes
    return self.backend, dev, nodes

  def _quota(self, keep):
    """Prune old sessions if needed; True only with >= min_free_mb free afterwards."""
    try:
      common.prune_oldest(self.data_dir, self.min_free_mb, keep=keep, free_fn=self.free_fn, log=self.log)
      return self.free_fn(self.data_dir) >= self.min_free_mb
    except OSError as e:
      self.log(f"video: quota check failed: {e}")
      return False

  def _reserve_ok(self, d):
    """Mid-segment check: cheap free-space read, pruning only when below the reserve."""
    try:
      if self.free_fn(self.data_dir) >= self.min_free_mb:
        return True
    except OSError:
      pass
    return self._quota([d])

  def _append_index(self, d, entry):
    with open(d / "video_index.jsonl", "a") as f:
      f.write(json.dumps(entry) + "\n")

  def record_segment(self, cap, backend, device, stop):
    d = self.target_dir()
    if not self._quota([d]):
      self.set_status("disk_full", device=device)
      stop.wait(10)
      return
    marker = common.ActiveMarker(d, "video")
    try:
      name = f"video_{time.strftime('%Y%m%d_%H%M%S')}_{self.segments:05d}.avi"
      self.set_status("recording", device=device, session_dir=str(d), file=name)
      w = AviWriter(d / name, cap.width, cap.height, cap.fps, ts_path=d / f"{name}.ts")
      start_wall = time.time_ns()
      first = last = None
      disk_full = False
      t_end = time.monotonic() + self.segment_s
      try:
        while not stop.is_set() and time.monotonic() < t_end:
          jpeg, mono = cap.read()
          if w.projected_size(len(jpeg)) > self.max_segment_bytes:
            if not w.index:
              self.log(f"video: single frame ({len(jpeg)} B) exceeds max_segment_bytes ({self.max_segment_bytes}); dropping")
            break
          first = mono if first is None else first
          last = mono
          w.add(jpeg, mono)
          if len(w.index) % RESERVE_CHECK_FRAMES == 0:
            w.flush()
            if not self._reserve_ok(d):
              disk_full = True
              break
      finally:
        size = w.close()
      if first is None:
        # No frames fit within max_segment_bytes or stopped immediately: remove empty files
        for p in (d / name, d / f"{name}.ts"):
          try:
            p.unlink()
          except OSError:
            pass
      else:
        self.segments += 1
        self._append_index(d, {"file": name, "start_mono_ns": first, "end_mono_ns": last,
                               "start_wall_ns": start_wall, "backend": backend, "device": device,
                               "width": cap.width, "height": cap.height, "fps": cap.fps, "frames": len(w.index),
                               "bytes": size, "ts_file": f"{name}.ts"})
    finally:
      marker.release()
    if disk_full:
      self.log(f"video: free space below {self.min_free_mb} MB, segment {name} cut")
      self.set_status("disk_full", device=device)
      stop.wait(10)

  def ffmpeg_segment(self, device, stop):
    d = self.target_dir()
    if not self._quota([d]):
      self.set_status("disk_full", device=device)
      stop.wait(10)
      return
    marker = common.ActiveMarker(d, "video")
    try:
      name = f"video_{time.strftime('%Y%m%d_%H%M%S')}_{self.segments:05d}.avi"
      self.set_status("recording", device=device, session_dir=str(d), file=name)
      path = d / name
      cmd = ["ffmpeg", "-nostdin", "-loglevel", "error", "-f", "v4l2", "-input_format", "mjpeg",
             "-video_size", f"{self.width}x{self.height}", "-framerate", str(self.fps), "-i", device,
             "-t", str(self.segment_s), "-fs", str(self.max_segment_bytes), "-c:v", "copy", "-y", str(path)]
      start_mono, start_wall = time.monotonic_ns(), time.time_ns()
      proc = subprocess.Popen(cmd)
      disk_full = False
      next_check = time.monotonic() + 1.0
      while proc.poll() is None:
        if stop.wait(0.2):
          proc.terminate()
        elif time.monotonic() >= next_check:
          next_check = time.monotonic() + 1.0
          try:
            too_big = path.stat().st_size >= self.max_segment_bytes
          except OSError:
            too_big = False
          if not self._reserve_ok(d):
            disk_full = True
          if disk_full or too_big:
            proc.terminate()
            try:
              proc.wait(5)
            except subprocess.TimeoutExpired:
              proc.kill()
      end_mono = time.monotonic_ns()
      if proc.returncode not in (0, -signal.SIGTERM, 255) or not path.exists():
        raise OSError(f"ffmpeg exited {proc.returncode}")
      with open(path, "rb") as f:
        frames = sum(1 for _ in iter_avi_frames(f))
      self.segments += 1
      # shortcut: ffmpeg start/end are process times (~0.1-0.5 s open latency), frames assumed evenly spaced
      self._append_index(d, {"file": name, "start_mono_ns": start_mono, "end_mono_ns": end_mono,
                             "start_wall_ns": start_wall, "backend": "ffmpeg", "device": device,
                             "width": self.width, "height": self.height, "fps": self.fps, "frames": frames,
                             "bytes": path.stat().st_size})
    finally:
      marker.release()
    if disk_full:
      self.set_status("disk_full", device=device)
      stop.wait(10)

  def run(self, stop, max_segments=None):
    while not stop.is_set() and (max_segments is None or self.segments < max_segments):
      backend, device, nodes = self.resolve()
      if backend is None:
        csi = any("cam-req-mgr" in n["name"] for n in nodes)
        self.set_status("no_uvc_camera_csi_detected" if csi else "no_camera_detected", nodes=nodes,
                        detail="Qualcomm CSI cameras (cam-req-mgr) are not V4L2 capture nodes; plug in a "
                               "UVC MJPEG camera" if csi else "no V4L2 capture node found")
        stop.wait(STANDBY_RESCAN_S)
        continue
      cap = None
      try:
        if backend == "ffmpeg":
          self.ffmpeg_segment(device, stop)
          continue
        cap = SyntheticCapture(320, 240, self.fps) if backend == "synthetic" else \
          V4l2Capture(device, self.width, self.height, self.fps)
        while not stop.is_set() and (max_segments is None or self.segments < max_segments):
          self.record_segment(cap, backend, device, stop)
      except OSError as e:
        self.log(f"video: {backend} {device}: {e}")
        self.set_status("error", device=device, error=str(e), nodes=nodes)
        stop.wait(5)
      finally:
        if cap is not None:
          cap.close()
    self.set_status("stopped")


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
  ap.add_argument("--data-dir", default="/data/fsd-hybrid")
  ap.add_argument("--segment-s", type=float, default=60.0)
  ap.add_argument("--backend", choices=["auto", "v4l2", "ffmpeg", "synthetic"], default="auto")
  ap.add_argument("--device", default="auto", help="/dev/videoN or auto")
  ap.add_argument("--min-free-mb", type=float, default=1024)
  ap.add_argument("--max-segment-mb", type=float, default=128, help="hard size cap of one segment")
  ap.add_argument("--width", type=int, default=1280)
  ap.add_argument("--height", type=int, default=720)
  ap.add_argument("--fps", type=float, default=30)
  ap.add_argument("--max-segments", type=int, help="stop after N segments (tests)")
  args = ap.parse_args(argv)
  stop = threading.Event()
  for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, lambda *_: stop.set())
  rec = VideoRecorder(args.data_dir, args.segment_s, args.backend, args.device, args.min_free_mb, args.width,
                      args.height, args.fps, log=lambda m: print(m, flush=True), max_segment_mb=args.max_segment_mb)
  rec.run(stop, args.max_segments)
  return 0


if __name__ == "__main__":
  sys.exit(main())
