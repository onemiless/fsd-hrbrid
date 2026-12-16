"""Zero-dependency Panda transports (USB via ctypes libusb-1.0, SPI via spidev ioctl, mock) and the
strictly read-only PandaMonitorClient.

Isolation: nothing in this module can send a CAN frame. There is no EP3 / SPI endpoint 3 write
path at all; the only bulk OUT path is EP2 / SPI endpoint 2, and the transports refuse it unless
the device enumerated as the stock bootstub softloader (PID 0xDDEE), where flash_panda.py uses it
to program flash.
"""

import ctypes
import ctypes.util
import fcntl
import os
import random
import struct
import time
from collections import deque

from host import protocol
from host.protocol import ProtocolError, crc32

VID = 0x3801
APP_PID = 0xDDCC
BOOTSTUB_PID = 0xDDEE
REQ_IN = 0xC0   # vendor | device | device-to-host
REQ_OUT = 0x40  # vendor | device | host-to-device
EP1_IN = 0x81
EP2_OUT = 0x02

SPI_DEV = "/dev/spidev0.0"
SPI_SLAVE_READY = 0x3C
SPI_ACK = 0xC3
SPI_NACK = 0x5A
SPI_ENDPOINT_INFO = 0xF0
SPI_RESP_OVERHEAD = 11  # status u8, id u32, len u16, crc32 u32
SPI_CAN_READ_MAX_LEN = 1024


class TransportError(IOError):
  """The Panda is absent, disconnected or did not answer. Callers reconnect."""


class BootstubOnly(PermissionError):
  """EP2 bulk OUT outside the bootstub softloader (never allowed)."""


# ------------------------------------------------------------------ USB (libusb-1.0 via ctypes)

LIBUSB_ERROR_TIMEOUT = -7
LIBUSB_ERROR_NO_DEVICE = -4


def _load_libusb():
  names = ["libusb-1.0.so.0", "/usr/lib/aarch64-linux-gnu/libusb-1.0.so.0", "libusb-1.0.so",
           "libusb-1.0.dylib", "/opt/homebrew/lib/libusb-1.0.dylib", "/usr/local/lib/libusb-1.0.dylib"]
  found = ctypes.util.find_library("usb-1.0")
  if found:
    names.insert(0, found)
  for name in names:
    try:
      lib = ctypes.CDLL(name)
      break
    except OSError:
      continue
  else:
    raise TransportError("libusb-1.0 not found (libusb-1.0.so.0 / libusb-1.0.dylib)")
  vp, c_int, u8p = ctypes.c_void_p, ctypes.c_int, ctypes.c_char_p
  sig = {
    "libusb_init": (c_int, [ctypes.POINTER(vp)]),
    "libusb_exit": (None, [vp]),
    "libusb_open_device_with_vid_pid": (vp, [vp, ctypes.c_uint16, ctypes.c_uint16]),
    "libusb_close": (None, [vp]),
    "libusb_set_auto_detach_kernel_driver": (c_int, [vp, c_int]),
    "libusb_claim_interface": (c_int, [vp, c_int]),
    "libusb_release_interface": (c_int, [vp, c_int]),
    "libusb_control_transfer": (c_int, [vp, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint16, ctypes.c_uint16,
                                        u8p, ctypes.c_uint16, ctypes.c_uint]),
    "libusb_bulk_transfer": (c_int, [vp, ctypes.c_ubyte, u8p, c_int, ctypes.POINTER(c_int), ctypes.c_uint]),
  }
  for name, (res, args) in sig.items():
    fn = getattr(lib, name)
    fn.restype, fn.argtypes = res, args
  return lib


class LibUsbTransport:
  kind = "usb"

  def __init__(self, pids=(APP_PID, BOOTSTUB_PID), timeout_ms=500):
    self.lib = _load_libusb()
    self.timeout_ms = timeout_ms
    self.ctx = ctypes.c_void_p()
    if self.lib.libusb_init(ctypes.byref(self.ctx)) != 0:
      raise TransportError("libusb_init failed")
    self.h = None
    for pid in pids:
      h = self.lib.libusb_open_device_with_vid_pid(self.ctx, VID, pid)
      if h:
        self.h, self.pid = h, pid
        break
    if not self.h:
      self.lib.libusb_exit(self.ctx)
      raise TransportError(f"no Panda on USB (VID {VID:#06x}, PID {' / '.join(f'{p:#06x}' for p in pids)})")
    self.lib.libusb_set_auto_detach_kernel_driver(self.h, 1)
    r = self.lib.libusb_claim_interface(self.h, 0)
    if r < 0:
      self.close()
      raise TransportError(f"libusb_claim_interface failed ({r}); is another process using the Panda?")

  @property
  def bootstub(self):
    return self.pid == BOOTSTUB_PID

  def control_in(self, request, value=0, index=0, length=64):
    buf = ctypes.create_string_buffer(max(length, 1))
    r = self.lib.libusb_control_transfer(self.h, REQ_IN, request, value, index, buf, length, self.timeout_ms)
    if r < 0:
      raise TransportError(f"USB control IN {request:#04x} failed ({r})")
    return buf.raw[:r]

  def control_out(self, request, value=0, index=0, data=b""):
    buf = ctypes.create_string_buffer(bytes(data), max(len(data), 1))
    r = self.lib.libusb_control_transfer(self.h, REQ_OUT, request, value, index, buf, len(data), self.timeout_ms)
    if r < 0:
      raise TransportError(f"USB control OUT {request:#04x} failed ({r})")
    return r

  def bulk_in(self, length=4096, timeout_ms=50):
    buf = ctypes.create_string_buffer(length)
    got = ctypes.c_int(0)
    r = self.lib.libusb_bulk_transfer(self.h, EP1_IN, buf, length, ctypes.byref(got), timeout_ms)
    if r < 0 and r != LIBUSB_ERROR_TIMEOUT:
      raise TransportError(f"USB EP1 bulk IN failed ({r})")
    return buf.raw[:got.value]

  def bulk_out_ep2(self, data):
    if not self.bootstub:
      raise BootstubOnly("EP2 bulk OUT is only allowed in the bootstub softloader (PID 0xDDEE)")
    buf = ctypes.create_string_buffer(bytes(data), len(data))
    got = ctypes.c_int(0)
    r = self.lib.libusb_bulk_transfer(self.h, EP2_OUT, buf, len(data), ctypes.byref(got), 2000)
    if r < 0 or got.value != len(data):
      raise TransportError(f"USB EP2 bulk OUT failed ({r}, {got.value}/{len(data)} B)")

  def close(self):
    if self.h:
      self.lib.libusb_release_interface(self.h, 0)
      self.lib.libusb_close(self.h)
      self.h = None
      self.lib.libusb_exit(self.ctx)


# ------------------------------------------------------------------ SPI (spidev ioctl)

SPI_IOC_MESSAGE_1 = 0x40206B00   # _IOW('k', 0, struct spi_ioc_transfer[1]) (32 B)
SPI_IOC_WR_MODE = 0x40016B01
SPI_IOC_WR_BITS_PER_WORD = 0x40016B03
SPI_IOC_WR_MAX_SPEED_HZ = 0x40046B04


class SpidevXfer:
  """One full-duplex spidev transfer per call (Linux only)."""

  def __init__(self, path=SPI_DEV, speed_hz=30_000_000):
    self.fd = os.open(path, os.O_RDWR)
    self.speed_hz = speed_hz
    fcntl.ioctl(self.fd, SPI_IOC_WR_MODE, struct.pack("B", 0))
    fcntl.ioctl(self.fd, SPI_IOC_WR_BITS_PER_WORD, struct.pack("B", 8))
    fcntl.ioctl(self.fd, SPI_IOC_WR_MAX_SPEED_HZ, struct.pack("<I", speed_hz))

  def __call__(self, tx):
    n = len(tx)
    txb = ctypes.create_string_buffer(bytes(tx), n)
    rxb = ctypes.create_string_buffer(n)
    msg = struct.pack("<QQIIHBBBBBB", ctypes.addressof(txb), ctypes.addressof(rxb), n, self.speed_hz,
                      0, 8, 0, 0, 0, 0, 0)
    fcntl.flock(self.fd, fcntl.LOCK_EX)
    try:
      fcntl.ioctl(self.fd, SPI_IOC_MESSAGE_1, msg)
    finally:
      fcntl.flock(self.fd, fcntl.LOCK_UN)
    return rxb.raw

  def close(self):
    os.close(self.fd)


class SpiTransport:
  """Panda SPI framing (firmware/bsp/drivers/spi.h). `xfer(tx: bytes) -> rx: bytes` does one
  full-duplex transfer; it defaults to /dev/spidev0.0 and is injectable for tests."""

  kind = "spi"

  def __init__(self, xfer=None, path=SPI_DEV, timeout_s=0.5, retry_sleep_s=0.0005):
    self.xfer = xfer if xfer is not None else SpidevXfer(path)
    self.timeout_s = timeout_s
    self.retry_sleep_s = retry_sleep_s
    self.retries = 0
    info = self._transact(SPI_ENDPOINT_INFO, b"", 14)
    if len(info) < 14:
      raise TransportError("SPI info endpoint returned a short reply")
    self.uid, self.hw_type = info[:12], info[12]
    self.pid = 0xDD00 | info[13]

  @property
  def bootstub(self):
    return self.pid == BOOTSTUB_PID

  def _transact(self, endpoint, data, max_rx):
    rx_len = max_rx + SPI_RESP_OVERHEAD
    pkt_id = random.getrandbits(32)  # fresh per request, kept for its retries (reply cache key)
    hdr = struct.pack("<BIHH", endpoint, pkt_id, len(data), rx_len) + bytes(data)
    req = hdr + struct.pack("<I", crc32(hdr))
    deadline = time.monotonic() + self.timeout_s
    while True:
      # 1) send the request until the Panda shows it was ready to take one
      if self.xfer(req)[0] == SPI_SLAVE_READY:
        # 2) read the response; anything else (SLAVE_READY, filler, bad CRC) -> send it again
        rx = self.xfer(bytes(rx_len))
        if rx[0] in (SPI_ACK, SPI_NACK):
          status, rid, n = struct.unpack_from("<BIH", rx, 0)
          if rid == pkt_id and n <= max_rx and struct.unpack_from("<I", rx, 7 + n)[0] == crc32(rx[:7 + n]):
            if status == SPI_NACK:
              raise TransportError(f"SPI endpoint {endpoint:#04x} NACK")
            return rx[7:7 + n]
      self.retries += 1
      if time.monotonic() > deadline:
        raise TransportError(f"SPI endpoint {endpoint:#04x}: no valid response")
      time.sleep(self.retry_sleep_s)

  def control_in(self, request, value=0, index=0, length=64):
    return self._transact(0x00, struct.pack("<BHHH", request, value, index, length), length)

  def bulk_in(self, length=SPI_CAN_READ_MAX_LEN, timeout_ms=None):
    return self._transact(0x01, b"", min(length, SPI_CAN_READ_MAX_LEN))

  def bulk_out_ep2(self, data):
    if not self.bootstub:
      raise BootstubOnly("SPI endpoint 2 OUT is only allowed in the bootstub softloader")
    self._transact(0x02, data, 0)

  def close(self):
    close = getattr(self.xfer, "close", None)
    if close:
      close()


# ------------------------------------------------------------------ mock (unit tests)

class MockPanda:
  """In-memory Panda (app firmware + bootstub softloader) shared across MockTransport connections."""

  SECTORS = {6: 12, 9: 8}  # sectors the bootstub's flash_erase_sector accepts (F4 / H7)

  def __init__(self, hw_type=6, version=b"fsd-hybrid-m2a", stock=False):
    self.hw_type = hw_type
    self.version = version
    self.stock = stock            # stock Comma Panda firmware: 0xD1 reboots at once, no gate byte
    self.uid = bytes(range(1, 13))
    self.micros = 0
    self.connected = True
    self.mode = "app"
    self.maint_unlocked = True
    self.status = {"hw_type": hw_type, "state": 2, "voltage_mv": 12000, "flags": 0x3}
    self.telemetry = deque()      # packed FsdTelemetryV1
    self.steer = deque()          # packed FsdSteerEventV1
    self.mirror = bytearray()     # CANPacket_t wire stream
    self.config = protocol.CONFIG.pack({"deadzone_nm": 0.5})
    self.fan_pct = None
    self.pings = 0
    self.mirror_resets = 0
    self.requests = []
    self.flash_locked = True
    self.erased = []
    self.flash = bytearray()
    self.pending_disconnect = False

  def _reboot(self, mode):
    self.mode = mode
    self.pending_disconnect = True

  def control(self, t, req, value, index):
    self.requests.append((self.mode, req, value, index))
    if self.mode == "bootstub":
      resp = bytearray(12)
      resp[2], resp[3] = req, (~req) & 0xFF
      resp[4:8] = b"\xde\xad\xd0\x0d"
      if req == 0xB0:
        resp[1] = 0xFF
      elif req == 0xB1:
        if self.flash_locked:
          self.flash_locked = False
          resp[1] = 0xFF
        self.flash = bytearray()
      elif req == 0xB2:
        if 0 < value < self.SECTORS[self.hw_type] and not self.flash_locked:
          self.erased.append(value)
          resp[1] = 0xFF
      elif req == 0xC1:
        return bytes([self.hw_type])
      elif req == 0xD8:
        self.version = b"fsd-hybrid-m2a"
        self._reboot("app")
        raise TransportError("device reset")
      return bytes(resp)
    if req == 0xA0:
      if value == 0:
        t.staged = self.telemetry.popleft() if self.telemetry else None
        return t.staged[:64] if t.staged else b""
      return t.staged[64:] if getattr(t, "staged", None) else b""
    if req == 0xA1:
      return self.steer.popleft() if self.steer else b""
    if req == 0xA2:
      return protocol.FW_STATUS.pack(self.status)
    if req == 0xA3:
      return self.config[64 * value:64 * value + 64] if value < 2 else b""
    if req == 0xA8:
      self.micros = (self.micros + 1000) & 0xFFFFFFFF
      return struct.pack("<I", self.micros)
    if req == 0xB1:
      self.fan_pct = min(value, 100)
      return b"\x00"
    if req == 0xB2:
      return struct.pack("<H", 1500)
    if req == 0xC0:
      self.mirror_resets += 1
      return b""
    if req == 0xC1:
      return bytes([self.hw_type])
    if req == 0xC2:
      return bytes(64) if value < 3 else b""
    if req == 0xC3:
      return self.uid
    if req == 0xD1:
      if self.stock:
        self._reboot("bootstub")
        raise TransportError("device reset")
      if value > 1:
        return b"\x03"
      if not self.maint_unlocked:
        return b"\x01"
      self._reboot("bootstub")
      return b"\x00"
    if req == 0xD6:
      return self.version
    if req == 0xF3:
      self.pings += 1
      return b""
    return b""


class MockTransport:
  kind = "mock"

  def __init__(self, panda):
    if not panda.connected:
      raise TransportError("mock Panda unplugged")
    panda.pending_disconnect = False
    self.p = panda
    self.pid = BOOTSTUB_PID if panda.mode == "bootstub" else APP_PID
    self.staged = None
    self.closed = False

  @property
  def bootstub(self):
    return self.pid == BOOTSTUB_PID

  def _check(self):
    if self.closed or not self.p.connected or self.p.pending_disconnect:
      raise TransportError("mock Panda disconnected")

  def control_in(self, request, value=0, index=0, length=64):
    self._check()
    return self.p.control(self, request, value, index)[:length]

  def bulk_in(self, length=4096, timeout_ms=None):
    self._check()
    out = bytes(self.p.mirror[:length])
    del self.p.mirror[:length]
    return out

  def bulk_out_ep2(self, data):
    self._check()
    if not self.bootstub:
      raise BootstubOnly("EP2 bulk OUT is only allowed in the bootstub softloader")
    self.p.flash += data

  def close(self):
    self.closed = True


# ------------------------------------------------------------------ transport selection

def open_transport(kind="auto", pids=(APP_PID, BOOTSTUB_PID)):
  """Open a Panda link. auto: SPI when /dev/spidev0.0 exists (Tres), otherwise USB."""
  if kind == "auto":
    kind = "spi" if os.path.exists(SPI_DEV) else "usb"
  if kind == "usb":
    return LibUsbTransport(pids=pids)
  if kind == "spi":
    try:
      t = SpiTransport()
    except OSError as e:
      raise TransportError(f"SPI open failed: {e}") from e
    if t.pid not in pids:
      t.close()
      raise TransportError(f"SPI Panda PID {t.pid:#06x} not in {[hex(p) for p in pids]}")
    return t
  raise ValueError(f"unknown transport {kind!r}")


# ------------------------------------------------------------------ read-only monitor client

class PandaMonitorClient:
  """Read-only monitoring + thermal + diagnostics. Deliberately exposes no CAN TX, relay, safety
  mode, config write, reset or bootloader method."""

  def __init__(self, transport):
    self._t = transport

  @property
  def transport_kind(self):
    return self._t.kind

  def close(self):
    self._t.close()

  def _ctl(self, req, p1=0, p2=0, length=64):
    return self._t.control_in(req, p1, p2, length)

  def _exact(self, req, n, p1=0):
    r = self._ctl(req, p1, 0, n)
    if len(r) != n:
      raise ProtocolError(f"request {req:#04x}: {len(r)} bytes, expected {n}")
    return r

  def get_hw_type(self):
    return self._exact(0xC1, 1)[0]

  def get_version(self):
    return self._ctl(0xD6).decode("ascii", "replace")

  def get_uid(self):
    return self._exact(0xC3, 12).hex()

  def get_micros(self):
    return struct.unpack("<I", self._exact(0xA8, 4))[0]

  def get_status(self):
    return protocol.FW_STATUS.unpack(self._exact(0xA2, 64))

  def pop_telemetry(self):
    """Pop one FsdTelemetryV1 (two-chunk 0xA0), or None when the ring is empty."""
    a = self._ctl(0xA0, 0, 0, 64)
    if not a:
      return None
    b = self._ctl(0xA0, 1, 0, 28)
    return protocol.TELEMETRY.unpack(a + b)

  def pop_steer_event(self):
    r = self._ctl(0xA1, 0, 0, 36)
    return protocol.STEER_EVENT.unpack(r) if r else None

  def read_config(self):
    return protocol.CONFIG.unpack(self._exact(0xA3, 64, 0) + self._exact(0xA3, 28, 1))

  def get_can_health(self, bus):
    r = self._ctl(0xC2, bus, 0, 64)
    return protocol.parse_can_health(r) if r else None

  def set_fan_pwm(self, pct):
    return self._exact(0xB1, 1, max(0, min(100, int(pct))))[0]

  def get_fan_rpm(self):
    return struct.unpack("<H", self._exact(0xB2, 2))[0]

  def reset_mirror(self):
    self._ctl(0xC0, 0, 0, 0)

  def read_can_mirror(self, max_len=4096):
    return self._t.bulk_in(max_len)

  def send_alive_ping(self):
    self._ctl(0xF3, 0, 0, 0)
