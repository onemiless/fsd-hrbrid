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

from host import common, protocol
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
C3_HW = (6, 9)   # Dos and Tres
USB_HW = (3, *C3_HW)   # Black Panda also supports USB
TRES_HW = 9


class TransportError(IOError):
  """The Panda is absent, disconnected or did not answer. Callers reconnect."""


class NoPanda(TransportError):
  """No matching Panda is attached (the only case where auto discovery tries the next transport)."""


class AmbiguousPanda(TransportError):
  """More than one matching Panda is attached and no --uid picked one."""


class BootstubOnly(PermissionError):
  """EP2 bulk OUT outside the bootstub softloader (never allowed)."""


def choose(cands, uid=None, what="Panda"):
  """cands: [(uid_hex, item)]. The item whose MCU UID (= USB serial) is uid, or the only candidate
  when uid is None. Never guesses between several Pandas."""
  if uid is not None:
    cands = [c for c in cands if c[0].lower() == uid.lower()]
  if not cands:
    raise NoPanda(f"no {what}" + (f" with UID {uid}" if uid else ""))
  if len(cands) > 1:
    raise AmbiguousPanda(f"{len(cands)} {what}s attached (UIDs: {', '.join(c[0] or '?' for c in cands)}); "
                         "pass --uid <UID> to pick one")
  return cands[0][1]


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
    raise NoPanda("libusb-1.0 not found (libusb-1.0.so.0 / libusb-1.0.dylib)")
  vp, c_int, u8p = ctypes.c_void_p, ctypes.c_int, ctypes.c_char_p
  sig = {
    "libusb_init": (c_int, [ctypes.POINTER(vp)]),
    "libusb_exit": (None, [vp]),
    "libusb_get_device_list": (ctypes.c_ssize_t, [vp, ctypes.POINTER(ctypes.POINTER(vp))]),
    "libusb_free_device_list": (None, [ctypes.POINTER(vp), c_int]),
    "libusb_get_device_descriptor": (c_int, [vp, u8p]),
    "libusb_open": (c_int, [vp, ctypes.POINTER(vp)]),
    "libusb_get_string_descriptor_ascii": (c_int, [vp, ctypes.c_uint8, u8p, c_int]),
    "libusb_get_device": (vp, [vp]),
    "libusb_get_port_numbers": (c_int, [vp, ctypes.POINTER(ctypes.c_uint8), c_int]),
    "libusb_get_bus_number": (ctypes.c_uint8, [vp]),
    "libusb_get_device_address": (ctypes.c_uint8, [vp]),
    "libusb_get_port_number": (ctypes.c_uint8, [vp]),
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


USB_DEVICE_DESC = struct.Struct("<BBHBBBBHHHBBBB")  # struct libusb_device_descriptor (18 B)


class UsbInterface:
  """Claim USB interface zero on one matching device, rejecting ambiguous selections."""

  def __init__(self, vid, pids, uid=None):
    self.lib = _load_libusb()
    self.ctx = ctypes.c_void_p()
    if self.lib.libusb_init(ctypes.byref(self.ctx)) != 0:
      raise TransportError("libusb_init failed")
    self.h = None
    try:
      self._open(vid, pids, uid)
      self.lib.libusb_set_auto_detach_kernel_driver(self.h, 1)
      r = self.lib.libusb_claim_interface(self.h, 0)
      if r < 0:
        raise TransportError(f"libusb_claim_interface failed ({r}) on {self.location}; "
                             "is another process using the Panda?")
      self.claimed = True
    except BaseException:
      self.close()
      raise

  def _open(self, vendor, pids, uid):
    lib = self.lib
    lst = ctypes.POINTER(ctypes.c_void_p)()
    n = lib.libusb_get_device_list(self.ctx, ctypes.byref(lst))
    if n < 0:
      raise TransportError(f"libusb_get_device_list failed ({n})")
    cands = []  # (serial, (handle, pid, location))
    inaccessible = []
    try:
      for i in range(n):
        dev = ctypes.c_void_p(lst[i])
        desc = ctypes.create_string_buffer(USB_DEVICE_DESC.size)
        if lib.libusb_get_device_descriptor(dev, desc) != 0:
          continue
        f = USB_DEVICE_DESC.unpack(desc.raw)
        vid, pid, iserial = f[7], f[8], f[12]
        if vid != vendor or pid not in pids:
          continue
        loc = (f"bus {lib.libusb_get_bus_number(dev)} addr {lib.libusb_get_device_address(dev)} "
               f"port {lib.libusb_get_port_number(dev)} PID {pid:#06x}")
        h = ctypes.c_void_p()
        rc = lib.libusb_open(dev, ctypes.byref(h))
        if rc != 0 or not h.value:
          inaccessible.append(f"{loc} (libusb_open={rc})")
          continue
        buf = ctypes.create_string_buffer(128)
        r = lib.libusb_get_string_descriptor_ascii(h, iserial, buf, len(buf)) if iserial else -1
        serial = buf.raw[:r].decode("ascii", "replace").strip().lower() if r > 0 else ""
        cands.append((serial, (h.value, pid, loc)))
    finally:
      lib.libusb_free_device_list(lst, 1)
    if inaccessible:
      for _, (h, _, _) in cands:
        lib.libusb_close(h)
      raise TransportError(
        f"USB device(s) detected but inaccessible (busy/permission): {', '.join(inaccessible)}; "
        f"refusing to pick another device or fall back to SPI"
      )
    picked = None
    try:
      picked = choose(cands, uid, f"USB device (VID {vendor:#06x}, PID {'/'.join(f'{p:#06x}' for p in pids)})")
    finally:
      for _, (h, _, _) in cands:
        if picked is None or h != picked[0]:
          lib.libusb_close(h)
    self.h, self.pid, self.location = picked
    serial = next(s for s, c in cands if c is picked)
    self.uid = bytes.fromhex(serial) if len(serial) == 24 and all(c in "0123456789abcdef" for c in serial) else None

  def usb_path(self):
    """Stable bus and hub port chain across a USB reset (device addresses change)."""
    dev = self.lib.libusb_get_device(self.h)
    ports = (ctypes.c_uint8 * 8)()
    n = self.lib.libusb_get_port_numbers(dev, ports, len(ports))
    if n <= 0:
      raise TransportError("cannot identify the USB port chain")
    return self.lib.libusb_get_bus_number(dev), bytes(ports[:n])

  def close(self):
    if self.h:
      if getattr(self, "claimed", False):
        self.lib.libusb_release_interface(self.h, 0)
      self.lib.libusb_close(self.h)
      self.h = None
    if self.ctx:
      self.lib.libusb_exit(self.ctx)
      self.ctx = None


class LibUsbTransport(UsbInterface):
  """One Panda on USB. Enumerates every VID 0x3801 device with an allowed PID and picks it by MCU UID
  (the USB iSerialNumber string, which the app and the stock bootstub both build from UID_BASE)."""

  kind = "usb"

  def __init__(self, pids=(APP_PID, BOOTSTUB_PID), uid=None, timeout_ms=500):
    super().__init__(VID, pids, uid)
    self.timeout_ms = timeout_ms
    try:
      hw = self.control_in(0xC1, 0, 0, 1)
      if len(hw) != 1 or hw[0] not in USB_HW:
        raise TransportError(f"USB device {self.location} reports hw_type {hw.hex()}, not a Black/Dos/Tres Panda")
      self.hw_type = hw[0]
    except BaseException:
      self.close()
      raise

  @property
  def bootstub(self):
    return self.pid == BOOTSTUB_PID

  def control_in(self, request, value=0, index=0, length=64, timeout_ms=None):
    buf = ctypes.create_string_buffer(max(length, 1))
    r = self.lib.libusb_control_transfer(self.h, REQ_IN, request, value, index, buf, length,
                                         timeout_ms or self.timeout_ms)
    if r < 0:
      raise TransportError(f"USB control IN {request:#04x} failed ({r})")
    return buf.raw[:r]

  def control_out(self, request, value=0, index=0, data=b"", timeout_ms=None):
    buf = ctypes.create_string_buffer(bytes(data), max(len(data), 1))
    r = self.lib.libusb_control_transfer(self.h, REQ_OUT, request, value, index, buf, len(data),
                                         timeout_ms or self.timeout_ms)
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

  def bulk_out_ep2(self, data, timeout_ms=2000):
    if not self.bootstub:
      raise BootstubOnly("EP2 bulk OUT is only allowed in the bootstub softloader (PID 0xDDEE)")
    buf = ctypes.create_string_buffer(bytes(data), len(data))
    got = ctypes.c_int(0)
    r = self.lib.libusb_bulk_transfer(self.h, EP2_OUT, buf, len(data), ctypes.byref(got), timeout_ms)
    if r < 0 or got.value != len(data):
      raise TransportError(f"USB EP2 bulk OUT failed ({r}, {got.value}/{len(data)} B)")


# ------------------------------------------------------------------ SPI (spidev ioctl)

SPI_IOC_MESSAGE_1 = 0x40206B00   # _IOW('k', 0, struct spi_ioc_transfer[1]) (32 B)
SPI_IOC_WR_MODE = 0x40016B01
SPI_IOC_WR_BITS_PER_WORD = 0x40016B03
SPI_IOC_WR_MAX_SPEED_HZ = 0x40046B04


class SpidevXfer:
  """One full-duplex spidev transfer per call (Linux only). Holds an exclusive flock on the spidev
  node for its whole lifetime, so no other process can interleave frames with ours (a request and
  its response are separate transfers)."""

  def __init__(self, path=SPI_DEV, speed_hz=30_000_000):
    self.fd = os.open(path, os.O_RDWR)
    try:
      try:
        fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
      except BlockingIOError:
        raise TransportError(f"{path} is in use by another process") from None
      self.speed_hz = speed_hz
      fcntl.ioctl(self.fd, SPI_IOC_WR_MODE, struct.pack("B", 0))
      fcntl.ioctl(self.fd, SPI_IOC_WR_BITS_PER_WORD, struct.pack("B", 8))
      fcntl.ioctl(self.fd, SPI_IOC_WR_MAX_SPEED_HZ, struct.pack("<I", speed_hz))
    except BaseException:
      os.close(self.fd)
      self.fd = None
      raise

  def __call__(self, tx):
    n = len(tx)
    txb = ctypes.create_string_buffer(bytes(tx), n)
    rxb = ctypes.create_string_buffer(n)
    msg = struct.pack("<QQIIHBBBBBB", ctypes.addressof(txb), ctypes.addressof(rxb), n, self.speed_hz,
                      0, 8, 0, 0, 0, 0, 0)
    fcntl.ioctl(self.fd, SPI_IOC_MESSAGE_1, msg)
    return rxb.raw

  def close(self):
    if self.fd is not None:
      os.close(self.fd)  # also drops the flock
      self.fd = None


class SpiTransport:
  """Panda SPI framing (firmware/bsp/drivers/spi.h). `xfer(tx: bytes) -> rx: bytes` does one
  full-duplex transfer; it defaults to /dev/spidev0.0 and is injectable for tests."""

  kind = "spi"

  def __init__(self, xfer=None, path=SPI_DEV, timeout_s=0.5, retry_sleep_s=0.0005):
    self.xfer = xfer if xfer is not None else SpidevXfer(path)
    self.timeout_s = timeout_s
    self.retry_sleep_s = retry_sleep_s
    self.retries = 0
    try:
      info = self._transact(SPI_ENDPOINT_INFO, b"", 14)
      if len(info) < 14:
        raise TransportError("SPI info endpoint returned a short reply")
    except BaseException:
      self.close()
      raise
    self.uid, self.hw_type = info[:12], info[12]
    self.pid = 0xDD00 | info[13]

  @property
  def bootstub(self):
    return self.pid == BOOTSTUB_PID

  def _transact(self, endpoint, data, max_rx, timeout_ms=None):
    rx_len = max_rx + SPI_RESP_OVERHEAD
    pkt_id = random.getrandbits(32)  # fresh per request, kept for its retries (reply cache key)
    hdr = struct.pack("<BIHH", endpoint, pkt_id, len(data), rx_len) + bytes(data)
    req = hdr + struct.pack("<I", crc32(hdr))
    deadline = time.monotonic() + (timeout_ms / 1000 if timeout_ms else self.timeout_s)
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

  def control_in(self, request, value=0, index=0, length=64, timeout_ms=None):
    return self._transact(0x00, struct.pack("<BHHH", request, value, index, length), length, timeout_ms)

  def bulk_in(self, length=SPI_CAN_READ_MAX_LEN, timeout_ms=None):
    return self._transact(0x01, b"", min(length, SPI_CAN_READ_MAX_LEN))

  def bulk_out_ep2(self, data, timeout_ms=2000):
    if not self.bootstub:
      raise BootstubOnly("SPI endpoint 2 OUT is only allowed in the bootstub softloader")
    self._transact(0x02, data, 0, timeout_ms)

  def close(self):
    close = getattr(self.xfer, "close", None)
    if close:
      close()


# ------------------------------------------------------------------ mock (unit tests)

class MockPanda:
  """In-memory Panda (app firmware + bootstub softloader) shared across MockTransport connections."""

  SECTORS = {3: 12, 6: 12, 9: 8}  # sectors the bootstub's flash_erase_sector accepts (F4 / H7)
  APP_BASE = {3: 0x08004000, 6: 0x08004000, 9: 0x08020000}

  def __init__(self, hw_type=6, version=b"fsd-hybrid-m2a", stock=False, uid=None):
    self.hw_type = hw_type
    self.version = version
    self.version_after_flash = b"fsd-hybrid-m2a"
    self.stock = stock            # stock Comma Panda firmware: 0xD1 reboots at once, no gate byte
    self.uid = uid or bytes(range(1, 13))
    self.prog_ptr = 0             # flasher.h prog_ptr (NULL until 0xB1)
    self.timeouts = []            # (mode, request, timeout_ms) as the host asked for them
    self.micros = 0
    self.connected = True
    self.mode = "app"
    self.maint_unlocked = True
    self.status = {"hw_type": hw_type, "state": 2, "voltage_mv": 12000, "flags": 0x3}
    self.telemetry = deque()      # packed FsdTelemetryV1
    self.steer = deque()          # packed FsdSteerEventV1
    self.mirror = bytearray()     # CANPacket_t wire stream
    self.config = protocol.CONFIG.pack({"deadzone_nm": 0.5})
    self.cfg_stage = bytearray(self.config)
    self.allow_m3_coop = True     # FSD_ALLOW_M3_COOP: False mimics an M2a image (0xA5 rejects enabled != 0)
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

  def _apply_config(self, cfg):
    stage = protocol.CONFIG.pack(cfg)
    self.config, self.cfg_stage = stage, bytearray(stage)
    flags = self.status["flags"] & ~((1 << 3) | (1 << 8) | (1 << 9) | (1 << 10))
    flags |= (1 << 3) if cfg["enabled"] else 0
    flags |= {1: (1 << 8), 2: (1 << 9)}.get(cfg["nag_mode"], 0)
    flags |= (1 << 10) if cfg["arm_while_ap_active"] else 0
    self.status["flags"] = flags
    return b"\x00"

  def control(self, t, req, value, index):
    self.requests.append((self.mode, req, value, index))
    if self.mode == "bootstub":  # flasher.h: prog_ptr is copied into resp[8:12] before the switch
      resp = bytearray(12)
      resp[0], resp[2], resp[3] = 0xFF, req, (~req) & 0xFF
      resp[4:8] = b"\xde\xad\xd0\x0d"
      struct.pack_into("<I", resp, 8, self.prog_ptr)
      if req == 0xB0:
        resp[1] = 0xFF
      elif req == 0xB1:
        if self.flash_locked:
          self.flash_locked = False
          resp[1] = 0xFF
        self.prog_ptr = self.APP_BASE[self.hw_type]
        self.flash = bytearray()
      elif req == 0xB2:
        if 0 < value < self.SECTORS[self.hw_type] and not self.flash_locked:
          self.erased.append(value)
          resp[1] = 0xFF
      elif req == 0xC1:
        return bytes([self.hw_type])
      elif req == 0xC3:
        return self.uid
      elif req == 0xD8:
        self.version = self.version_after_flash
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
    if req == 0xA4:  # same gate order as hybrid_bridge.h: maintenance lock, then offset check
      if not self.maint_unlocked:
        return b"\x01"
      if value & 1 or value + 2 > len(self.config):
        return b"\x03"
      self.cfg_stage[value:value + 2] = struct.pack("<H", index)
      return b"\x00"
    if req == 0xA5:
      stage, self.cfg_stage = bytes(self.cfg_stage), bytearray(self.config)
      # stage[6] = enabled, stage[88] = nag_mode, stage[89] = arm_while_ap_active: M2a rejects any non-zero
      if not self.allow_m3_coop and (stage[6] or stage[88] or stage[89]):
        return b"\x02"
      if not self.maint_unlocked:
        return b"\x01"
      try:
        cfg = protocol.CONFIG.unpack(stage)
      except ProtocolError:
        return b"\x03"
      if (cfg["nag_mode"] not in (0, 1, 2) or cfg["arm_while_ap_active"] not in (0, 1)
          or list(cfg["nag_reserved"]) != [0, 0]):
        return b"\x03"
      return self._apply_config(cfg)
    if req == 0xA6:
      if value not in (0, 1, 0xFF) or index not in (0, 1, 2, 0xFF):
        return b"\x03"
      if not self.allow_m3_coop and (value == 1 or index in (1, 2)):
        return b"\x02"
      cfg = protocol.CONFIG.unpack(self.config)
      if value != 0xFF:
        cfg["enabled"] = value
        if value == 0 and self.status["state"] == 3:
          self.status["state"] = 4
      if index != 0xFF:
        cfg["nag_mode"] = index
      return self._apply_config(cfg)
    if req == 0xA7:
      if value not in (0, 1, 0xFF) or index not in (0, 0xFF):
        return b"\x03"
      if not self.allow_m3_coop and value == 1:
        return b"\x02"
      cfg = protocol.CONFIG.unpack(self.config)
      if value != 0xFF:
        cfg["arm_while_ap_active"] = value
      return self._apply_config(cfg)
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
    if req in (0xD1, 0xD8):
      if self.stock and req == 0xD1:
        self._reboot("bootstub")
        raise TransportError("device reset")
      if self.status["state"] in (3, 4):
        return b"\x01"
      if req == 0xD1 and value > 1:
        return b"\x03"
      self._reboot("bootstub" if req == 0xD1 else "app")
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
      raise NoPanda("mock Panda unplugged")
    panda.pending_disconnect = False
    self.p = panda
    self.pid = BOOTSTUB_PID if panda.mode == "bootstub" else APP_PID
    self.uid = panda.uid   # what the USB iSerialNumber / SPI info endpoint reports
    self.hw_type = panda.hw_type
    self.staged = None
    self.closed = False

  @classmethod
  def open_one(cls, pandas, pids, uid=None):
    """Same selection rule as LibUsbTransport over several mock Pandas on one bus."""
    present = [(p.uid.hex(), p) for p in pandas
               if p.connected and (BOOTSTUB_PID if p.mode == "bootstub" else APP_PID) in pids]
    return cls(choose(present, uid, "mock Panda"))

  @property
  def bootstub(self):
    return self.pid == BOOTSTUB_PID

  def _check(self):
    if self.closed or not self.p.connected or self.p.pending_disconnect:
      raise TransportError("mock Panda disconnected")

  def control_in(self, request, value=0, index=0, length=64, timeout_ms=None):
    self._check()
    self.p.timeouts.append((self.p.mode, request, timeout_ms))
    return self.p.control(self, request, value, index)[:length]

  def bulk_in(self, length=4096, timeout_ms=None):
    self._check()
    out = bytes(self.p.mirror[:length])
    del self.p.mirror[:length]
    return out

  def bulk_out_ep2(self, data, timeout_ms=2000):
    self._check()
    if not self.bootstub:
      raise BootstubOnly("EP2 bulk OUT is only allowed in the bootstub softloader")
    self.p.timeouts.append((self.p.mode, "ep2", timeout_ms))
    self.p.flash += data
    self.p.prog_ptr += len(data)

  def close(self):
    self.closed = True


# ------------------------------------------------------------------ transport selection

def _open_spi(pids, uid, hw_types):
  if not os.path.exists(SPI_DEV):
    raise NoPanda(f"{SPI_DEV} not present")
  try:
    t = SpiTransport()
  except TransportError:
    raise
  except OSError as e:
    raise TransportError(f"SPI open failed: {e}") from e
  err = None
  if t.hw_type not in hw_types:
    err = NoPanda(f"SPI device reports hw_type {t.hw_type}, not {'/'.join(map(str, hw_types))}")
  elif t.pid not in pids:
    err = TransportError(f"SPI Panda PID {t.pid:#06x} not in {[hex(p) for p in pids]}")
  elif uid is not None and t.uid.hex() != uid.lower():
    err = NoPanda(f"SPI Panda UID {t.uid.hex()} is not {uid}")
  if err:
    t.close()
    raise err
  return t


def open_transport(kind="auto", pids=(APP_PID, BOOTSTUB_PID), uid=None):
  """Open one Panda link (uid: MCU UID hex = USB serial, required when several Pandas are attached).
  auto: USB first (C3 Dos is USB-only, and a C3 also has /dev/spidev0.0, so that node proves
  nothing); SPI only when no USB Panda is attached and the SPI device answers as a Tres (hw_type 9)."""
  if kind == "auto":
    try:
      return LibUsbTransport(pids=pids, uid=uid)
    except NoPanda as usb_err:  # busy / ambiguous / unsupported USB device: raised, never SPI
      try:
        return _open_spi(pids, uid, (TRES_HW,))
      except NoPanda as spi_err:
        raise NoPanda(f"no Panda found: USB: {usb_err}; SPI: {spi_err}") from None
  if kind == "usb":
    return LibUsbTransport(pids=pids, uid=uid)
  if kind == "spi":
    return _open_spi(pids, uid, C3_HW)
  raise ValueError(f"unknown transport {kind!r}")


# ------------------------------------------------------------------ runtime modes and parked config

def _gate(r):
  if len(r) != 1 or r[0] not in protocol.GATE_NAMES:
    raise ProtocolError(f"gate reply: {r!r}, expected 1 valid gate byte")
  return r[0]


def set_runtime_modes(transport, enabled=None, nag_mode=None):
  """Select either or both runtime modes atomically. None leaves a field unchanged."""
  if enabled not in (None, 0, 1) or nag_mode not in (None, 0, 1, 2):
    raise ValueError("invalid runtime mode")
  return _gate(transport.control_in(0xA6, 0xFF if enabled is None else int(enabled),
                                    0xFF if nag_mode is None else int(nag_mode), 1))


def set_arm_policy(transport, arm_while_ap):
  """Test option (0xA7): True opens the relay even while OEM AP/FSD is active. RAM only, any state.
  Returns the 1-byte gate code, or None when older firmware replies with 0 bytes (unsupported)."""
  if arm_while_ap not in (0, 1):  # bools compare equal to 0/1
    raise ValueError("invalid arm policy")
  r = transport.control_in(0xA7, int(arm_while_ap), 0, 1)
  if len(r) == 0:
    return None
  return _gate(r)


def read_assist(transport, lighting):
  size = 35 if lighting else 30
  raw = transport.control_in(0xA9, int(lighting), 0, size)
  if len(raw) != size or raw[0] & ~3:
    raise ProtocolError("invalid assist reply")
  offsets = {str(i * 5): n for i, n in enumerate(struct.unpack("29b", raw[1:30]), 1) if n != 127}
  obj = {"ambient": bool(raw[0] & 1), "auto_speed": bool(raw[0] & 2), "offsets": offsets}
  if lighting:
    obj.update(day_pct=raw[30], night_pct=raw[31], color="#" + raw[32:].hex().upper())
  else:
    obj.update(common.LIGHT_DEFAULTS)
  try:
    common.validate_assist(obj)
  except ValueError as e:
    raise ProtocolError(str(e)) from e
  return obj


def set_assist(transport, obj, lighting):
  common.validate_assist(obj)
  gate = _gate(transport.control_in(0xAA, 0, 0, 1))
  for limit, offset in obj["offsets"].items():
    if gate:
      return gate
    gate = _gate(transport.control_in(0xAA, int(limit), offset & 0xffff, 1))
  if lighting:
    for index, value in enumerate((obj["day_pct"], obj["night_pct"], *bytes.fromhex(obj["color"][1:])), 0x100):
      if gate:
        return gate
      gate = _gate(transport.control_in(0xAA, index, value, 1))
  flags = int(obj["ambient"]) | (int(obj["auto_speed"]) << 1)
  return gate or _gate(transport.control_in(0xAB, flags, 0, 1))


def set_config_fields(transport, **updates):
  """Update one or more FsdHybridConfig fields in a single parked-only 0xA3 -> 0xA4 x48 -> 0xA5 commit.
  Returns the gate code (0 OK, 1 LOCKED_DRIVING, 2 DISABLED_IN_ROUTE1, 3 UNKNOWN_CMD); stops at the
  first refused word. Deliberately not a PandaMonitorClient method: that client stays read-only."""
  cfg = protocol.CONFIG.unpack(transport.control_in(0xA3, 0, 0, 64) + transport.control_in(0xA3, 1, 0, 32))
  cfg.update(updates)
  data = protocol.CONFIG.pack(cfg)
  for off in range(0, len(data), 2):
    gate = _gate(transport.control_in(0xA4, off, struct.unpack_from("<H", data, off)[0], 1))
    if gate:
      return gate
  return _gate(transport.control_in(0xA5, 0, 0, 1))


def set_coop_enabled(transport, enabled):
  """Flip FsdHybridConfig.enabled only (see set_config_fields)."""
  return set_config_fields(transport, enabled=1 if enabled else 0)


def set_nag_mode(transport, mode_int):
  """Set FsdHybridConfig.nag_mode (0 OFF / 1 KILL / 2 SL) only (see set_config_fields)."""
  return set_config_fields(transport, nag_mode=int(mode_int))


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

  def settings_status(self):
    state = self._exact(0xAC, 1)[0]
    if state not in (0, 1, 2):
      raise ProtocolError(f"invalid settings status {state}")
    return state

  def reset_settings(self):
    return _gate(self._ctl(0xAD, 0x5253, 0, 1))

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
    return protocol.CONFIG.unpack(self._exact(0xA3, 64, 0) + self._exact(0xA3, 32, 1))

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
