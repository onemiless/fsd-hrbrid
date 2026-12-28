"""Flash a bootstub-signed fsd-hybrid image into a Black (3), C3 Dos (6) or C3X Tres (9) Panda
through the stock Comma bootstub softloader (flasher.h). Python 3 stdlib only.

  python3 -m host.flash_panda firmware/build/fsd_hybrid_dos_f4.bin.signed [--transport usb|spi]
      [--pub firmware/tools/certs/debug.pub] [--dry-run] [--skip-bootstub-enter | --gpio-bootstub] [--uid UID]
      [--expect-version fsd-hybrid-]

Order (nothing touches flash before every check has passed):
  1. validate the .bin.signed offline (exact bootstub.c rules + RSA-1024/SHA-1 signature);
  2. read hw_type (0xC1) and refuse an image for another board;
  3. app firmware (0xDDCC): 0xD1 param1=1. fsd-hybrid answers with a 1-byte gate (non-zero =
     refused). Stock firmware reboots immediately. Optional C3 Dos GPIO recovery uses ROM DFU instead.
  4. reconnect only to the same Panda (PID 0xDDEE, same MCU UID, same hw_type); refuse to start when
     several Pandas are attached and no --uid picks one;
  5. bootstub: echo 0xB0, unlock 0xB1 (prog_ptr must be the app base), erase sectors 1..last_sector
     (never sector 0, Black settings sectors 5/6, or provisioning sectors >= 7), write over EP2 in 512 B
     chunks, check prog_ptr, reset 0xD8;
  6. wait for the same Panda's app, check the 0xD6 version prefix and a CRC-valid 0xA2 FsdFwStatusV1.
"""

import argparse
import ctypes
import importlib.util
import struct
import sys
import time
from contextlib import ExitStack, closing
from itertools import accumulate
from pathlib import Path

from host import panda_client as pc
from host import protocol

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_PUB = ROOT / "firmware" / "tools" / "certs" / "debug.pub"
FLASHER_MAGIC = b"\xde\xad\xd0\x0d"
CHUNK = 512
K = 1024
F4_SECTORS = [16 * K] * 4 + [64 * K] + [128 * K] * 2
BOARDS = {
  3: {"name": "Black (STM32F413)", "base": 0x08004000, "sectors": F4_SECTORS[:5]},
  6: {"name": "Dos (STM32F413)", "base": 0x08004000, "sectors": F4_SECTORS},
  9: {"name": "Tres (STM32H725)", "base": 0x08020000, "sectors": [128 * K] * 7},
}


class FlashError(RuntimeError):
  pass


def _verify_signed():
  spec = importlib.util.spec_from_file_location("verify_signed", ROOT / "firmware" / "tools" / "verify_signed.py")
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod


def validate_image(img, pub_path):
  """Offline bootstub checks. Returns the hw_type the image is built for."""
  vs = _verify_signed()
  e, n = vs.load_ssh_rsa_pub(pub_path)
  if len(img) < 8:
    raise FlashError("image too short")
  (reset,) = struct.unpack_from("<I", img, 4)
  hw = 9 if (reset & ~1) >= BOARDS[9]["base"] else 6  # Reset_Handler lies just above the app base
  errors = vs.check(img, e, n, BOARDS[hw]["base"])
  if errors:
    raise FlashError("image rejected: " + "; ".join(errors))
  # Black and Dos share an app base. Only the signed body identifies Black.
  if (hw == 6) and b"fsd-hybrid-black-" in img[4:-vs.RSANUMBYTES - 8]:
    return 3
  return hw


def last_sector_for(size, sectors):
  """Panda's rule: the first sector whose cumulative app size (from sector 1) exceeds the image."""
  last = next((i + 1 for i, v in enumerate(accumulate(sectors[1:])) if v > size), -1)
  if not 1 <= last < len(sectors):
    raise FlashError(f"image of {size} B exceeds application sectors 1..{len(sectors) - 1}")
  return last


UNLOCK_TIMEOUT_MS = 2000
ERASE_TIMEOUT_MS = 5000   # F413 128 KiB sector erase is up to ~2 s; H7 128 KiB needs margin too
WRITE_TIMEOUT_MS = 2000


def wait_for(open_fn, timeout_s, what, *, pinned=False):
  deadline = time.monotonic() + timeout_s
  while True:
    try:
      return open_fn()
    except pc.TransportError as e:
      # USB reset may briefly show two instances of one UID. Never select either.
      if isinstance(e, pc.AmbiguousPanda) and not pinned:
        raise
      if time.monotonic() > deadline:
        raise FlashError(f"timed out waiting for {what}") from None
      time.sleep(0.25)


GPIO_ROOT = Path("/sys/class/gpio")


def _dfuse_erase_sector1(dfu):
  """DfuSe command block zero, exactly one page erase at the Dos application base."""
  transfer = dfu.lib.libusb_control_transfer
  status = ctypes.create_string_buffer(6)

  def get_status():
    if transfer(dfu.h, 0xA1, 3, 0, 0, status, 6, 1000) != 6:
      raise FlashError("0483:df11 DFU_GETSTATUS failed")
    return status.raw[0], status.raw[4], int.from_bytes(status.raw[1:4], "little")

  error, state, _ = get_status()
  if state == 10:  # dfuERROR on entry
    if transfer(dfu.h, 0x21, 4, 0, 0, None, 0, 1000) != 0:
      raise FlashError("0483:df11 DFU_CLRSTATUS failed")
    error, state, _ = get_status()
  if error or state != 2:
    raise FlashError(f"0483:df11 not idle (status {error}, state {state})")
  command = struct.pack("<BI", 0x41, 0x08004000)
  if transfer(dfu.h, 0x21, 1, 0, 0, command, len(command), 1000) != len(command):
    raise FlashError("0483:df11 Sector 1 erase command failed")
  deadline = time.monotonic() + ERASE_TIMEOUT_MS / 1000
  while True:
    error, state, delay_ms = get_status()
    if error or state not in (3, 4, 5):
      raise FlashError(f"0483:df11 Sector 1 erase failed (status {error}, state {state})")
    if state == 5:  # dfuDNLOAD-IDLE
      return
    delay = max(delay_ms, 1) / 1000
    if time.monotonic() + delay > deadline:
      raise FlashError("0483:df11 Sector 1 erase timed out")
    time.sleep(delay)


def _gpio_bootstub(usb_path, wait_s):
  boot, reset = GPIO_ROOT / "gpio134", GPIO_ROOT / "gpio124"
  for pin in (boot, reset):
    for name in ("direction", "value"):
      if not (pin / name).exists():
        raise FlashError(f"missing C3 sysfs GPIO {pin / name}")

  def pulse():
    (reset / "value").write_text("1")
    time.sleep(0.1)
    (reset / "value").write_text("0")
    time.sleep(0.1)

  try:
    with ExitStack() as cleanup:
      # Restore each output even if a later setup, USB transfer or reset fails.
      for pin in (reset, boot):
        (pin / "direction").write_text("out")
        cleanup.callback((pin / "direction").write_text, "in")
      (boot / "value").write_text("1")
      cleanup.callback(pulse)
      cleanup.callback((boot / "value").write_text, "0")
      pulse()
      rom = wait_for(lambda: pc.UsbInterface(0x0483, (0xDF11,)), wait_s, "ST ROM DFU 0483:df11")
      with closing(rom) as dfu:
        if dfu.usb_path() != usb_path:
          raise FlashError("0483:df11 on a different USB port from the Dos, refusing erase")
        _dfuse_erase_sector1(dfu)
  except OSError as e:
    raise FlashError(f"C3 GPIO / 0483:df11 recovery failed: {e}") from e


def _bootstub_cmd(t, req, value=0, timeout_ms=None, ok_values=(0xFF,)):
  """flasher.h reply: ff <ok> req ~req de ad d0 0d <prog_ptr u32 LE>."""
  r = t.control_in(req, value, 0, 12, timeout_ms=timeout_ms)
  if len(r) != 12 or r[0] != 0xFF or r[2] != req or r[3] != (~req & 0xFF) or r[4:8] != FLASHER_MAGIC:
    raise FlashError(f"bootstub request {req:#04x}: malformed flasher reply {r.hex()}")
  if r[1] not in ok_values:
    raise FlashError(f"bootstub request {req:#04x}: unexpected status {r[1]:#04x} (expected {[hex(v) for v in ok_values]})")
  return r


def _is_flasher_reply(r):
  return len(r) == 12 and r[4:8] == FLASHER_MAGIC


class LegacyBlackBootstub(pc.LibUsbTransport):
  """Legacy BBAA:DDEE exposes board type in bcdDevice instead of request C1."""

  def __init__(self, uid):
    pc.UsbInterface.__init__(self, 0xBBAA, (pc.BOOTSTUB_PID,), uid)
    self.timeout_ms = 500
    try:
      desc = ctypes.create_string_buffer(pc.USB_DEVICE_DESC.size)
      if self.lib.libusb_get_device_descriptor(self.lib.libusb_get_device(self.h), desc) != 0:
        raise pc.TransportError("cannot read legacy bootstub descriptor")
      if pc.USB_DEVICE_DESC.unpack(desc.raw)[7:10] != (0xBBAA, pc.BOOTSTUB_PID, 0x0300):
        raise FlashError("unexpected USB descriptor for legacy Black bootstub")
      _bootstub_cmd(self, 0xC1, ok_values=(0,))
      self.hw_type = 3
    except BaseException:
      self.close()
      raise


def _read_hw(t):
  if isinstance(t, LegacyBlackBootstub):
    return bytes([t.hw_type])
  return t.control_in(0xC1, 0, 0, 1)


def read_uid(t):
  """The Panda's 12-byte MCU UID: the transport's (USB iSerialNumber / SPI info) cross-checked with
  0xC3. A bootstub without 0xC3 answers with a generic flasher reply, which is ignored."""
  uid = getattr(t, "uid", None)
  r = t.control_in(0xC3, 0, 0, 12)
  if len(r) == 12 and not (t.bootstub and _is_flasher_reply(r)):
    if uid is not None and bytes(uid) != r:
      raise FlashError(f"0xC3 UID {r.hex()} differs from the device serial {bytes(uid).hex()}")
    uid = r
  if uid is None or len(uid) != 12:
    raise FlashError("cannot read the Panda's MCU UID (neither USB serial nor 0xC3)")
  return bytes(uid)


def open_pinned(open_fn, pid, uid, hw):
  """Open only the Panda with this PID, MCU UID and hw_type."""
  t = open_fn((pid,), uid.hex())
  try:
    if t.pid != pid:
      raise FlashError(f"expected PID {pid:#06x}, got {t.pid:#06x}")
    got = read_uid(t)
    if got != uid:
      raise FlashError(f"reconnected to UID {got.hex()}, expected {uid.hex()}: refusing")
    h = _read_hw(t)
    if h != bytes([hw]):
      raise FlashError(f"reconnected Panda reports hw_type {h.hex()}, expected {hw}: refusing")
  except BaseException:
    t.close()
    raise
  return t


def flash(img, open_fn, pub_path=DEFAULT_PUB, dry_run=False, skip_enter=False, log=print, wait_s=15.0,
          uid=None, expect_version="fsd-hybrid-", gpio_bootstub=False):
  """open_fn(pids, uid) -> transport (raises TransportError when absent, AmbiguousPanda when several
  Pandas match and uid is None)."""
  img_hw = validate_image(img, pub_path)
  if gpio_bootstub and (img_hw != 6 or skip_enter):
    raise FlashError("--gpio-bootstub requires a C3 Dos image and cannot use --skip-bootstub-enter")
  board = BOARDS[img_hw]
  if len(img) % 4:
    raise FlashError(f"image length {len(img)} is not a multiple of 4 (flash is written in words)")
  last = last_sector_for(len(img), board["sectors"])
  log(f"image OK: {len(img)} B for {board['name']} at {board['base']:#010x}, erase sectors 1..{last}")

  pids = (pc.BOOTSTUB_PID,) if skip_enter else (pc.APP_PID, pc.BOOTSTUB_PID)
  t = open_fn(pids, uid)
  try:
    hw = _read_hw(t)
    if len(hw) != 1 or hw[0] not in BOARDS:
      raise FlashError(f"unexpected hw_type reply {hw.hex()}")
    if hw[0] != img_hw:
      raise FlashError(f"image is for {board['name']} (hw_type {img_hw}) but the Panda is "
                       f"{BOARDS[hw[0]]['name']} (hw_type {hw[0]}): refusing")
    target_uid = read_uid(t)
    if uid is not None and target_uid.hex() != uid.lower():
      raise FlashError(f"opened UID {target_uid.hex()}, asked for {uid}: refusing")
    log(f"Panda hw_type {hw[0]} matches, PID {t.pid:#06x}, UID {target_uid.hex()}")
    if dry_run:
      log("dry run: stopping before the bootloader")
      return 0
    if not t.bootstub:
      if gpio_bootstub:
        if not hasattr(t, "usb_path"):
          raise FlashError("--gpio-bootstub requires a USB Dos")
        if pc.PandaMonitorClient(t).get_status()["state"] in (3, 4):
          raise FlashError("GPIO reset refused during cooperative steering or return")
        usb_path = t.usb_path()
        t.close()
        t = None
        log("C3 GPIO recovery: erasing only Sector 1 via ST ROM DFU 0483:df11")
        _gpio_bootstub(usb_path, wait_s)
      else:
        try:
          r = t.control_in(0xD1, 1, 0, 1)
        except pc.TransportError:
          r = None  # stock firmware reboots straight into the bootstub: the link drops
        if r:
          if r[0] != 0:
            raise FlashError(f"0xD1 refused: gate {r[0]} ({protocol.GATE_NAMES.get(r[0], '?')}); "
                             "stop and disengage cooperative steering before retrying")
        t.close()
        t = None
      log("waiting for the bootstub softloader (0xDDEE) of the same Panda")
      t = wait_for(lambda: open_pinned(open_fn, pc.BOOTSTUB_PID, target_uid, img_hw), wait_s,
                   f"Panda {target_uid.hex()} to re-enumerate as the bootstub", pinned=True)
    elif _read_hw(t) != bytes([img_hw]):
      raise FlashError("bootstub hw_type differs from the image: refusing")

    _bootstub_cmd(t, 0xB0)
    # flasher.h: 0xB1 sets resp[1]=0xFF when newly unlocked, leaves 0x00 if already unlocked
    unlock = _bootstub_cmd(t, 0xB1, timeout_ms=UNLOCK_TIMEOUT_MS, ok_values=(0xFF, 0x00))
    prog_ptr = struct.unpack_from("<I", _bootstub_cmd(t, 0xB0), 8)[0]  # 0xB1 reports the old prog_ptr
    if prog_ptr != board["base"]:
      raise FlashError(f"after unlock prog_ptr is {prog_ptr:#010x}, expected {board['base']:#010x}")
    if unlock[1] == 0x00:
      log("flash was already unlocked (earlier attempt); prog_ptr reset to the app base")
    for sec in range(1, last + 1):
      _bootstub_cmd(t, 0xB2, sec, timeout_ms=ERASE_TIMEOUT_MS)
    log(f"erased sectors 1..{last}, writing {len(img)} B")
    for off in range(0, len(img), CHUNK):
      t.bulk_out_ep2(img[off:off + CHUNK], timeout_ms=WRITE_TIMEOUT_MS)
    end = struct.unpack_from("<I", _bootstub_cmd(t, 0xB0), 8)[0]
    if end != board["base"] + len(img):
      raise FlashError(f"bootstub wrote up to {end:#010x}, expected {board['base'] + len(img):#010x}")
    try:
      t.control_in(0xD8, 0, 0, 12)
    except pc.TransportError:
      pass  # the reset drops the link
    t.close()
    t = None

    log("waiting for the app (0xDDCC) of the same Panda")
    t = wait_for(lambda: open_pinned(open_fn, pc.APP_PID, target_uid, img_hw), wait_s, "the flashed app", pinned=True)
    client = pc.PandaMonitorClient(t)
    version = client.get_version()
    if not version.startswith(expect_version):
      raise FlashError(f"app reports version {version!r}, expected prefix {expect_version!r}")
    status = client.get_status()  # raises ProtocolError on a bad CRC
    if status["hw_type"] != img_hw:
      raise FlashError(f"app reports hw_type {status['hw_type']}")
    log(f"flashed OK: version {version!r}, state {protocol.STATE_NAMES.get(status['state'])}")
    return 0
  finally:
    if t is not None:
      t.close()


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
  ap.add_argument("image", help="bootstub-signed image (.bin.signed)")
  ap.add_argument("--transport", choices=["auto", "usb", "spi"], default="auto")
  ap.add_argument("--pub", default=str(DEFAULT_PUB), help="ssh-rsa public key the bootstub trusts")
  ap.add_argument("--dry-run", action="store_true", help="validate + hw_type check only, no flashing")
  ap.add_argument("--gpio-bootstub", action="store_true", help="C3 Dos bench recovery via GPIO and ROM DFU "
                  "(erases app Sector 1 before entering the bootstub)")
  ap.add_argument("--skip-bootstub-enter", action="store_true", help="Panda is already in the bootstub")
  ap.add_argument("--uid", "--serial", dest="uid", help="MCU UID / USB serial (24 hex) of the Panda to flash; "
                  "required when more than one Panda is attached")
  ap.add_argument("--expect-version", default="fsd-hybrid-", help="required 0xD6 version prefix after flashing")
  args = ap.parse_args(argv)

  def open_link(pids, uid):
    try:
      return pc.open_transport(args.transport, pids, uid)
    except pc.NoPanda:
      if args.transport != "usb" or not args.uid or pids != (pc.BOOTSTUB_PID,):
        raise
      return LegacyBlackBootstub(uid)

  try:
    img = Path(args.image).read_bytes()
    return flash(img, open_link, args.pub,
                 dry_run=args.dry_run, skip_enter=args.skip_bootstub_enter, uid=args.uid,
                 expect_version=args.expect_version, gpio_bootstub=args.gpio_bootstub)
  except (FlashError, protocol.ProtocolError, OSError) as e:  # TransportError is an OSError
    print(f"flash_panda: error: {e}", file=sys.stderr)
    return 1


if __name__ == "__main__":
  sys.exit(main())
