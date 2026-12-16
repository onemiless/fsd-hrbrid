"""Flash a bootstub-signed fsd-hybrid image into a C3 Dos (hw_type 6) or C3X Tres (hw_type 9) Panda
through the stock Comma bootstub softloader (flasher.h). Python 3 stdlib only.

  python3 -m host.flash_panda firmware/build/fsd_hybrid_dos_f4.bin.signed [--transport usb|spi]
      [--pub firmware/tools/certs/debug.pub] [--dry-run] [--skip-bootstub-enter]

Order (nothing touches flash before every check has passed):
  1. validate the .bin.signed offline (exact bootstub.c rules + RSA-1024/SHA-1 signature);
  2. read hw_type (0xC1) and refuse an image whose app base does not belong to that board;
  3. app firmware (0xDDCC): 0xD1 param1=1. fsd-hybrid answers with a 1-byte gate (non-zero =
     maintenance locked: refuse); stock Panda firmware reboots at once (0-byte reply/disconnect);
  4. bootstub (0xDDEE): echo 0xB0, unlock 0xB1, erase sectors 1..last_sector (never sector 0,
     the bootstub, and never sector >= 7, provisioning), write over EP2 in 512 B chunks, reset 0xD8;
  5. wait for the app to come back, check 0xD6 version and a CRC-valid 0xA2 FsdFwStatusV1.
"""

import argparse
import importlib.util
import struct
import sys
import time
from itertools import accumulate
from pathlib import Path

from host import panda_client as pc
from host import protocol

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_PUB = ROOT / "firmware" / "tools" / "certs" / "debug.pub"
FLASHER_MAGIC = b"\xde\xad\xd0\x0d"
CHUNK = 512
K = 1024
BOARDS = {
  6: {"name": "Dos (STM32F413)", "base": 0x08004000, "sectors": [16 * K] * 4 + [64 * K] + [128 * K] * 2},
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
  return hw


def last_sector_for(size, sectors):
  """Panda's rule: the first sector whose cumulative app size (from sector 1) exceeds the image."""
  last = next((i + 1 for i, v in enumerate(accumulate(sectors[1:])) if v > size), -1)
  if not 1 <= last < 7:
    raise FlashError(f"image of {size} B needs last_sector {last}: must be 1..6 "
                     "(sector 0 = bootstub, sector >= 7 = provisioning)")
  return last


def wait_for(open_fn, pids, timeout_s, what):
  deadline = time.monotonic() + timeout_s
  while True:
    try:
      return open_fn(pids)
    except pc.TransportError:
      if time.monotonic() > deadline:
        raise FlashError(f"timed out waiting for {what}") from None
      time.sleep(0.25)


def _bootstub_cmd(t, req, value=0):
  r = t.control_in(req, value, 0, 12)
  if len(r) < 8 or r[4:8] != FLASHER_MAGIC:
    raise FlashError(f"bootstub request {req:#04x}: no flasher magic in reply {r.hex()}")
  return r


def flash(img, open_fn, pub_path=DEFAULT_PUB, dry_run=False, skip_enter=False, log=print, wait_s=15.0):
  """open_fn(pids) -> transport (raises TransportError when absent)."""
  img_hw = validate_image(img, pub_path)
  board = BOARDS[img_hw]
  last = last_sector_for(len(img), board["sectors"])
  log(f"image OK: {len(img)} B for {board['name']} at {board['base']:#010x}, erase sectors 1..{last}")

  pids = (pc.BOOTSTUB_PID,) if skip_enter else (pc.APP_PID, pc.BOOTSTUB_PID)
  t = open_fn(pids)
  try:
    hw = t.control_in(0xC1, 0, 0, 1)
    if len(hw) != 1 or hw[0] not in BOARDS:
      raise FlashError(f"unexpected hw_type reply {hw.hex()}")
    if hw[0] != img_hw:
      raise FlashError(f"image is for {board['name']} (hw_type {img_hw}) but the Panda is "
                       f"{BOARDS[hw[0]]['name']} (hw_type {hw[0]}): refusing")
    log(f"Panda hw_type {hw[0]} matches, PID {t.pid:#06x}")
    if dry_run:
      log("dry run: stopping before the bootloader")
      return 0
    if not t.bootstub:
      try:
        r = t.control_in(0xD1, 1, 0, 1)
      except pc.TransportError:
        r = b""  # stock firmware reboots straight into the bootstub
      if r and r[0] != 0:
        raise FlashError(f"0xD1 refused: gate {r[0]} ({protocol.GATE_NAMES.get(r[0], '?')}); "
                         "park with ignition off (maintenance unlocked) and retry")
      t.close()
      t = None
      log("waiting for the bootstub softloader (0xDDEE)")
      t = wait_for(open_fn, (pc.BOOTSTUB_PID,), wait_s, "the bootstub")
    if t.control_in(0xC1, 0, 0, 1) != bytes([img_hw]):
      raise FlashError("bootstub hw_type differs from the app hw_type: refusing")

    _bootstub_cmd(t, 0xB0)
    _bootstub_cmd(t, 0xB1)
    for sec in range(1, last + 1):
      if _bootstub_cmd(t, 0xB2, sec)[1] != 0xFF:
        raise FlashError(f"erase of sector {sec} failed")
    log(f"erased sectors 1..{last}, writing {len(img)} B")
    for off in range(0, len(img), CHUNK):
      t.bulk_out_ep2(img[off:off + CHUNK])
    try:
      t.control_in(0xD8, 0, 0, 12)
    except pc.TransportError:
      pass  # the reset drops the link
    t.close()
    t = None

    log("waiting for the app (0xDDCC)")
    t = wait_for(open_fn, (pc.APP_PID,), wait_s, "the flashed app")
    client = pc.PandaMonitorClient(t)
    version = client.get_version()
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
  ap.add_argument("--skip-bootstub-enter", action="store_true", help="Panda is already in the bootstub")
  args = ap.parse_args(argv)
  try:
    img = Path(args.image).read_bytes()
    return flash(img, lambda pids: pc.open_transport(args.transport, pids), args.pub,
                 dry_run=args.dry_run, skip_enter=args.skip_bootstub_enter)
  except (FlashError, protocol.ProtocolError, pc.TransportError, OSError) as e:
    print(f"flash_panda: error: {e}", file=sys.stderr)
    return 1


if __name__ == "__main__":
  sys.exit(main())
