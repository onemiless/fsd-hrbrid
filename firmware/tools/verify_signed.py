#!/usr/bin/env python3
"""Check a bootstub-signed fsd-hybrid image against the exact Panda bootstub.c acceptance rules.

bootstub.c (Comma panda, MIT) accepts the app at _app_start only if:
  len = (int)_app_start[0]           8 <= len <= 0x1000000 - 0x4000 - 4 - 128
  digest = SHA1(&_app_start[1], len - 4)
  u32[2] at _app_start + len - 8     == {"VERS" tag 0x53524556, version >= 2}
  RSA_verify(key, _app_start + len, 128, digest)   RSA-1024, e in {3, 65537},
                                                   PKCS#1 v1.5 00 01 FF*0x69 00 || SHA1
and then jumps to _app_start[1], which must be a Thumb address inside the signed image.

Usage: verify_signed.py --pubkey certs/debug.pub --base 0x08004000 [--raw app.bin] app.bin.signed
"""
import argparse
import base64
import hashlib
import struct
import sys

RSANUMBYTES = 128
VERS_TAG = 0x53524556
MIN_VERSION = 2
MAX_LEN = 0x1000000 - 0x4000 - 4 - RSANUMBYTES


def load_ssh_rsa_pub(path):
  with open(path, "rb") as f:
    blob = base64.b64decode(f.read().split()[1])
  fields = []
  while blob:
    (n,) = struct.unpack(">I", blob[:4])
    fields.append(blob[4:4 + n])
    blob = blob[4 + n:]
  if fields[0] != b"ssh-rsa":
    raise ValueError("not an ssh-rsa key")
  return int.from_bytes(fields[1], "big"), int.from_bytes(fields[2], "big")


def check(img, e, n, base):
  """Return a list of bootstub rule violations (empty means the bootstub would boot it)."""
  errors = []
  if len(img) < 8 + RSANUMBYTES:
    return ["image too short"]
  (length,) = struct.unpack_from("<i", img, 0)  # bootstub reads it as a signed int
  if (length < 8) or (length > MAX_LEN):
    return [f"length word {length} outside [8, {MAX_LEN}]"]
  if len(img) != length + RSANUMBYTES:
    errors.append(f"file is {len(img)} bytes, expected len + 128 = {length + RSANUMBYTES}")
  if len(img) < length + RSANUMBYTES:
    return errors

  tag, version = struct.unpack_from("<II", img, length - 8)
  if tag != VERS_TAG:
    errors.append(f"VERS tag 0x{tag:08x} != 0x{VERS_TAG:08x}")
  if version < MIN_VERSION:
    errors.append(f"version {version} < {MIN_VERSION}")

  (reset,) = struct.unpack_from("<I", img, 4)
  if (reset & 1) == 0:
    errors.append(f"Reset_Handler 0x{reset:08x} lacks the Thumb bit")
  if not (base + 8 <= (reset & ~1) < base + length - 8):
    errors.append(f"Reset_Handler 0x{reset:08x} outside the signed app [0x{base + 8:08x}, 0x{base + length - 8:08x})")

  if e not in (3, 65537) or n.bit_length() != RSANUMBYTES * 8:
    errors.append("public key is not RSA-1024 with e = 3 or 65537")
  sig = int.from_bytes(img[length:length + RSANUMBYTES], "big")
  digest = hashlib.sha1(img[4:length]).digest()
  expected = b"\x00\x01" + b"\xff" * 0x69 + b"\x00" + digest
  if (sig >= n) or (pow(sig, e, n).to_bytes(RSANUMBYTES, "big") != expected):
    errors.append("RSA signature does not verify")
  return errors


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--pubkey", required=True)
  ap.add_argument("--base", required=True, type=lambda s: int(s, 0), help="app flash base (_app_start)")
  ap.add_argument("--raw", help="unsigned .bin the image was built from (body must match)")
  ap.add_argument("signed")
  args = ap.parse_args()

  e, n = load_ssh_rsa_pub(args.pubkey)
  with open(args.signed, "rb") as f:
    img = f.read()

  errors = check(img, e, n, args.base)
  if args.raw and not errors:
    with open(args.raw, "rb") as f:
      raw = f.read()
    (length,) = struct.unpack_from("<i", img, 0)
    if (length != len(raw) + 8) or (img[4:length - 8] != raw[4:]):
      errors.append("signed body differs from the raw .bin")

  # The checker itself must reject a one-bit change anywhere in the signed area
  if not errors:
    for off in (4, len(img) // 2, struct.unpack_from("<i", img, 0)[0] - 1):
      bad = bytearray(img)
      bad[off] ^= 0x01
      if not check(bytes(bad), e, n, args.base):
        errors.append(f"verifier accepted a bit flip at offset {off}")

  if errors:
    for err in errors:
      print(f"{args.signed}: FAIL: {err}")
    return 1
  (length,) = struct.unpack_from("<i", img, 0)
  (reset,) = struct.unpack_from("<I", img, 4)
  print(f"{args.signed}: OK ({len(img)} bytes, signed len {length}, Reset_Handler 0x{reset:08x}, "
        f"VERS {struct.unpack_from('<I', img, length - 4)[0]}, RSA-1024 SHA-1 verified)")
  return 0


if __name__ == "__main__":
  sys.exit(main())
