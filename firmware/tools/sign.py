#!/usr/bin/env python3
# Vendored from Comma.ai panda board/crypto/sign.py (MIT License).
#
# Copyright (c) 2016, Comma.ai, Inc.
#
# Permission is hereby granted, free of charge, to any person obtaining a copy of this software and
# associated documentation files (the "Software"), to deal in the Software without restriction,
# including without limitation the rights to use, copy, modify, merge, publish, distribute,
# sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all copies or
# substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT
# NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
# NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES
# OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
# CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
#
# Usage: SETLEN=1 sign.py <in.bin> <out.bin.signed> <rsa-1024-private-key.pem>
# fsd-hybrid change: none to the signing logic; only this header was added.
import os
import sys
import struct
import hashlib
import binascii
import base64


def read_der(dat):
  length = dat[1]
  offset = 2
  if length & 0x80:
    length_bytes = length & 0x7f
    length = int.from_bytes(dat[offset:offset + length_bytes], "big")
    offset += length_bytes
  return dat[offset:offset + length], dat[offset + length:]

# increment this to make new hardware not run old versions
VERSION = 2

if __name__ == "__main__":
  with open(sys.argv[3], "rb") as k:
    pem = b"".join(k.read().splitlines()[1:-1])
  der, _ = read_der(base64.b64decode(pem))
  values = []
  while der:
    value, der = read_der(der)
    values.append(int.from_bytes(value, "big"))
  _, rsa_n, _, rsa_d = values[:4]

  with open(sys.argv[1], "rb") as f:
    dat = f.read()

  print("signing", len(dat), "bytes")

  with open(sys.argv[2], "wb") as f:
    if os.getenv("SETLEN") is not None:
      # add the version at the end
      dat += b"VERS" + struct.pack("I", VERSION)
      # add the length at the beginning
      x = struct.pack("I", len(dat)) + dat[4:]
      # mock signature of dat[4:]
      dd = hashlib.sha1(dat[4:]).digest()
    else:
      x = dat
      dd = hashlib.sha1(dat).digest()

    print("hash:", str(binascii.hexlify(dd), "utf-8"))
    dd = b"\x00\x01" + b"\xff" * 0x69 + b"\x00" + dd
    rsa_out = pow(int.from_bytes(dd, byteorder='big', signed=False), rsa_d, rsa_n)
    sig = (hex(rsa_out)[2:].rjust(0x100, '0'))
    x += binascii.unhexlify(sig)
    f.write(x)
