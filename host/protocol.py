"""Exact binary parsers for the fsd-hybrid firmware <-> host contract (docs/firmware-protocol.md).

Python 3 stdlib only. Every multi-byte field is little-endian; every CRC32 is IEEE 802.3 / zlib
over all bytes before the crc32 field.
"""

import re
import struct
import zlib
from collections import namedtuple


class ProtocolError(ValueError):
  """A record or stream that fails length, magic, version or CRC/checksum validation."""


def crc32(data):
  return zlib.crc32(data) & 0xFFFFFFFF


class Record:
  """A fixed-layout little-endian record sealed by a trailing IEEE CRC32."""

  def __init__(self, name, fmt, fields, magic, version, size):
    self.name = name
    self.st = struct.Struct(fmt)
    self.fields = fields  # [(name, count)]; count > 1 makes a list
    self.magic = magic
    self.version = version
    self.size = size
    if self.st.size != size:
      raise AssertionError(f"{name}: struct is {self.st.size} B, contract says {size} B")

  def unpack(self, data, verify=True):
    data = bytes(data)
    if len(data) != self.size:
      raise ProtocolError(f"{self.name}: {len(data)} bytes, expected {self.size}")
    vals = self.st.unpack(data)
    out, i = {}, 0
    for name, n in self.fields:
      out[name] = list(vals[i:i + n]) if n > 1 else vals[i]
      i += n
    if verify:
      if out["magic"] != self.magic or out["version"] != self.version:
        raise ProtocolError(f"{self.name}: magic/version {out['magic']:#x}/{out['version']} "
                            f"!= {self.magic:#x}/{self.version}")
      if out["crc32"] != crc32(data[:-4]):
        raise ProtocolError(f"{self.name}: CRC32 mismatch")
    return out

  def pack(self, rec):
    """Pack a dict (missing fields = 0), setting magic, version and crc32."""
    rec = dict(rec, magic=self.magic, version=self.version, crc32=0)
    vals = []
    for name, n in self.fields:
      v = rec.get(name, [0] * n if n > 1 else 0)
      vals += list(v) if n > 1 else [v]
    body = self.st.pack(*vals)[:-4]
    return body + struct.pack("<I", crc32(body))


def _f(*names):
  return [(n, 1) for n in names]


FW_STATUS = Record("FsdFwStatusV1", "<HBBBBBBIHHIIIHHHH3I3II",
                   _f("magic", "version", "hw_type", "state", "steer_proto", "harness_status", "relay_driven",
                      "fault_mask", "flags", "voltage_mv", "uptime_s", "rx_overflow_cnt", "tx_overflow_cnt",
                      "telem_overflow_cnt", "steer_evt_overflow_cnt", "host_rejected_cnt", "can_init_diag")
                   + [("can_rx_cnt", 3), ("can_fwd_cnt", 3), ("crc32", 1)],
                   magic=0x4657, version=1, size=64)

TELEMETRY_FIELDS = (
  "magic", "version", "state", "seq", "ts_us", "fault_mask", "flags", "steer_proto", "steer_ctrl_type",
  "fsd_angle_deg", "out_angle_deg", "override_angle_deg", "meas_angle_deg", "driver_torque_nm",
  "v_ego_mps", "v_esp_mps", "das_set_speed_kph", "das_accel_min_mps2", "das_accel_max_mps2",
  "das_autopilot_state", "das_alc_state", "das_hands_on_state", "das_acc_state", "das_aeb_event",
  "epas_hands_on_level", "epas_eac_status", "epas_eac_error", "gear", "blinkers", "blindspot",
  "fused_speed_limit_kph", "voltage_mv", "accel_pedal_pos_pct", "speed_units_kph",
  "rx_invalid_cnt", "host_rejected_cnt", "host_overflow_cnt", "crc32")
TELEMETRY = Record("FsdTelemetryV1", "<HBBIIIHBB5f5f12BHBBIIII", _f(*TELEMETRY_FIELDS),
                   magic=0x4654, version=2, size=92)

STEER_EVENT_FIELDS = (
  "magic", "version", "state", "seq", "ts_us", "counter", "guard_reason", "dest_bus", "modified",
  "steer_proto", "ctrl_type", "steer_diag", "orig_angle_01deg", "out_angle_01deg", "override_01deg",
  "meas_angle_01deg", "driver_torque_cnm", "v_ego_cms", "crc32")
STEER_EVENT = Record("FsdSteerEventV1", "<HBBIIBBbBBBH5hHI", _f(*STEER_EVENT_FIELDS),
                     magic=0x4653, version=1, size=36)

CONFIG = Record("FsdHybridConfig", "<IHBB8f5f5fII4BI",
                _f("magic", "version", "enabled", "force_steering_proto", "deadzone_nm", "coop_max_torque_nm",
                   "disengage_torque_nm", "coop_max_lat_accel_mps2", "slew_gain_away_deg_s_nm",
                   "slew_gain_center_deg_s_nm", "min_return_rate_deg_s", "return_snap_deg")
                + [("override_cap_speeds_mps", 5), ("override_cap_deg", 5)]
                + _f("max_intervention_ms", "arming_healthy_ms")
                + [("nag_mode", 1), ("arm_while_ap_active", 1), ("nag_reserved", 2)]
                + _f("crc32"),
                magic=0x46534448, version=2, size=96)

# Panda can_health_t (firmware/bsp/health.h, packed, 64 B), reply of 0xC2
CAN_HEALTH = struct.Struct("<BIBBBBBBBBIIIIIIIHHBBBIIII")
CAN_HEALTH_FIELDS = (
  "bus_off", "bus_off_cnt", "error_warning", "error_passive", "last_error", "last_stored_error",
  "last_data_error", "last_data_stored_error", "receive_error_cnt", "transmit_error_cnt", "total_error_cnt",
  "total_tx_lost_cnt", "total_rx_lost_cnt", "total_tx_cnt", "total_rx_cnt", "total_fwd_cnt",
  "total_tx_checksum_error_cnt", "can_speed", "can_data_speed", "canfd_enabled", "brs_enabled",
  "canfd_non_iso", "irq0_call_rate", "irq1_call_rate", "irq2_call_rate", "can_core_reset_cnt")
assert CAN_HEALTH.size == 64


def parse_can_health(data):
  if len(data) != CAN_HEALTH.size:
    raise ProtocolError(f"can_health_t: {len(data)} bytes, expected 64")
  return dict(zip(CAN_HEALTH_FIELDS, CAN_HEALTH.unpack(bytes(data))))


# CSV columns written by the monitor daemon (all record fields except framing)
TELEMETRY_CSV_FIELDS = [f for f in TELEMETRY_FIELDS if f not in ("magic", "version", "crc32")]
STEER_EVENT_CSV_FIELDS = [f for f in STEER_EVENT_FIELDS if f not in ("magic", "version", "crc32")]

# ------------------------------------------------------------------ CANPacket_t wire stream

DLC_TO_LEN = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)
LEN_TO_DLC = {n: i for i, n in enumerate(DLC_TO_LEN)}
CAN_HEADER_LEN = 6

CanFrame = namedtuple("CanFrame", "bus addr data extended returned rejected fd")


def pack_can_packet(bus, addr, data, extended=False, returned=False, rejected=False, fd=False):
  """Encode one CANPacket_t wire record (used by tests and the mock transport)."""
  data = bytes(data)
  dlc = LEN_TO_DLC[len(data)]
  hdr = bytearray(struct.pack("<BIB", (dlc << 4) | ((bus & 7) << 1) | int(fd),
                              (addr << 3) | (int(extended) << 2) | (int(returned) << 1) | int(rejected), 0))
  chk = 0
  for b in bytes(hdr) + data:
    chk ^= b
  hdr[5] = chk
  return bytes(hdr) + data


class CanStreamParser:
  """Reassembles the EP1 / SPI endpoint 1 mirror stream; records may span transfers.

  A record whose XOR checksum fails cannot be re-synchronized (the stream has no marker): the
  parser drops its buffer, counts the error and sets `needs_reset`, so the caller sends 0xC0 to
  restart the firmware's record framing."""

  def __init__(self):
    self.buf = bytearray()
    self.checksum_errors = 0
    self.frames = 0
    self.needs_reset = False

  def reset(self):
    self.buf.clear()
    self.needs_reset = False

  def feed(self, chunk):
    self.buf += chunk
    out, i, buf = [], 0, self.buf
    while len(buf) - i >= CAN_HEADER_LEN:
      b0 = buf[i]
      n = DLC_TO_LEN[b0 >> 4]
      if len(buf) - i < CAN_HEADER_LEN + n:
        break
      rec = buf[i:i + CAN_HEADER_LEN + n]
      chk = 0
      for b in rec:
        chk ^= b
      if chk != 0:
        self.checksum_errors += 1
        self.needs_reset = True
        self.buf = bytearray()
        return out
      (w,) = struct.unpack_from("<I", rec, 1)
      out.append(CanFrame((b0 >> 1) & 7, w >> 3, bytes(rec[CAN_HEADER_LEN:]), bool(w & 4), bool(w & 2),
                          bool(w & 1), bool(b0 & 1)))
      i += CAN_HEADER_LEN + n
    del buf[:i]
    self.frames += len(out)
    return out


# ------------------------------------------------------------------ human-readable enums

STATE_NAMES = {0: "BOOT_BYPASS", 1: "ARMING_WAIT", 2: "PASSTHROUGH", 3: "COOP_ACTIVE", 4: "COOP_RETURNING",
               5: "FAULT_BYPASS"}
GUARD_NAMES = {
  0: "NONE", 1: "BAD_CHECKSUM", 2: "PROTO_UNKNOWN", 3: "ELK", 4: "AEB", 5: "AUTOPARK", 6: "SUMMON",
  7: "BRAKE", 8: "DRIVER_OVERRIDE", 9: "REENTRY_LATCH", 10: "CONFIG_DISABLED", 11: "RX_STALE",
  12: "AP_INACTIVE", 13: "CTRL_INELIGIBLE", 14: "EPAS_INACTIVE", 15: "STANDSTILL", 16: "HIGH_G",
  17: "HIGH_G_WITHDRAW", 18: "NO_TX_REF", 19: "LIMITER_FAULT", 20: "FORCE_RETURN",
  21: "FWD_TX_FAILED", 22: "FWD_TX_ABORTED"}
STEER_PROTO_NAMES = {0: "UNKNOWN", 1: "LEGACY_2BIT", 2: "FSD14_2BIT", 3: "THREE_BIT"}
STEER_CTRL_NAMES = {0: "NONE", 1: "ANGLE_CONTROL", 2: "LANE_KEEP_ASSIST", 3: "EMERGENCY_LANE_KEEP", 4: "FSD"}
HW_TYPE_NAMES = {3: "BLACK", 6: "DOS", 9: "TRES"}
HARNESS_NAMES = {0: "NC", 1: "NORMAL", 2: "FLIPPED"}
FAULT_BIT_NAMES = {0: "RX_INVALID", 1: "RX_TIMEOUT", 2: "SPEED_MISMATCH", 3: "OEM_AP_FAULT", 4: "EPAS_FAULT",
                   5: "LIMITER_VIOLATION", 6: "RELAY_MALFUNCTION", 7: "INVALID_CONFIG", 8: "FWD_TX_FAILURE"}
STATUS_FLAG_NAMES = {0: "RELAY_ENGAGED", 1: "HARNESS_READY", 2: "IGNITION_DRIVE", 3: "COOP_ENABLED",
                     4: "MAINT_UNLOCKED", 5: "HOST_PING", 6: "TELEM_STAGED", 7: "RELAY_MALFUNCTION_SEEN",
                     8: "NAG_KILL", 9: "NAG_SL", 10: "ARM_WHILE_AP", 11: "VEHICLE_BUS_READY", 12: "VEHICLE_BUS_FAILED", 13: "SPEED_PAUSED", 14: "ASSIST_SAVE_READY"}
NAG_MODE_NAMES = {0: "OFF", 1: "KILL_NAG", 2: "SL_NAG"}
TFLAG_NAMES = {0: "RELAY_INTERCEPT", 1: "IGNITION_DRIVE", 2: "BRAKE_PRESSED", 3: "GAS_PRESSED", 4: "STANDSTILL",
               5: "AEB_ACTIVE", 6: "STOCK_PARKING", 7: "COOP_ENABLED", 8: "MAINT_UNLOCKED", 9: "MODIFIED_0X488"}
GEAR_NAMES = {0: "INVALID", 1: "P", 2: "R", 3: "N", 4: "D", 7: "SNA"}
AP_STATE_NAMES = {0: "DISABLED", 1: "UNAVAILABLE", 2: "AVAILABLE", 3: "ACTIVE_NOMINAL", 4: "ACTIVE_RESTRICTED",
                  5: "ACTIVE_NAV", 6: "ACTIVE_FSD", 8: "ABORTING", 9: "ABORTED", 14: "FAULT", 15: "SNA"}
EAC_STATUS_NAMES = {0: "INHIBITED", 1: "AVAILABLE", 2: "ACTIVE", 3: "FAULT", 4: "LKA", 5: "ELK"}
GATE_NAMES = {0: "OK", 1: "LOCKED_DRIVING", 2: "DISABLED_IN_ROUTE1", 3: "UNKNOWN_CMD"}

ENUMS = {
  "state": STATE_NAMES, "guard_reason": GUARD_NAMES, "steer_proto": STEER_PROTO_NAMES,
  "steer_ctrl_type": STEER_CTRL_NAMES, "ctrl_type": STEER_CTRL_NAMES, "hw_type": HW_TYPE_NAMES,
  "harness_status": HARNESS_NAMES, "gear": GEAR_NAMES, "das_autopilot_state": AP_STATE_NAMES,
  "epas_eac_status": EAC_STATUS_NAMES, "fault_bits": FAULT_BIT_NAMES, "status_flags": STATUS_FLAG_NAMES,
  "tflags": TFLAG_NAMES, "nag_mode": NAG_MODE_NAMES,
}


def fw_supports_assist(fw_version, minimum=(3, 0)):
  version = re.fullmatch(r"fsd-hybrid-(?:black-)?m3\.([0-9]+)\.([0-9]+)(?:[-+].+)?", fw_version)
  return bool(version and (int(version[1]), int(version[2])) >= minimum)


def fw_supports_arm_policy(fw_version):
  """True unless fw_version is a versioned M3 release older than m3.2.8 (which lacks 0xA7)."""
  s = str(fw_version or "")
  if not s.startswith("fsd-hybrid-m3."):
    return True
  parts = []
  for tok in s[len("fsd-hybrid-m3."):].split("."):
    m = re.match(r"(\d+)", tok)
    if not m:
      break
    parts.append(int(m.group(1)))
    if m.end() < len(tok):
      break
  if not parts:
    return True
  while len(parts) < 2:
    parts.append(0)
  return (3, parts[0], parts[1]) >= (3, 2, 8)


def bit_names(mask, table):
  return [name for bit, name in sorted(table.items()) if mask & (1 << bit)]


def describe_status(st):
  """FsdFwStatusV1 dict plus decoded names (JSON-ready)."""
  diag = st.get("can_init_diag", 0)
  return dict(st, can_init_failed=bit_names(~diag, {0: "CAN1", 1: "CAN2", 2: "CAN3"}) if diag & 8 else [],
              can_init_causes=bit_names(diag, {4: "MODE", 5: "TX_ABORT", 6: "HARNESS_CHANGE", 7: "STARTUP"}),
              can_init_rounds_mod256=diag >> 8, state_name=STATE_NAMES.get(st["state"], str(st["state"])),
              hw_name=HW_TYPE_NAMES.get(st["hw_type"], str(st["hw_type"])),
              steer_proto_name=STEER_PROTO_NAMES.get(st["steer_proto"], str(st["steer_proto"])),
              harness_name=HARNESS_NAMES.get(st["harness_status"], str(st["harness_status"])),
              faults=bit_names(st["fault_mask"], FAULT_BIT_NAMES),
              flag_names=bit_names(st["flags"], STATUS_FLAG_NAMES))
