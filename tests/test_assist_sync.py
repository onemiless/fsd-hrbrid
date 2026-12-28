import tempfile
import unittest

from host import common, monitor_daemon, panda_client as pc


class AssistPanda(pc.MockPanda):
  def __init__(self, version=b"fsd-hybrid-m3.3.0"):
    super().__init__(version=version)
    self.saved = bytes([0] + [127] * 29)
    self.lamp = bytes([100, 30, 255, 0, 0])
    self.gate = 0
    self.calls = []

  def control(self, t, req, value, index):
    if req == 0xAC:
      return b"\x01"
    if req == 0xAD:
      self.calls.append((req, value, index))
      self.saved = bytes([3] + [0] * 29)
      self.status["flags"] = 0x208
      return b"\x00"
    if req not in (0xA9, 0xAA, 0xAB):
      return super().control(t, req, value, index)
    self.calls.append((req, value, index))
    if req == 0xA9:
      return self.saved + (self.lamp if value else b"")
    if req == 0xAA:
      if not value:
        self.staged = bytearray([127] * 30)
        self.style = bytearray(self.lamp)
      elif value >= 0x100:
        self.style[value - 0x100] = index
      else:
        self.staged[value // 5] = index & 255
    elif not self.gate:
      self.staged[0] = value
      self.saved = bytes(self.staged)
      self.lamp = bytes(self.style)
    return bytes([self.gate])


class TestAssistSync(unittest.TestCase):
  def setUp(self):
    temp = tempfile.TemporaryDirectory()
    self.addCleanup(temp.cleanup)
    self.root = temp.name
    self.desired = dict(**common.LIGHT_DEFAULTS, ambient=True, auto_speed=True, offsets={"30": 5, "80": -10, "145": 0})
    self.p = AssistPanda()
    self.now = 100_000_000_000
    self.d = monitor_daemon.MonitorDaemon(self.root, open_fn=lambda: pc.MockTransport(self.p),
                                          clock_fn=lambda: (self.now, self.now), log=lambda msg: None)
    self.addCleanup(self.d.disconnect)

  def step(self):
    self.now += 600_000_000
    self.d.step()
    return self.d.live.snapshot()["assist"]

  def test_black_keeps_local_switches_until_configured(self):
    self.p = AssistPanda(b"fsd-hybrid-black-m3.4.0")
    self.p.hw_type = 3
    self.p.saved = bytes([3] + [0] * 29)
    self.d.connect()
    self.assertTrue(self.step()["actual"]["auto_speed"])
    self.assertEqual(self.p.calls, [(0xA9, 1, 0)])
    common.write_assist(self.root, self.desired)
    self.assertEqual(self.step()["actual"], self.desired)

  def test_black_persistent_touch_and_reset(self):
    self.p = AssistPanda(b"fsd-hybrid-black-m3.4.8")
    self.p.hw_type = 3
    self.p.saved = bytes([3] + [0] * 29)
    self.p.status["flags"] = 0x208
    common.write_coop_control(self.root, False, "web_ui")
    common.write_nag_control(self.root, "off", "web_ui")
    common.write_assist(self.root, dict(self.desired, auto_speed=False))
    self.d.connect()
    state = self.step()
    self.assertEqual(state["flash_state"], 1)
    self.assertEqual(self.p.status["flags"], 0x208)
    self.assertEqual(common.read_assist(self.root), state["actual"])
    self.p.status["flags"] = 0
    self.p.saved = bytes(30)
    self.step()
    self.assertEqual(common.read_nag_control(self.root)["desired_nag"], "off")
    self.assertFalse(common.read_coop_control(self.root)["desired_coop"])
    self.assertFalse(common.read_assist(self.root)["auto_speed"])
    self.assertEqual(self.p.calls, [(0xA9, 1, 0)] * 2)
    common.write_assist(self.root, self.desired)
    self.assertEqual(self.step()["actual"], self.desired)
    common.atomic_write_json(self.d.data_dir / common.RESET_SETTINGS_FILE, state["reset_token"])
    self.assertEqual(self.step()["reset_gate"], 0)
    self.assertEqual(self.step()["actual"], state["actual"])
    self.assertEqual(self.p.calls.count((0xAD, 0x5253, 0)), 1)

  def test_settings(self):
    off = dict(**common.LIGHT_DEFAULTS, ambient=False, auto_speed=False, offsets={})
    self.assertEqual(common.read_assist(self.root), off)
    for bad in (None, {"ambient": True}, dict(self.desired, ambient=1), dict(self.desired, extra=1),
                *(dict(self.desired, offsets=o) for o in ([], {"25": True}, {"030": 5}, {"31": 0},
                                                          {"30": 2}, {"30": 35}, {"5": -5}, {"145": 5}))):
      with self.assertRaises(ValueError):
        common.write_assist(self.root, bad)
    common.atomic_write_json(self.d.data_dir / common.ASSIST_FILE, bad)
    self.assertEqual(common.read_assist(self.root), off)

  def test_light_upgrade_and_steps(self):
    old = dict(ambient=True, auto_speed=True, offsets=self.desired["offsets"])
    common.atomic_write_json(self.d.data_dir / common.ASSIST_FILE, old)
    self.assertEqual(common.read_assist(self.root), self.desired)
    for bad in (dict(day_pct=99), dict(night_pct=-5), dict(day_pct=105), dict(night_pct=True),
                dict(color="#GGFF00"), dict(color=None)):
      with self.assertRaises(ValueError):
        common.write_assist(self.root, dict(self.desired, **bad))
    profile = dict(old, day_pct=0, night_pct=95, color="#12CDEF")
    common.write_assist(self.root, profile)
    self.p.version = b"fsd-hybrid-m3.3.1"
    self.d.connect()
    self.p.status["harness_status"] = 0
    state = self.step()
    self.assertTrue(state["lighting_supported"])
    self.assertEqual(state["actual"], profile)
    self.assertFalse(state["pending"])
    self.assertEqual(self.p.lamp, bytes([0, 95, 18, 205, 239]))
    self.p.status.update(harness_status=2, flags=0)
    common.write_assist(self.root, dict(profile, ambient=False, night_pct=40))
    state = self.step()
    self.assertEqual(state["actual"], dict(profile, ambient=False))
    self.assertTrue(state["pending"])

  def test_legacy_light_pending(self):
    self.d.connect()
    self.p.status["harness_status"] = 0
    common.write_assist(self.root, dict(self.desired, color="#00FF00"))
    state = self.step()
    self.assertEqual(state["actual"], self.desired)
    self.assertFalse(state["lighting_supported"])
    self.assertTrue(state["pending"])
    self.assertFalse(any(v >= 0x100 for _,v,_ in self.p.calls))

  def test_sync(self):
    self.d.connect()
    common.write_assist(self.root, self.desired)
    self.p.status["harness_status"] = 2
    self.assertTrue(self.step()["pending"])
    self.assertEqual(self.p.calls, [(0xA9, 0, 0)])
    self.p.status["flags"] |= monitor_daemon.FLAG_MAINT_UNLOCKED
    self.p.gate = 1
    self.assertTrue(self.step()["pending"])
    self.assertEqual(self.p.calls[-1], (0xAA, 0, 0))
    self.p.calls.clear()
    self.assertTrue(self.step()["pending"])
    self.assertEqual(self.p.calls, [(0xA9, 0, 0)])
    self.p.gate = 0
    self.now += 5_000_000_000
    self.assertEqual(self.step(), dict(actual=self.desired, supported=True, lighting_supported=False, pending=False))
    self.assertIn((0xAA, 80, 65526), self.p.calls)
    self.p.calls.clear()
    self.assertFalse(self.step()["pending"])
    self.assertEqual(self.p.calls, [(0xA9, 0, 0)])
    self.p.status["flags"] = 0
    common.write_assist(self.root, dict(self.desired, ambient=False, offsets={}))
    state = self.step()
    self.assertTrue(state["pending"])
    self.assertEqual(state["actual"], dict(self.desired, ambient=False))
    self.p.status["harness_status"] = 0
    self.assertEqual(self.step()["actual"]["offsets"], {})
    self.d.disconnect()
    self.assertIsNone(self.d.live.snapshot()["assist"]["actual"])

  def test_old_and_malformed(self):
    self.p.version = b"fsd-hybrid-m3.2.9"
    self.d.connect()
    self.assertFalse(self.step()["supported"])
    self.assertEqual(self.p.calls, [])
    self.d.disconnect()
    self.p.version = b"fsd-hybrid-m3.3.0"
    self.p.saved = b""
    self.d.connect()
    self.assertFalse(self.step()["supported"])
    self.assertFalse(self.step()["supported"])
    self.assertEqual(self.p.calls, [(0xA9, 0, 0)])
