import time
import unittest
from unittest.mock import patch
from tempfile import TemporaryDirectory

from host import screen_ui as ui


class TestScreenAssist(unittest.TestCase):
  def test_auxiliary_failure_keeps_party_status(self):
    live = dict(connected=True, status=dict(flags=3, harness_status=2, state=2, can_init_failed=["CAN2"]))
    vm = ui.build_view_model(live, {})
    self.assertEqual(ui.status_copy(vm)[0], "正常转发")
    self.assertEqual(vm["buses"][1][-1], "异常")
    live["status"]["can_init_failed"] = ["CAN3"]
    self.assertEqual(ui.status_copy(ui.build_view_model(live, {}))[0], "总线未就绪")

  def test_assist_page_hit_regions(self):
    layout = ui.compute_layout(2160, 1080)
    for key in ui.ASSIST_KEYS + ("return_settings",):
      x, y, w, h = layout[key]
      self.assertEqual(ui.screen_action(4, layout, x+w/2, y+h/2), key)
      self.assertNotIn(ui.screen_action(1, layout, x+w/2, y+h/2), ui.ASSIST_KEYS)
    self.assertEqual(ui.screen_action(1, layout, 1700, 1000), "assist_btn")

  def setUp(self):
    self.cfg = dict(ambient=False, auto_speed=False, offsets={"100": 10, "30": 5, "50": -5, "25": 0, "110": 5},
                    color="#FF0000", day_pct=100, night_pct=30)
    self.live = dict(connected=True, status=dict(flags=0, harness_status=0, state=0),
                     assist_desired=self.cfg, assist=dict(supported=True, actual=self.cfg, lighting_supported=True))
    self.v = ui.build_view_model(self.live, {})

  def test_rule_editor(self):
    self.assertEqual(ui.rule_limits(self.cfg), [25, 30, 50, 100, 110])
    self.assertIsNone(ui.assist_change(self.v, "save", 50, 5, 30))
    self.assertIsNone(ui.assist_change(self.v, "save", 5, -5))
    self.assertIsNone(ui.assist_change(self.v, "save", 145, 5))
    dash = ui.RaylibDashboard.__new__(ui.RaylibDashboard)
    dash.rule_page = 0
    with TemporaryDirectory() as td, patch.object(ui, "load_live_snapshot", return_value=self.live):
      self.assertEqual(dash.assist_tap(4, "next", td), 4)
      self.assertEqual(dash.assist_tap(4, "row0", td), 5)
      self.assertEqual((dash.limit, dash.offset), (110, 5))
      dash.assist_tap(5, "offset_up", td)
      dash.assist_tap(5, "limit_down", td)
      self.assertEqual(dash.assist_tap(5, "save", td), 4)
      cfg = ui.common.read_assist(td)
      self.assertNotIn("110", cfg["offsets"])
      self.assertEqual(cfg["offsets"]["105"], 10)
      self.live["assist_desired"] = cfg
      dash.assist_tap(4, "row0", td)
      self.assertEqual(dash.assist_tap(5, "delete", td), 4)
      self.assertNotIn("105", ui.common.read_assist(td)["offsets"])
      self.assertEqual(dash.assist_tap(4, "add_rule", td), 5)
      self.assertEqual(dash.assist_tap(5, "save", td), 4)
      self.assertEqual(ui.common.read_assist(td)["offsets"]["35"], 0)

  def test_lighting(self):
    for key, color in ui.PALETTE.items():
      self.assertEqual(ui.assist_change(self.v, key)["color"], color)
    self.assertEqual(ui.assist_change(self.v, "day_pct_-5")["day_pct"], 95)
    self.assertEqual(ui.assist_change(self.v, "night_pct_5")["night_pct"], 35)
    self.assertEqual(ui.assist_change(self.v, "night_pct_-20")["day_pct"], 100)
    self.assertIsNone(ui.assist_change(self.v, "day_pct_5"))
    self.assertTrue(all(abs(delta) >= 5 and not delta % 5 for _, delta in ui.BRIGHTNESS.values()))
    self.v["assist"]["lighting_supported"] = False
    self.assertIsNone(ui.assist_change(self.v, "蓝"))
    self.assertIsNone(ui.assist_change(self.v, "night_pct_5"))

  def test_locked_taps_persist_switches_across_live_refresh(self):
    dash = ui.RaylibDashboard.__new__(ui.RaylibDashboard)
    dash.cancel_key, dash.limit, dash.offset, dash.original = None, 30, 0, None
    layout = ui.compute_layout(2160, 1080)
    self.live["status"]["harness_status"] = 2
    with TemporaryDirectory() as td, patch.dict("os.environ", {"FSD_LIVE_STATE": ""}):
      ui.common.write_assist(td, self.cfg)
      for key in ("ambient", "auto_speed"):
        ui.common.atomic_write_json(ui.common.live_state_path(td), dict(self.live, snapshot_wall_s=time.time()))
        x, y, w, h = layout[key]
        action = ui.screen_action(4, layout, x+w/2, y+h/2)
        self.assertEqual(dash.assist_tap(4, action, td), 4)
        v = ui.build_view_model(ui.load_live_snapshot(td), {})
        self.assertTrue(v["assist_desired"][key])
        self.assertFalse(v["assist"]["actual"][key])
        self.assertIn("已保存，停车后生效", ui.assist_reason(v, key))
      self.assertEqual(ui.common.read_assist(td), dict(self.cfg, ambient=True, auto_speed=True))

  def test_moving_only_allows_switch_preferences(self):
    self.v["assist_editable"] = False
    for key in ("蓝", "night_pct_5", "save", "delete"):
      self.assertIsNone(ui.assist_change(self.v, key, 30, 5, 30))
    for key in ("ambient", "auto_speed"):
      self.v["assist_desired"] = dict(self.cfg, **{key: True})
      self.assertFalse(ui.assist_change(self.v, key)[key])
    self.assertIsNone(ui.assist_change(ui.build_view_model(dict(self.live, stale=True), {}), "ambient"))

  def test_pending_enable_requires_explicit_cancel(self):
    dash = ui.RaylibDashboard.__new__(ui.RaylibDashboard)
    dash.cancel_key, dash.limit, dash.offset, dash.original = None, 30, 0, None
    self.live["status"]["harness_status"] = 2
    self.live["assist_desired"] = dict(self.cfg, ambient=True, auto_speed=True)
    with patch.object(ui, "load_live_snapshot", return_value=self.live), patch.object(ui.common, "write_assist") as save, \
         patch.object(ui.time, "monotonic", side_effect=[1, 2, 6, 7]):
      for key in ("ambient", "auto_speed", "auto_speed"):
        dash.assist_tap(4, key, ".")
      save.assert_not_called()
      dash.assist_tap(4, "auto_speed", ".")
      save.assert_called_once_with(".", dict(self.cfg, ambient=True))

  def test_assist_reasons(self):
    self.v["assist_editable"] = False
    self.assertIn("已关闭", ui.assist_reason(self.v, "ambient"))
    self.cfg.update(ambient=True, auto_speed=True)
    self.assertIn("等待 CAN 1", ui.assist_reason(self.v, "ambient"))
    self.v.update(assist_flags=2048, vehicle=True, ap_state="ACTIVE_NOMINAL")
    self.assertIn("等待原车 FSD", ui.assist_reason(self.v, "auto_speed"))
    self.v.update(ap_state="ACTIVE_FSD", assist_limit=40, speed_units_kph=False)
    self.assertIn("公制", ui.assist_reason(self.v, "auto_speed"))
    self.v.update(speed_units_kph=True)
    self.assertIn("未设规则", ui.assist_reason(self.v, "auto_speed"))
    self.cfg["offsets"] = {}
    self.assertIn("尚未设置", ui.assist_reason(self.v, "auto_speed"))
