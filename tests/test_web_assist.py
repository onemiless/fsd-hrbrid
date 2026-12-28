import json
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request

from host import common, web_ui


class TestWebAssist(unittest.TestCase):
  def test_preferences_round_trip_and_rejected_changes(self):
    with tempfile.TemporaryDirectory() as td:
      initial = {"ambient": False, "auto_speed": False, "offsets": {}, **common.LIGHT_DEFAULTS}
      live = {"connected": True, "status": {"flags": 0}, "assist": {"supported": True, "pending": True, "actual": initial}}
      with web_ui.make_server(td, port=0, live_fn=lambda: dict(live, snapshot_wall_s=time.time())) as server:
        worker = threading.Thread(target=server.serve_forever, args=(0.02,))
        worker.start()
        try:
          def request(body=None, path="assist"):
            url = f"http://127.0.0.1:{server.server_port}/api/{path}"
            data = None if body is None else json.dumps(body).encode()
            req = urllib.request.Request(url, data, {"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=3) as response:
              return json.load(response)

          self.assertEqual(request(), initial)
          config = {"ambient": True, "auto_speed": True, "offsets": {"30": 5, "50": -5},
                    "day_pct": 85, "night_pct": 0, "color": "#A4CCFF"}
          self.assertTrue(request(config)["ok"])
          self.assertEqual(request(), config)
          self.assertEqual(request(path="live")["assist"], live["assist"])
          for change in ({"day_pct": 101}, {"night_pct": 31}, {"night_pct": -1}, {"color": "#ABC"}):
            with self.assertRaises(urllib.error.HTTPError) as error:
              request(dict(config, **change))
            self.assertEqual(error.exception.code, 400)
            error.exception.close()
          for invalid in ({"30": 7}, {"145": 5}, {"5": -5}, {"23": 0}):
            with self.assertRaises(urllib.error.HTTPError) as error:
              request(dict(config, offsets=invalid))
            self.assertEqual(error.exception.code, 400)
            error.exception.close()
          self.assertEqual(request(), config)
          modified = dict(config, offsets={"50": 10})
          common.write_assist(td, modified)
          self.assertEqual(request(path="live")["assist_saved"], modified)
          self.assertEqual(request(), modified)
          live["assist"]["reset_token"] = "connection-token"
          live["status"].update(state=0, relay_driven=0)
          for token, flags in (("stale", 0), ("connection-token", 4)):
            live["status"]["flags"] = flags
            with self.assertRaises(urllib.error.HTTPError) as error:
              request({"reset_token": token}, "reset-settings")
            self.assertEqual(error.exception.code, 409)
            error.exception.close()
          live["status"]["flags"] = 0
          self.assertTrue(request({"reset_token": "connection-token"}, "reset-settings")["queued"])
        finally:
          server.shutdown()
          worker.join()
