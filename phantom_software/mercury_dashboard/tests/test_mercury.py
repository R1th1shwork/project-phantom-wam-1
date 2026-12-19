"""Mercury ground-station tests (stdlib unittest).

Run from phantom_software/mercury_dashboard:
    python -m unittest discover -s tests -v
"""
import json
import sys
import threading
import unittest
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import server  # noqa: E402


class TestAlertEngine(unittest.TestCase):
    def test_normal_frame_has_no_alerts(self):
        frame = {"co2_ppm": 450, "pm2_5": 16, "pm10": 27, "gas_raw": 790, "temp_c": 27,
                 "battery_v": 16.2, "link_ok": True}
        self.assertEqual(server.evaluate_alerts(frame), [])

    def test_plume_triggers_gas_and_pm_and_co2(self):
        frame = {"co2_ppm": 1300, "pm2_5": 80, "pm10": 140, "gas_raw": 420, "temp_c": 31,
                 "battery_v": 15.5, "link_ok": True}
        keys = {a["key"] for a in server.evaluate_alerts(frame)}
        self.assertEqual(keys, {"co2_high", "pm25_high", "pm10_high", "gas_plume"})

    def test_battery_and_link_alerts(self):
        frame = {"battery_v": 13.0, "link_ok": False}
        keys = {a["key"] for a in server.evaluate_alerts(frame)}
        self.assertEqual(keys, {"battery_low", "link_lost"})

    def test_validate_frame_drops_bad_values(self):
        out = server.validate_frame({"co2_ppm": "abc", "temp_c": 25, "source": "sim", "junk": 1})
        self.assertNotIn("co2_ppm", out)
        self.assertNotIn("junk", out)
        self.assertEqual(out["temp_c"], 25.0)


class TestTelemetryState(unittest.TestCase):
    def test_ingest_history_and_alerts(self):
        st = server.TelemetryState()
        st.ingest({"co2_ppm": 450, "gas_raw": 790, "source": "sim"})
        st.ingest({"co2_ppm": 1200, "gas_raw": 400, "source": "sim"})
        st.ingest({"co2_ppm": 1250, "gas_raw": 410, "source": "sim"})
        snap = st.snapshot()
        self.assertEqual(snap["frames"], 3)
        self.assertEqual(len(snap["history"]), 3)
        # Alerts are logged once when they start, not on every frame.
        keys = [a["key"] for a in snap["alerts"]]
        self.assertEqual(keys.count("co2_high"), 1)
        self.assertEqual(keys.count("gas_plume"), 1)

    def test_simulator_generator_reaches_alert(self):
        gen = server.simulate_frames(start_ts=1000.0)
        saw_alert = False
        for _ in range(300):
            f = next(gen)
            if server.evaluate_alerts(f):
                saw_alert = True
                break
        self.assertTrue(saw_alert, "simulated flight should pass through a plume within 60 s")


class TestHttpServer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.srv = server.make_server("127.0.0.1", 0, server.TelemetryState())
        cls.port = cls.srv.server_address[1]
        cls.thread = threading.Thread(target=cls.srv.serve_forever, daemon=True)
        cls.thread.start()
        cls.base = f"http://127.0.0.1:{cls.port}"

    @classmethod
    def tearDownClass(cls):
        cls.srv.shutdown()
        cls.srv.server_close()

    def get(self, path):
        with urllib.request.urlopen(self.base + path, timeout=5) as r:
            return r.status, r.read()

    def test_index_and_static(self):
        status, body = self.get("/")
        self.assertEqual(status, 200)
        self.assertIn(b"MERCURY", body)
        status, body = self.get("/static/app.js")
        self.assertEqual(status, 200)
        self.assertIn(b"EventSource", body)

    def test_post_telemetry_then_read_latest(self):
        frame = {"ts": 1734600000, "lat": 24.35, "lon": 54.02, "co2_ppm": 1400,
                 "pm2_5": 70, "gas_raw": 400, "temp_c": 30, "battery_v": 15.8}
        req = urllib.request.Request(self.base + "/api/telemetry",
                                     data=json.dumps(frame).encode(),
                                     headers={"Content-Type": "application/json"}, method="POST")
        with urllib.request.urlopen(req, timeout=5) as r:
            self.assertEqual(r.status, 201)
            body = json.loads(r.read())
            self.assertTrue(body["ok"])
            self.assertIn("co2_high", body["frame"]["alerts"])
        status, raw = self.get("/api/latest")
        latest = json.loads(raw)
        self.assertEqual(latest["source"], "external")
        self.assertEqual(latest["co2_ppm"], 1400.0)

    def test_bad_post_rejected(self):
        req = urllib.request.Request(self.base + "/api/telemetry", data=b"[1,2,3]",
                                     headers={"Content-Type": "application/json"}, method="POST")
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            urllib.request.urlopen(req, timeout=5)
        self.assertEqual(ctx.exception.code, 400)


if __name__ == "__main__":
    unittest.main()
