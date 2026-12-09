"""Yer istasyonunu sanal düzenekle uçtan uca dener (gerçek C protokol kodu üzerinden)."""
import json
import shutil
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "groundstation"))

import protocol as p  # noqa: E402
from server import build_command, make_server  # noqa: E402
from sources import SerialSource, SimSource  # noqa: E402
from station import Station  # noqa: E402

sys.path.insert(0, str(ROOT / "tools"))
import compare_filters  # noqa: E402

LIB = ROOT / "build" / ("sim_device.dll" if sys.platform == "win32" else "sim_device.so")


def wait_until(predicate, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.01)
    return False


@unittest.skipUnless(LIB.exists(), "once build.bat calistirilmali")
class StationTests(unittest.TestCase):
    SPEED = 10.0

    def setUp(self):
        self.log_dir = Path(tempfile.mkdtemp())
        self.source = SimSource(speed=self.SPEED)
        self.station = Station(self.source, self.log_dir)
        self.station.start()
        self.assertTrue(wait_until(lambda: self.station.status()["mode"] == "park"))

    def tearDown(self):
        self.station.stop()
        shutil.rmtree(self.log_dir, ignore_errors=True)

    def test_mode_command_changes_telemetry(self):
        self.assertEqual(self.station.status()["mode"], "park")
        self.assertEqual(self.station.status()["flags"], [])
        self.assertEqual(self.station.send_command(p.cmd_mode("ff")), "ok")
        self.assertTrue(wait_until(lambda: self.station.status()["mode"] == "ff"))

    def test_device_rejects_out_of_range(self):
        unsafe = bytes([p.CMD_SET_SHAKE]) + (9000).to_bytes(2, "little") + (100).to_bytes(2, "little")
        self.assertEqual(self.station.send_command(unsafe), "rejected")
        self.assertEqual(self.station.send_command(b"\x63"), "rejected")

    def test_ref_tracks_in_closed_loop(self):
        self.assertEqual(self.station.send_command(p.cmd_shake(0, 1)), "ok")
        self.assertEqual(self.station.send_command(p.cmd_ref(12, -8)), "ok")
        self.assertEqual(self.station.send_command(p.cmd_mode("fb")), "ok")
        time.sleep(0.6)
        samples, _ = self.station.samples_since(0)
        self.assertAlmostEqual(samples[-1]["pr"], 12, delta=1.5)
        self.assertAlmostEqual(samples[-1]["pp"], -8, delta=1.5)
        self.assertEqual(samples[-1]["rr"], 12)

    def test_samples_are_decimated_and_cursor_advances(self):
        wait_until(lambda: self.station.status()["received"] > 100)
        first, cursor = self.station.samples_since(0)
        self.assertTrue(first)
        again, cursor2 = self.station.samples_since(cursor)
        self.assertLessEqual(len(again), 5)
        self.assertGreaterEqual(cursor2, cursor)

    def test_recording_writes_full_rate_csv(self):
        name = self.station.start_recording()
        time.sleep(0.2)
        self.station.stop_recording()
        lines = (self.log_dir / name).read_text(encoding="utf-8").splitlines()
        self.assertTrue(lines[0].startswith("time_ms,phase,mode"))
        times = [int(line.split(",")[0]) for line in lines[1:]]
        self.assertGreater(len(times), 50)
        self.assertEqual({b - a for a, b in zip(times, times[1:])}, {4})
        self.assertIsNone(self.station.status()["recording"])

    def test_automatic_test_orders_modes(self):
        self.assertTrue(self.station.start_test(10, 1, phase_s=8, settle_s=3, clock_scale=self.SPEED))
        self.assertFalse(self.station.start_test(10, 1))
        self.assertTrue(wait_until(lambda: not self.station.status()["test_running"], timeout=8))
        status = self.station.status()
        self.assertIsNone(status["test_error"])
        rms = {r["phase"]: r["platform_rms"] for r in status["test_results"]}
        self.assertEqual(list(rms), ["KAPALI", "FB", "FB+FF"])
        self.assertGreater(rms["KAPALI"], rms["FB"])
        self.assertGreater(rms["FB"], rms["FB+FF"])
        self.assertEqual(status["mode"], "park")
        logs = self.station.list_logs()
        self.assertEqual(len(logs), 1)
        text = (self.log_dir / logs[0]["name"]).read_text(encoding="utf-8")
        for phase in ("KAPALI", "FB", "FB+FF"):
            self.assertIn(f",{phase},", text)

    def test_filter_selection_and_comparison_tool(self):
        self.assertEqual(self.station.status()["filter"], "complementary")
        self.assertEqual(self.station.send_command(b"\x06\x02"), "rejected")
        name = self.station.start_recording("kiyas")
        time.sleep(0.3)
        self.assertEqual(self.station.send_command(p.cmd_filter("madgwick")), "ok")
        self.assertTrue(wait_until(lambda: self.station.status()["filter"] == "madgwick"))
        time.sleep(0.3)
        self.station.stop_recording()
        rows = compare_filters.load(self.log_dir / name)
        self.assertEqual({r["filter_madgwick"] for r in rows}, {0.0, 1.0})
        result = compare_filters.summarize(rows)
        self.assertEqual(result["samples"], len(rows))
        self.assertGreater(result["still_windows"], 0)
        self.assertLess(result["noise_comp"], 0.5)
        self.assertLess(result["noise_madg"], 0.5)
        self.assertLess(result["difference_rms"], 0.5)
        self.assertIsNone(result["comp_us"])  # sanal düzenekte çevrim sayacı yok

    def test_filter_runs_closed_loop(self):
        self.assertEqual(self.station.send_command(p.cmd_filter("madgwick")), "ok")
        self.assertEqual(self.station.send_command(p.cmd_shake(0, 1)), "ok")
        self.assertEqual(self.station.send_command(p.cmd_ref(10, 5)), "ok")
        self.assertEqual(self.station.send_command(p.cmd_mode("fb")), "ok")
        time.sleep(0.6)
        samples, _ = self.station.samples_since(0)
        self.assertAlmostEqual(samples[-1]["pr"], 10, delta=1.5)
        self.assertAlmostEqual(samples[-1]["pp"], 5, delta=1.5)

    def test_cancel_returns_to_park(self):
        self.assertTrue(self.station.start_test(10, 1, phase_s=60))
        wait_until(lambda: self.station.status()["phase"] == "KAPALI")
        self.station.cancel_test()
        self.assertTrue(wait_until(lambda: not self.station.status()["test_running"]))
        status = self.station.status()
        self.assertEqual(status["test_error"], "iptal edildi")
        self.assertIsNone(status["test_results"])
        self.assertTrue(wait_until(lambda: self.station.status()["mode"] == "park"))

    def test_no_losses_at_speed(self):
        wait_until(lambda: self.station.status()["received"] > 500)
        status = self.station.status()
        self.assertEqual((status["lost"], status["crc_errors"]), (0, 0))


@unittest.skipUnless(LIB.exists(), "once build.bat calistirilmali")
class ServerTests(unittest.TestCase):
    def setUp(self):
        self.log_dir = Path(tempfile.mkdtemp())
        self.station = Station(SimSource(speed=5), self.log_dir)
        self.station.start()
        self.server = make_server(self.station, "127.0.0.1", 0)
        self.base = f"http://127.0.0.1:{self.server.server_address[1]}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.assertTrue(wait_until(lambda: self.station.status()["mode"] == "park"))

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.station.stop()
        shutil.rmtree(self.log_dir, ignore_errors=True)

    def post(self, path, body, content_type="application/json"):
        request = urllib.request.Request(self.base + path, data=json.dumps(body).encode(),
                                         headers={"Content-Type": content_type})
        return urllib.request.urlopen(request, timeout=3)

    def assert_http_error(self, code, call):
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            call()
        self.assertEqual(ctx.exception.code, code)
        ctx.exception.close()

    def test_page_has_no_external_resources(self):
        html = urllib.request.urlopen(self.base + "/", timeout=3).read().decode("utf-8")
        self.assertIn("Gimbal Yer İstasyonu", html)
        self.assertNotIn("https://", html)
        self.assertNotIn("http://", html)

    def test_command_roundtrip(self):
        response = self.post("/api/command", {"cmd": "mode", "value": "fb"})
        self.assertEqual(json.load(response)["result"], "ok")
        self.assertTrue(wait_until(lambda: self.station.status()["mode"] == "fb"))

    def test_page_reload_shows_applied_settings(self):
        read = lambda: json.load(urllib.request.urlopen(self.base + "/api/defaults", timeout=3))
        self.assertEqual(read()["amp"], 0.0)
        self.post("/api/command", {"cmd": "shake", "amp": 7, "freq": 1.5})
        self.post("/api/command", {"cmd": "ref", "roll": -4, "pitch": 6})
        self.post("/api/command", {"cmd": "lead", "seconds": 0.04})
        settings = read()
        self.assertEqual((settings["amp"], settings["freq"]), (7.0, 1.5))
        self.assertEqual((settings["ref_roll"], settings["ref_pitch"]), (-4.0, 6.0))
        self.assertAlmostEqual(settings["lead_ms"], 40.0)
        # Reddedilen değer kaydırıcıyı değiştirmez
        self.assert_http_error(400, lambda: self.post("/api/command", {"cmd": "shake", "amp": 99, "freq": 1}))
        self.assertEqual(read()["amp"], 7.0)

    def test_invalid_requests_rejected(self):
        self.assert_http_error(400, lambda: self.post("/api/command", {"cmd": "mode", "value": "x"}))
        self.assert_http_error(400, lambda: self.post("/api/command", {"cmd": "shake", "amp": 99, "freq": 1}))
        self.assert_http_error(400, lambda: self.post("/api/command", {"cmd": "gains", "kp": 1}))
        self.assert_http_error(400, lambda: self.post("/api/command", ["liste"]))
        self.assert_http_error(415, lambda: self.post("/api/command", {"cmd": "mode", "value": "fb"}, "text/plain"))
        self.assert_http_error(400, lambda: self.post("/api/test/start", {"amp": [1]}))
        self.assert_http_error(400, lambda: self.post("/api/test/start", {"phase_s": 9999}))
        self.assertFalse(self.station.status()["test_running"])

    def test_events_stream_delivers_samples(self):
        with urllib.request.urlopen(self.base + "/events", timeout=3) as stream:
            got_samples = False
            for _ in range(20):
                line = stream.readline()
                if line.startswith(b"data: "):
                    data = json.loads(line[6:])
                    self.assertIn("status", data)
                    if data["samples"]:
                        got_samples = True
                        self.assertIn("pr", data["samples"][0])
                        break
            self.assertTrue(got_samples)

    def test_log_download_and_traversal(self):
        name = json.load(self.post("/api/record/start", {}))["name"]
        time.sleep(0.1)
        self.post("/api/record/stop", {})
        body = urllib.request.urlopen(f"{self.base}/api/logs/{name}", timeout=3).read().decode()
        self.assertTrue(body.startswith("time_ms,"))
        secret = self.log_dir.parent / "gizli_gimbal_test.csv"
        secret.write_text("gizli", encoding="utf-8")
        try:
            for bad in ("..%2Fgizli_gimbal_test.csv", "gizli_gimbal_test.csv", "yok.csv"):
                self.assert_http_error(404, lambda b=bad: urllib.request.urlopen(f"{self.base}/api/logs/{b}", timeout=3))
        finally:
            secret.unlink()

    def test_second_test_conflicts(self):
        self.assertTrue(json.load(self.post("/api/test/start", {"phase_s": 30}))["started"])
        self.assert_http_error(409, lambda: self.post("/api/test/start", {}))
        self.post("/api/test/cancel", {})


class SerialSourceTests(unittest.TestCase):
    def test_loopback_frame(self):
        try:
            import serial  # noqa: F401
        except ImportError:
            self.skipTest("pyserial kurulu degil")
        source = SerialSource("loop://")
        self.assertEqual(source.read(), b"")  # ilk okuma portu açar
        frame = p.encode(p.TYPE_ACK, 3, b"\x01\x00\x03\x00")
        source.write(frame)
        data = bytearray()
        end = time.monotonic() + 2
        while len(data) < len(frame) and time.monotonic() < end:
            data += source.read()
        self.assertEqual(bytes(data), frame)
        source.close()

    def test_write_while_closed_reports_disconnect(self):
        try:
            import serial  # noqa: F401
        except ImportError:
            self.skipTest("pyserial kurulu degil")
        source = SerialSource("/dev/yok_boyle_port" if sys.platform != "win32" else "COM250")
        with self.assertRaises(ConnectionError):
            source.write(b"x")


class CommandEncodingTests(unittest.TestCase):
    def test_encoding_and_limits(self):
        self.assertEqual(build_command({"cmd": "mode", "value": "ff"}), bytes([p.CMD_SET_MODE, 2]))
        self.assertEqual(p.cmd_ref(-1.5, 2)[1:], (-150).to_bytes(2, "little", signed=True) + (200).to_bytes(2, "little"))
        for bad in (lambda: p.cmd_shake(16, 1), lambda: p.cmd_shake(1, 6), lambda: p.cmd_ref(31, 0),
                    lambda: p.cmd_gains(-1, 0, 0), lambda: p.cmd_gains(float("nan"), 0, 0),
                    lambda: p.cmd_lead(1.0), lambda: p.cmd_mode("uc"), lambda: p.cmd_filter("x")):
            with self.assertRaises(ValueError):
                bad()


if __name__ == "__main__":
    unittest.main()
