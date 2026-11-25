import json
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from unittest.mock import patch

from rebot_console.app import ConsoleApp
from rebot_console.server import make_server


class ServerTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.app = ConsoleApp(self.temp.name, run_background=False)
        self.server = make_server(self.app, port=0)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.base = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.app.close()
        self.temp.cleanup()

    def test_missing_token_cannot_change_robot_state(self):
        request = urllib.request.Request(self.base + "/api/command", data=b'{"action":"connect","mode":"mock"}',
                                         headers={"Content-Type": "application/json"})
        with self.assertRaises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(request)
        self.assertEqual(error.exception.code, 403)
        self.assertFalse(self.app.status()["connected"])

    def test_cross_origin_command_rejected_even_with_token(self):
        request = urllib.request.Request(self.base + "/api/command", data=b'{"action":"connect"}',
                                         headers={"Content-Type": "application/json", "Origin": "https://example.org",
                                                  "X-Rebot-Token": self.server.token})
        with self.assertRaises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(request)
        self.assertEqual(error.exception.code, 403)

    def test_valid_command_and_status(self):
        request = urllib.request.Request(self.base + "/api/command", data=b'{"action":"heartbeat"}',
                                         headers={"Content-Type": "application/json", "X-Rebot-Token": self.server.token})
        with urllib.request.urlopen(request) as response:
            result = json.load(response)
        self.assertTrue(result["ok"])
        self.assertFalse(result["status"]["connected"])

    def test_http_rejects_simulation(self):
        for payload in ({"action": "demo"}, {"action": "mock_pose"}, {"action": "connect", "mode": "mock"}):
            request = urllib.request.Request(self.base + "/api/command", data=json.dumps(payload).encode(),
                                             headers={"Content-Type": "application/json", "X-Rebot-Token": self.server.token})
            with self.assertRaises(urllib.error.HTTPError) as error:
                urllib.request.urlopen(request)
            self.assertEqual(error.exception.code, 400)

    def test_camera_returns_real_png_bytes_in_mock_mode(self):
        self.app.command("connect", mode="mock")
        with urllib.request.urlopen(self.base + "/api/camera/front") as response:
            self.assertEqual(response.headers["Content-Type"], "image/png")
            self.assertTrue(response.read().startswith(b"\x89PNG\r\n\x1a\n"))

    def test_recorded_preview_never_changes_control_state(self):
        self.app.command("connect", mode="mock")
        self.app.command("teach")
        self.app.command("record_start", task="预览测试")
        for _ in range(3):
            self.app.tick()
        self.app.command("record_stop")
        identity = self.app.store.list()[0]["id"]
        with urllib.request.urlopen(self.base + f"/api/episodes/{identity}/preview?frame=1&camera=front") as response:
            self.assertTrue(response.read().startswith(b"\x89PNG"))
        self.assertEqual(self.app.status()["state"], "teaching")

    def test_recorded_quality_reports_unreviewed(self):
        self.app.command("connect", mode="mock")
        self.app.command("teach")
        self.app.command("record_start", task="预览测试")
        self.app.tick()
        self.app.command("record_stop")
        identity = self.app.store.list()[0]["id"]
        with urllib.request.urlopen(self.base + f"/api/episodes/{identity}/quality") as response:
            report = json.load(response)["report"]
        self.assertFalse(report["valid"])

    def test_device_scan_includes_named_camera_choices(self):
        choices = [{"id": "/dev/v4l/by-id/camera", "path": "/dev/video0", "index": 0, "name": "USB Camera"}]
        with patch("rebot_console.server.discover_cameras", return_value=choices, create=True):
            with urllib.request.urlopen(self.base + "/api/devices") as response:
                devices = json.load(response)
        self.assertEqual(devices.get("camera_devices"), choices)
        self.assertEqual(devices["cameras"], ["/dev/video0"])


if __name__ == "__main__":
    unittest.main()
