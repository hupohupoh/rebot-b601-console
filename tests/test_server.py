import json
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from unittest.mock import patch

from rebot_console.app import ConsoleApp
from rebot_console.cameras import simulated_png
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


    def test_monitor_replays_recorded_images_and_motor_angles_without_control(self):
        meta = {"simulation": False, "fps": 30, "camera_names": ["front", "wrist"]}
        identity = self.app.store.start("White block to A1", meta)
        state = [0.1, -0.2, -0.3, -0.4, 0.5, 0.6, 0.5]
        image = simulated_png(state)
        for timestamp in (2.0, 2.05):
            self.app.store.append(identity, {
                "timestamp": timestamp, "state": state, "action": state,
                "gripper_target": state[-1], "feedback_valid": True, "mode": "teaching",
                "camera_timestamps": {"front": timestamp, "wrist": timestamp},
            }, {"front": image, "wrist": image})
        self.app.store.finish(identity)

        with urllib.request.urlopen(self.base + "/monitor") as response:
            html = response.read()
        self.assertIn(b"/monitor.js", html)
        self.assertIn(self.server.token.encode(), html)
        with urllib.request.urlopen(self.base + "/api/monitor/recordings") as response:
            recordings = json.load(response)["recordings"]
        self.assertEqual(recordings[0]["id"], identity)
        detail = self.base + f"/api/monitor/recordings/episode/{identity}"
        with urllib.request.urlopen(detail) as response:
            frames = json.load(response)["frames"]
        self.assertAlmostEqual(frames[1]["time"], 0.05)
        self.assertEqual(frames[1]["joints"][:6], state[:6])
        self.assertAlmostEqual(frames[1]["joints"][6], -2.83616003449)
        with urllib.request.urlopen(detail + "/1/wrist") as response:
            self.assertEqual(response.read(), image)
        self.assertFalse(self.app.status()["connected"])

    def test_monitor_uses_capture_motor_angle_and_lists_sampled_runs(self):
        root = Path(self.temp.name)
        capture = root / "capture_tests" / "capture-720"
        (capture / "front").mkdir(parents=True)
        (capture / "capture.json").write_text(json.dumps({"source": "hardware", "fps": 30, "frames": 1}))
        row = {"frame": 0, "target_monotonic": 123.0, "joint_radians": [0, 0, 0, 0, 0, 0, -4.0]}
        (capture / "frames.jsonl").write_text(json.dumps(row) + "\n")
        (capture / "front" / "000000.jpg").write_bytes(b"\xff\xd8\xffsample")
        run = root / "diagnostics" / "vla-a1-20261127T181622"
        run.mkdir(parents=True)
        (run / "result.json").write_text(json.dumps({"phase": "completed", "step": 360}))
        (run / "telemetry.jsonl").write_text(json.dumps({"elapsed_s": 0.08, "joints": [0, 0, 0, -0.2, 0, 0, .5], "feedback_valid": True}) + "\n")
        (run / "t00-front.jpg").write_bytes(b"\xff\xd8\xffsample")
        with urllib.request.urlopen(self.base + "/api/monitor/recordings") as response:
            clips = json.load(response)["recordings"]
        self.assertEqual({clip["kind"] for clip in clips}, {"capture", "run"})
        with urllib.request.urlopen(self.base + "/api/monitor/recordings/capture/capture-720") as response:
            frames = json.load(response)["frames"]
        self.assertEqual(frames[0]["joints"][6], -4.0)
        self.assertEqual(frames[0]["cameras"], ["front"])
        with urllib.request.urlopen(self.base + "/api/monitor/recordings/run/" + run.name) as response:
            sampled = json.load(response)["frames"]
        self.assertEqual(sampled[0]["joints"][3], -0.2)
        with self.assertRaises(urllib.error.HTTPError):
            urllib.request.urlopen(self.base + "/api/monitor/recordings/run/%2e%2e")

    def test_monitor_records_observations_without_connecting_the_arm(self):
        hub = self.app.cameras
        hub.active, hub.mode = True, "hardware"
        angles = [.1, -.2, -.3, -.4, .5, .6, -4.]
        for camera in ("front", "wrist"):
            hub.publish(camera, (b"\xff\xd8\xffsample", time.monotonic(), "image/jpeg"), hub.generation)

        def post(action):
            request = urllib.request.Request(self.base + "/api/command", data=json.dumps({"action": action}).encode(),
                headers={"Content-Type": "application/json", "X-Rebot-Token": self.server.token})
            with urllib.request.urlopen(request) as response:
                return json.load(response)

        with patch.object(self.app.joint_monitor, "snapshot", return_value={"angles": angles}), \
                patch.object(self.app.joint_monitor, "sample_near", return_value={"angles": angles}):
            recording = post("monitor_record_start")["monitor_recording"]
            deadline = time.monotonic() + 1
            while not self.server.recorder.status()["frames"] and time.monotonic() < deadline:
                time.sleep(.02)
            saved = post("monitor_record_stop")["monitor_recording"]
        self.assertEqual(saved["frames"], 1)
        self.assertFalse(saved["active"])
        with urllib.request.urlopen(self.base + f"/api/monitor/recordings/recording/{recording['id']}") as response:
            frames = json.load(response)["frames"]
        self.assertEqual(frames[0]["joints"], angles)
        self.assertEqual(frames[0]["cameras"], ["front", "wrist"])
        self.assertFalse(self.app.control.snapshot()["connected"])

    def test_clear_error_resets_disconnected_fault_and_clears_strategy_error(self):
        self.app.control.state = "fault"
        self.app.last_error = "操作失败"
        self.app.vla._state.update(phase="error", error="策略失败")
        result = self.app.command("clear_error")
        self.assertEqual(result["state"], "disconnected")
        self.assertIsNone(result["last_error"])
        self.assertEqual(result["vla"]["phase"], "idle")
        self.assertIsNone(result["vla"]["error"])

    def test_clear_error_refuses_an_energized_controller(self):
        with patch.object(self.app.control, "snapshot", return_value={"powered": True}):
            with self.assertRaisesRegex(ValueError, "请先结束使能"):
                self.app.command("clear_error")


if __name__ == "__main__":
    unittest.main()
