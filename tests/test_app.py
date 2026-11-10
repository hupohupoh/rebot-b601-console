import tempfile
import time
import unittest
from pathlib import Path

from rebot_console.app import ConsoleApp
from rebot_console.control import ControlError


class ConsoleAppTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.app = ConsoleApp(Path(self.temp.name), run_background=False)

    def tearDown(self):
        self.app.close()
        self.temp.cleanup()

    def test_record_requires_teaching_and_stop_keeps_control(self):
        with self.assertRaises(ControlError):
            self.app.command("record_start", task="放入托盘")
        self.app.command("connect", mode="mock")
        with self.assertRaises(ControlError):
            self.app.command("record_start", task="放入托盘")
        self.app.command("teach")
        self.app.command("record_start", task="放入托盘")
        for _ in range(4):
            self.app.tick()
        self.app.command("record_stop")
        self.assertEqual(self.app.status()["state"], "teaching")
        self.assertTrue(self.app.status()["connected"])
        self.assertIsNone(self.app.status()["recording"])
        self.assertEqual(len(self.app.store.list()), 1)

    def test_hold_ends_episode_and_does_not_power_off(self):
        self.app.command("connect", mode="mock")
        self.app.command("teach")
        self.app.command("record_start", task="测试")
        self.app.tick()
        self.app.command("hold")
        self.assertEqual(self.app.status()["state"], "hold")
        self.assertTrue(self.app.status()["connected"])
        self.assertIsNone(self.app.status()["recording"])

    def test_hardware_does_not_fall_back_to_mock(self):
        with self.assertRaises(ControlError):
            self.app.command("connect", mode="hardware")
        self.assertFalse(self.app.status()["connected"])

    def test_lost_browser_heartbeat_stops_recording(self):
        self.app.command("connect", mode="mock")
        self.app.command("teach")
        self.app.command("record_start", task="测试")
        self.app.last_heartbeat = time.monotonic() - 10
        self.app.tick()
        self.assertEqual(self.app.status()["state"], "hold")
        self.assertIsNone(self.app.status()["recording"])

    def test_replay_camera_failure_never_leaves_motion_running(self):
        self.app.command("connect", mode="mock")
        self.app.command("teach")
        self.app.command("record_start", task="测试")
        for _ in range(4):
            self.app.tick()
        self.app.command("record_stop")
        identity = self.app.store.list()[0]["id"]
        self.app.command("review", id=identity, success=True)
        self.app.command("hold")
        self.app.cameras.close()
        with self.assertRaises(ControlError):
            self.app.command("replay", id=identity)
        self.assertEqual(self.app.status()["state"], "hold")
        self.assertIsNone(self.app.status()["recording"])

    def test_faulted_replay_is_interrupted_not_finished(self):
        self.app.command("connect", mode="mock")
        self.app.command("teach")
        self.app.command("record_start", task="测试")
        self.app.tick()
        self.app.control.state = "fault"
        self.app.tick()
        self.assertIsNone(self.app.status()["recording"])
        self.assertEqual(self.app.store.list()[0]["status"], "interrupted")

    def test_reconnect_cannot_change_active_recording_origin(self):
        self.app.command("connect", mode="mock")
        self.app.command("teach")
        self.app.command("record_start", task="测试")
        self.app.control.connected = False
        with self.assertRaises(ControlError):
            self.app.command("connect", mode="mock")


if __name__ == "__main__":
    unittest.main()
