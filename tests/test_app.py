import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from rebot_console.app import ConsoleApp
from rebot_console.control import ControlError


class ConsoleAppTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.app = ConsoleApp(Path(self.temp.name), run_background=False)

    def tearDown(self):
        self.app.close()
        self.temp.cleanup()

    def test_keyframe_survives_stop_and_duplicate_press(self):
        self.app.command("connect", mode="mock")
        self.app.command("teach")
        self.app.command("record_start", task="test")
        self.app.tick()
        identity = self.app.recording["id"]
        for _ in range(2):
            self.app.command("mark_keyframe", episode_id=identity)
        self.app.command("record_stop")
        frame = self.app.store.read_frames(identity)[-1]
        self.assertEqual(self.app.store.get(identity)["keyframes"],
                         [{"frame_index": 0, "timestamp": frame["timestamp"]}])
        with self.assertRaises(ControlError):
            self.app.command("mark_keyframe", episode_id=identity)

    def test_joint_monitor_has_no_control_authority(self):
        with patch.object(self.app, "joint_monitor") as monitor:
            monitor.snapshot.return_value = {"active": True, "angles": [0.2] * 7}
            state = self.app.command("joint_preview")
            monitor.start.assert_called_once()
            self.assertFalse(state["connected"])
            self.assertFalse(state["feedback_valid"])
            self.assertIsNone(state["recording"])
            self.assertEqual(state["joint_preview"]["angles"], [0.2] * 7)
            for action in ("connect", "demo", "record_start"):
                with self.assertRaises(ControlError):
                    self.app.command(action)
            self.app.command("joint_stop")
            monitor.stop.assert_called_once()

    def test_connected_controller_excludes_joint_monitor(self):
        self.app.command("connect", mode="mock")
        with self.assertRaises(ControlError):
            self.app.command("joint_preview")

    def test_real_capture_trial_rejects_mock_camera_inputs(self):
        self.app.command("connect", mode="mock")
        with self.assertRaises(ControlError):
            self.app.command("capture_test")
        self.assertIsNone(self.app.status()["capture_test"])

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

    def start_camera_preview(self):
        self.app.command("configure", config={"cameras": {"front": 0, "wrist": 2}})
        with patch.object(self.app.cameras, "_capture"):
            return self.app.command("camera_preview")

    def test_camera_preview_never_connects_robot(self):
        state = self.start_camera_preview()
        self.assertTrue(state["camera_preview"])
        self.assertFalse(state["connected"])
        self.assertFalse(state["feedback_valid"])
        self.assertEqual(self.app.cameras.mode, "hardware")
        self.assertFalse(state["cameras"]["front"]["simulated"])
        self.assertEqual(self.app.store.list(), [])
        with self.assertRaises(ControlError):
            self.app.command("record_start", task="不能记录虚拟关节和真实画面")

    def test_camera_preview_requires_configured_device(self):
        with self.assertRaisesRegex(ControlError, "相机"):
            self.app.command("camera_preview")
        self.assertFalse(self.app.cameras.active)

    def test_camera_preview_cannot_replace_connected_robot_cameras(self):
        self.app.command("connect", mode="mock")
        with self.assertRaisesRegex(ControlError, "断开"):
            self.app.command("camera_preview")
        self.assertEqual(self.app.cameras.mode, "mock")

    def test_preview_blocks_mixed_robot_sources(self):
        self.start_camera_preview()
        for action, payload in [("connect", {"mode": "mock"}), ("demo", {})]:
            with self.subTest(action=action):
                with self.assertRaisesRegex(ControlError, "预览"):
                    self.app.command(action, **payload)
        self.assertFalse(self.app.control.snapshot()["connected"])
        self.assertTrue(self.app.cameras.active)

    def test_preview_mapping_updates_and_persists_without_connecting_robot(self):
        from tests.test_devices import DEVICES
        self.start_camera_preview()
        mapping = {"front": DEVICES[1]["id"], "wrist": DEVICES[0]["id"]}
        with patch("rebot_console.devices.discover_cameras", return_value=DEVICES), patch.object(self.app.cameras, "_capture"):
            state = self.app.command("configure", config={"cameras": mapping})
        self.assertEqual(state["camera_config"], mapping)
        self.assertTrue(state["camera_preview"])
        self.assertFalse(state["connected"])
        reloaded = ConsoleApp(self.app.root, run_background=False)
        try:
            self.assertEqual(reloaded.camera_config, mapping)
        finally:
            reloaded.close()

    def test_preview_stop_releases_cameras_and_keeps_robot_disconnected(self):
        self.start_camera_preview()
        state = self.app.command("camera_stop")
        self.assertFalse(state["camera_preview"])
        self.assertFalse(self.app.cameras.active)
        self.assertFalse(state["connected"])
        self.app.command("connect", mode="mock")
        with self.assertRaisesRegex(ControlError, "断开"):
            self.app.command("camera_stop")

    def test_duplicate_camera_device_is_rejected(self):
        with self.assertRaisesRegex(ControlError, "不同"):
            self.app.command("configure", config={"cameras": {"front": 0, "wrist": 0}})


if __name__ == "__main__":
    unittest.main()
