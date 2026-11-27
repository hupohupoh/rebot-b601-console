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

    def test_gripper_commands_mark_keyframes_during_recording(self):
        self.app.command("connect", mode="mock")
        self.app.command("teach")
        self.app.command("record_start", task="test gripper keyframes")
        identity = self.app.recording["id"]
        # Command issued before frame 0 lands is flushed onto the first recorded frame.
        self.app.command("gripper", value=1.0)
        self.app.tick()
        self.app.tick()
        self.app.tick()
        self.app.command("gripper", value=0.0)
        self.app.command("gripper", value=0.0)
        self.app.command("record_stop")
        self.app.command("gripper", value=1.0)
        frames = self.app.store.read_frames(identity)
        self.assertEqual(self.app.store.get(identity)["keyframes"], [
            {"frame_index": 0, "timestamp": frames[0]["timestamp"], "action": "open", "gripper_target": 1.0},
            {"frame_index": 2, "timestamp": frames[2]["timestamp"], "action": "close", "gripper_target": 0.0},
        ])

    def test_gripper_config_updates_persists_and_validates(self):
        self.assertEqual(self.app.status()["gripper_config"], {"close_limit": 0.1, "open_limit": 0.9, "torque": 0.3})
        for bad in (
            {"close_limit": 0.9, "open_limit": 0.9, "torque": 0.3},
            {"close_limit": -0.1, "open_limit": 0.9, "torque": 0.3},
            {"close_limit": 0.1, "open_limit": 1.1, "torque": 0.3},
            {"close_limit": 0.1, "open_limit": 0.9, "torque": 2.5},
            {"close_limit": 0.1, "open_limit": 0.9, "torque": True},
        ):
            with self.assertRaises(ControlError):
                self.app.command("gripper_config", config=bad)
        state = self.app.command("gripper_config", config={"close_limit": 0.15, "open_limit": 0.85, "torque": 0.45})
        self.assertEqual(state["gripper_config"], {"close_limit": 0.15, "open_limit": 0.85, "torque": 0.45})
        # Camera/task configure must keep persisted gripper_config intact.
        self.app.command("configure", config={"cameras": {}, "task": "保持夹爪参数"})
        reloaded = ConsoleApp(self.app.root, run_background=False)
        try:
            self.assertEqual(reloaded.status()["gripper_config"], {"close_limit": 0.15, "open_limit": 0.85, "torque": 0.45})
        finally:
            reloaded.close()
        self.app.command("connect", mode="mock")
        self.app.command("teach")
        live = self.app.command("gripper_config", config={"close_limit": 0.2, "open_limit": 0.8, "torque": 0.5})
        self.assertEqual(live["gripper_config"], {"close_limit": 0.2, "open_limit": 0.8, "torque": 0.5})
        self.assertEqual(self.app.control.gripper_cfg, {"close_limit": 0.2, "open_limit": 0.8, "torque": 0.5})

    def test_recording_camera_sync_error_never_disarms_native_teaching(self):
        from unittest.mock import MagicMock
        control = MagicMock()
        now = time.monotonic()
        snap = {
            "connected": True, "state": "teaching", "powered": True, "native": True,
            "feedback_valid": True, "joints": [0.0] * 7, "action": [0.0] * 7,
            "gripper_target": 0.5, "sample_timestamp": now, "feedback_timestamp": 1,
            "feedback_timestamp_clock": "dm_adapter_ticks",
        }
        control.snapshot.return_value = snap
        self.app.control = control
        self.app.mode = "hardware"
        self.app.cameras.mode = "hardware"
        self.app.cameras.active = True
        self.app.camera_config = {"front": 0, "wrist": 1}
        with patch.object(self.app.cameras, "status", return_value={
            "front": {"connected": True, "simulated": False, "error": None, "capture_fps": 30.0},
            "wrist": {"connected": True, "simulated": False, "error": None, "capture_fps": 30.0},
        }):
            self.app.command("record_start", task="同步异常处理")
        identity = self.app.recording["id"]
        with patch.object(self.app, "tick", side_effect=ControlError("front 相机与关节时序相差超过一帧")):
            self.app.stop.set()
            with patch.object(self.app.stop, "is_set", side_effect=[False, True]):
                self.app._run()
        self.assertIsNone(self.app.recording)
        control.hold.assert_not_called()
        meta = self.app.store.get(identity)
        self.assertEqual(meta["status"], "interrupted")
        self.assertIn("front 相机与关节时序相差超过一帧", meta["interruption_reason"])
        self.assertIn("front 相机与关节时序相差超过一帧", self.app.last_error)

    def test_recording_aligns_joint_snapshot_to_camera_timestamp(self):
        from rebot_console.cameras import simulated_png
        from rebot_console.control import HardwareControl
        ctrl = HardwareControl("fake.json", config={})
        ctrl.snapshot_stale_seconds = 0.25
        base = 100.0
        for offset, j0 in ((0.00, 0.11), (0.02, 0.22), (0.04, 0.44), (0.08, 0.88)):
            s = {
                "connected": True, "state": "teaching", "powered": True, "native": True,
                "feedback_valid": True, "joints": [j0, 0, 0, 0, 0, 0, 0.5],
                "action": [j0, 0, 0, 0, 0, 0, 0.5], "gripper_target": 0.5,
                "sample_timestamp": base + offset, "feedback_timestamp": int(offset * 1000),
                "feedback_timestamp_clock": "dm_adapter_ticks",
            }
            ctrl.current = dict(s)
            ctrl.snapshot_received = base + 0.085
            ctrl.history.append((base + offset, dict(s)))
        self.app.control = ctrl
        self.app.mode = "hardware"
        self.app.cameras.mode = "hardware"
        self.app.cameras.active = True
        self.app.camera_config = {"front": 0, "wrist": 1}
        jpg = simulated_png([0] * 7)
        with patch("rebot_console.control.time.monotonic", return_value=base + 0.085), \
             patch("rebot_console.app.time.monotonic", return_value=base + 0.085), \
             patch.object(self.app.cameras, "status", return_value={
                 "front": {"connected": True, "simulated": False, "error": None, "capture_fps": 30.0},
                 "wrist": {"connected": True, "simulated": False, "error": None, "capture_fps": 30.0},
             }), \
             patch.object(self.app.cameras, "record_frame", side_effect=[
                 (jpg, base + 0.018, "image/png"),
                 (jpg, base + 0.024, "image/png"),
             ]):
            self.app.command("record_start", task="时序对齐")
            identity = self.app.recording["id"]
            self.app.tick()
        frames = self.app.store.read_frames(identity)
        self.assertEqual(len(frames), 1)
        self.assertAlmostEqual(frames[0]["state"][0], 0.22)
        self.assertAlmostEqual(frames[0]["joint_timestamp"], -0.001, delta=0.005)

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

    def test_controller_fault_surfaces_full_error_without_recording(self):
        with patch.object(self.app, "control") as control:
            control.snapshot.return_value = {
                "connected": False, "state": "fault", "joints": [0] * 7,
                "action": None, "feedback_valid": False, "powered": False,
                "gripper_target": 0.0, "control_hz": 50,
                "error": "J4 速度超限触发保护: 当前 +4.50 rad/s，上限 ±4.0 rad/s",
            }
            self.app.tick()
            status = self.app.status()
            self.assertIn("J4 速度超限", status["last_error"])
            self.assertIn("4.50", status["last_error"])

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
