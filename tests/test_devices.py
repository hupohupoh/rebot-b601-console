import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from rebot_console.devices import discover_cameras, resolve_camera_source, validate_camera_config


DEVICES = [
    {"id": "/dev/v4l/by-id/front-camera", "path": "/dev/video0", "index": 0, "name": "IR-Camera"},
    {"id": "/dev/v4l/by-id/wrist-camera", "path": "/dev/video2", "index": 2, "name": "USB Camera"},
]


class CameraDiscoveryTests(unittest.TestCase):
    def test_metadata_nodes_are_not_camera_choices(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            dev, sysfs = root / "dev", root / "sys"
            dev.mkdir()
            sysfs.mkdir()
            for name in ("video0", "video1", "video2"):
                (dev / name).touch()
                (sysfs / name).mkdir()
            capabilities = {"video0": {"name": "IR-Camera", "bus": "usb-1", "capture": True},
                            "video1": {"name": "IR-Camera", "bus": "usb-1", "capture": False},
                            "video2": {"name": "USB Camera", "bus": "usb-2", "capture": True}}
            with patch("rebot_console.devices._read_capabilities", side_effect=lambda path: capabilities[path.name]):
                cameras = discover_cameras(dev, sysfs)
            self.assertEqual([camera["index"] for camera in cameras], [0, 2])
            self.assertEqual([camera["name"] for camera in cameras], ["IR-Camera", "USB Camera"])

    def test_stable_identity_survives_video_number_change(self):
        moved = [{**DEVICES[0], "path": "/dev/video6", "index": 6}]
        self.assertEqual(resolve_camera_source(DEVICES[0]["id"], moved), DEVICES[0]["id"])
        with self.assertRaisesRegex(ValueError, "未连接"):
            resolve_camera_source(DEVICES[1]["id"], moved)

    def test_selection_accepts_one_camera_and_preserves_stable_id(self):
        selected = {"front": DEVICES[0]["id"]}
        self.assertEqual(validate_camera_config(selected, DEVICES), selected)
        self.assertEqual(validate_camera_config({}, DEVICES), {})

    def test_duplicate_physical_camera_cannot_use_two_roles(self):
        with self.assertRaisesRegex(ValueError, "不同"):
            validate_camera_config({"front": 0, "wrist": DEVICES[0]["id"]}, DEVICES)

    def test_unlisted_paths_and_invalid_values_are_rejected(self):
        for value in ("/etc/passwd", "/dev/ttyACM0", "http://camera", True, -1, 17):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    validate_camera_config({"front": value}, DEVICES)

    def test_invalid_role_is_rejected(self):
        with self.assertRaises(ValueError):
            validate_camera_config({"unknown": 0}, DEVICES)
