import threading
import time
import unittest

from rebot_console.cameras import CameraHub


class CameraLifecycleTests(unittest.TestCase):
    def test_recording_never_reuses_a_capture(self):
        hub = CameraHub()
        hub.mode, hub.active = "hardware", True
        stamp = time.monotonic()
        frame = (b"jpeg", stamp, "image/jpeg")
        hub.publish("front", frame, hub.generation)
        self.assertEqual(hub.record_frame("front", stamp, 0), frame)
        self.assertIsNone(hub.record_frame("front", stamp, stamp))

    def test_close_waits_for_capture_device_release(self):
        camera = CameraHub()
        started, released = threading.Event(), threading.Event()

        def capture(name, index, stop, generation):
            started.set()
            stop.wait(2)
            # Simulate a pending USB read followed by capture.release().
            time.sleep(.04)
            released.set()

        camera._capture = capture
        try:
            camera.start("hardware", {"front": 0})
            self.assertTrue(started.wait(1))
            camera.close()
            self.assertTrue(released.is_set(), "close returned while the USB device was still owned")
        finally:
            camera.close()
            released.wait(1)

    def test_capture_survives_transient_read_glitches_and_reopens(self):
        import sys
        import types
        from unittest.mock import patch
        import numpy as np

        opens = [0]
        reads = [0]
        good_frame = np.zeros((720, 1280, 3), dtype=np.uint8)
        good_frame[:, :, 1] = 180

        class FakeCap:
            def __init__(self):
                opens[0] += 1

            def set(self, *_args):
                return True

            def isOpened(self):
                return True

            def get(self, prop):
                if prop == 3:  # WIDTH
                    return 1280
                if prop == 4:  # HEIGHT
                    return 720
                if prop == 5:  # FPS
                    return 30.0
                return 0.0

            def read(self):
                reads[0] += 1
                # First open: 1 good frame (to verify), then 6 failures to trigger reopen;
                # second open: 2 transient failures (<5) then good frames.
                if opens[0] == 1:
                    if reads[0] == 1:
                        return True, good_frame
                    return False, None
                if reads[0] <= 9:
                    return False, None
                return True, good_frame

            def release(self):
                pass

        fake_cv2 = types.SimpleNamespace(
            CAP_V4L2=200,
            CAP_PROP_FOURCC=6,
            CAP_PROP_FRAME_WIDTH=3,
            CAP_PROP_FRAME_HEIGHT=4,
            CAP_PROP_FPS=5,
            CAP_PROP_BUFFERSIZE=38,
            CAP_PROP_CONVERT_RGB=16,
            CAP_PROP_POS_MSEC=0,
            IMREAD_COLOR=1,
            VideoWriter_fourcc=lambda *_a: 0,
            VideoCapture=lambda *_a: FakeCap(),
            imencode=lambda _ext, _arr: (True, np.frombuffer(b"\xff\xd8\xff\xe0" + b"\x00" * 32, dtype=np.uint8)),
            imdecode=lambda _buf, _flag: good_frame,
        )
        hub = CameraHub()
        with patch.dict(sys.modules, {"cv2": fake_cv2}), patch("rebot_console.cameras.configure_lab_camera"):
            hub.start("hardware", {"wrist": 0})
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                st = hub.status()["wrist"]
                if st["reconnects"] >= 1 and st["connected"] and opens[0] >= 2:
                    break
                time.sleep(0.02)
            st = hub.status()["wrist"]
            info = hub.frame_with_age("wrist", [0.0] * 7)
            hub.close()
        self.assertGreaterEqual(opens[0], 2)
        self.assertGreaterEqual(st["reconnects"], 1)
        self.assertGreaterEqual(st["drops"], 6)
        self.assertIsNotNone(info)
        self.assertLess(info[3], 0.5)

    def test_sustained_capture_failure_reports_fatal_camera_error(self):
        import sys
        import types
        from unittest.mock import patch

        class DeadCap:
            def set(self, *_args):
                return True

            def isOpened(self):
                return True

            def get(self, prop):
                return {3: 1280, 4: 720, 5: 30.0}.get(prop, 0.0)

            def read(self):
                return False, None

            def release(self):
                pass

        fake_cv2 = types.SimpleNamespace(
            CAP_V4L2=200,
            CAP_PROP_FOURCC=6,
            CAP_PROP_FRAME_WIDTH=3,
            CAP_PROP_FRAME_HEIGHT=4,
            CAP_PROP_FPS=5,
            CAP_PROP_BUFFERSIZE=38,
            CAP_PROP_CONVERT_RGB=16,
            CAP_PROP_POS_MSEC=0,
            VideoWriter_fourcc=lambda *_a: 0,
            VideoCapture=lambda *_a: DeadCap(),
        )
        hub = CameraHub()
        hub._retry_delay = 0.0
        hub._reopen_delay = 0.0
        with patch.dict(sys.modules, {"cv2": fake_cv2}), patch("rebot_console.cameras.configure_lab_camera"):
            hub.start("hardware", {"wrist": 0})
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                st = hub.status()["wrist"]
                if st["error"] == "相机读取中断，多次重连失败":
                    break
                time.sleep(0.01)
            st = hub.status()["wrist"]
            hub.close()
        self.assertFalse(st["connected"])
        self.assertEqual(st["error"], "相机读取中断，多次重连失败")
        self.assertEqual(st["reconnects"], 10)

    def test_record_frame_reanchors_slow_camera_drift_instead_of_dropping(self):
        from unittest.mock import patch

        hub = CameraHub()
        hub.active = True
        hub.generation = 1
        period = 1.0 / 30.0
        # Simulate camera running slightly slow (~29.97 Hz) after ~40s: cumulative drift exceeds +1 period.
        last = 100.0
        target = last + 0.002  # target has slipped behind camera cadence so captured_at > target + period
        captured_at = target + period + 0.004  # within 2*period of `last` (100.0393 - 100.0 = 39.3 ms)
        with patch("rebot_console.cameras.time.monotonic", return_value=captured_at):
            hub.publish("front", (b"jpg", captured_at, "image/jpeg"), generation=1)
            picked = hub.record_frame("front", target, last)
        self.assertIsNotNone(picked)
        self.assertAlmostEqual(picked[1], captured_at)
