import threading
import time
import unittest

from rebot_console.cameras import CameraHub


class CameraLifecycleTests(unittest.TestCase):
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
