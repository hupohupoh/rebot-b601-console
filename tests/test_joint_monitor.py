import time
import unittest
from unittest.mock import Mock

from rebot_console.joint_monitor import JointMonitor


class JointMonitorTests(unittest.TestCase):
    def test_stale_or_disconnected_worker_never_supplies_live_angles(self):
        monitor = JointMonitor()
        monitor.process = Mock()
        monitor.process.poll.return_value = None
        monitor.sample = dict(angles=[0.0] * 7, stamps=list(range(7)), sampled=time.monotonic())
        self.assertEqual(monitor.snapshot()["angles"], [0.0] * 7)
        monitor.sample["sampled"] -= 1
        self.assertIsNone(monitor.snapshot()["angles"])
        self.assertTrue(monitor.snapshot()["error"])
        monitor.sample["sampled"] = time.monotonic()
        monitor.process.poll.return_value = 1
        self.assertIsNone(monitor.snapshot()["angles"])
