import math
import unittest

from rebot_console.control import ControlError, HardwareControl, MockControl


class MockControlTests(unittest.TestCase):
    def test_connection_does_not_start_teaching(self):
        control = MockControl()
        control.connect()
        self.assertEqual(control.snapshot()["state"], "hold")

    def test_invalid_joint_or_gripper_never_changes_pose(self):
        control = MockControl()
        control.connect()
        before = control.snapshot()["joints"]
        for bad in ([math.nan] * 6, [10] * 6, [0] * 5):
            with self.assertRaises(ControlError):
                control.set_pose(bad)
        with self.assertRaises(ControlError):
            control.gripper(2)
        self.assertEqual(before, control.snapshot()["joints"])

    def test_replay_stop_holds_without_disconnecting(self):
        control = MockControl()
        control.connect()
        pose = control.snapshot()["joints"]
        control.replay([{"timestamp": 0, "state": pose, "action": pose},
                        {"timestamp": 1, "state": pose, "action": pose}])
        control.hold()
        self.assertTrue(control.snapshot()["connected"])
        self.assertEqual(control.snapshot()["state"], "hold")

    def test_hardware_control_snapshot_near_picks_closest_valid_sample(self):
        control = HardwareControl("fake.json", config={})
        for stamp, j0 in ((10.00, 0.1), (10.02, 0.2), (10.04, 0.4), (10.08, 0.8)):
            snap = {
                "connected": True, "state": "teaching", "feedback_valid": True,
                "joints": [j0] + [0.0] * 6, "sample_timestamp": stamp,
            }
            control.current = dict(snap)
            control.history.append((stamp, dict(snap)))
        picked = control.snapshot_near(10.023, 0.066)
        self.assertIsNotNone(picked)
        self.assertAlmostEqual(picked["sample_timestamp"], 10.02)
        self.assertAlmostEqual(picked["joints"][0], 0.2)
        self.assertIsNone(control.snapshot_near(10.20, 0.066))
        control.current["state"] = "hold"
        self.assertIsNone(control.snapshot_near(10.023, 0.066))


if __name__ == "__main__":
    unittest.main()
