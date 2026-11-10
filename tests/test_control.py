import math
import unittest

from rebot_console.control import ControlError, MockControl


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


if __name__ == "__main__":
    unittest.main()
