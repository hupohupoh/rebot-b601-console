"""Unit tests for B601-DM forward kinematics, Jacobian, and CLIK solver."""
import math
import unittest

import numpy as np

from rebot_console.kinematics import (
    IK_JOINT_LIMITS,
    body_jacobian,
    forward_kinematics,
    matrix_to_rpy,
    pose_dict_from_joints,
    rpy_to_matrix,
    solve_ik,
)


class KinematicsTests(unittest.TestCase):
    def test_rpy_roundtrip_and_orthogonality(self):
        for roll, pitch, yaw in (
            (0.0, 0.0, 0.0),
            (0.4, -0.6, 1.2),
            (-1.5, 0.3, -2.1),
            (0.2, math.pi / 2 - 1e-4, -0.7),
        ):
            R = rpy_to_matrix(roll, pitch, yaw)
            np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(float(np.linalg.det(R)), 1.0, places=12)
            rpy = matrix_to_rpy(R)
            np.testing.assert_allclose(rpy_to_matrix(*rpy), R, atol=1e-6)

    def test_analytical_body_jacobian_matches_finite_difference(self):
        rng = np.random.default_rng(42)
        eps = 1e-7
        for _ in range(15):
            q = np.array([rng.uniform(lo + 0.1, hi - 0.1) for lo, hi in IK_JOINT_LIMITS])
            p0, R0, J = body_jacobian(q)
            J_num = np.zeros((6, 6))
            for i in range(6):
                qp = q.copy()
                qm = q.copy()
                qp[i] += eps
                qm[i] -= eps
                pp, Rp = forward_kinematics(qp)
                pm, Rm = forward_kinematics(qm)
                J_num[:3, i] = R0.T @ ((pp - pm) / (2 * eps))
                dR = R0.T @ ((Rp - Rm) / (2 * eps))
                J_num[3:, i] = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) * 0.5
            np.testing.assert_allclose(J, J_num, atol=1e-5)

    def test_fk_ik_roundtrip_and_cartesian_keyboard_steps(self):
        q_home = np.array([0.0, -0.7, -1.0, 0.0, 0.2, 0.0])
        p_home, R_home = forward_kinematics(q_home)
        # Base frame directions: +X forward, +Y left (J1 > 0), +Z up
        self.assertGreater(p_home[0], 0.20)
        self.assertGreater(p_home[2], 0.40)

        # Apply sequential 5 mm and 3 deg keyboard steps in all 6 DoF and verify IK tracks accurately
        q = q_home.copy()
        pos, rot = p_home.copy(), R_home.copy()
        deltas = [
            ([0.010, 0.0, 0.0], [0.0, 0.0, 0.0]),
            ([0.0, 0.010, 0.0], [0.0, 0.0, 0.0]),
            ([0.0, 0.0, -0.015], [0.0, 0.0, 0.0]),
            ([0.0, 0.0, 0.0], [math.radians(3.0), 0.0, 0.0]),
            ([0.0, 0.0, 0.0], [0.0, math.radians(-3.0), 0.0]),
            ([0.0, 0.0, 0.0], [0.0, 0.0, math.radians(4.0)]),
        ]
        for dp, dr in deltas:
            pos = pos + np.array(dp)
            rot = rpy_to_matrix(*dr) @ rot
            res = solve_ik(pos, rot, q)
            self.assertTrue(res.success, f"IK failed: pos_err={res.pos_error_m}, rot_err={res.rot_error_rad}")
            self.assertLess(float(np.max(np.abs(res.q - q))), 0.20)
            for val, (lo, hi) in zip(res.q, IK_JOINT_LIMITS):
                self.assertGreaterEqual(val, lo - 1e-9)
                self.assertLessEqual(val, hi + 1e-9)
            q = res.q

        info = pose_dict_from_joints(q, gripper=1.0)
        self.assertEqual(len(info["xyz_mm"]), 3)
        self.assertEqual(len(info["rpy_deg"]), 3)
        self.assertEqual(info["gripper"], 1.0)

    def test_unreachable_pose_reports_failure_within_joint_limits(self):
        q_home = np.array([0.0, -0.7, -1.0, 0.0, 0.2, 0.0])
        _, R_home = forward_kinematics(q_home)
        res = solve_ik(np.array([2.5, 0.0, 2.5]), R_home, q_home)
        self.assertFalse(res.success)
        for val, (lo, hi) in zip(res.q, IK_JOINT_LIMITS):
            self.assertGreaterEqual(val, lo - 1e-9)
            self.assertLessEqual(val, hi + 1e-9)


if __name__ == "__main__":
    unittest.main()
