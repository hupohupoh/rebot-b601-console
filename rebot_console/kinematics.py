"""Pure-NumPy B601-DM forward kinematics, analytical body Jacobian, and active-limit CLIK solver.

Kinematic chain and end-effector frame (`end_link`) match Seeed's official
`reBotArm_control_py` (`urdf/DM/urdf/ReBot_Arm_DM.urdf`, commit 3524ebc5) without requiring
Pinocchio at runtime.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np

from .control import JOINT_LIMITS


# Exact joint chain from official Seeed ReBot_Arm_DM.urdf: (origin_xyz_m, origin_rpy_rad, axis_xyz)
DM_URDF_JOINTS = (
    ((-8.416e-5, 0.0, 0.08465), (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
    ((0.020084, 0.031625, 0.05555), (-1.5708, 0.0, 0.0), (0.0, 0.0, -1.0)),
    ((-0.264, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
    ((0.2426, -0.054, -0.001625), (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
    ((0.078308, -0.0375, -0.03), (-1.5708, 0.0, 0.0), (0.0, 0.0, 1.0)),
    ((0.028008, 0.0, 0.04), (0.0, 1.5708, 0.0), (0.0, 0.0, 1.0)),
)
# Fixed transform link6 -> end_link (official end_effector_frame in config/rebotarm_dm.yaml)
DM_END_JOINT_XYZ = np.array([0.0, 0.0, 0.15539], dtype=np.float64)
DM_END_JOINT_RPY = (0.0, -1.5708, 3.1415)

# Intersection of console JOINT_LIMITS and native URDF limits (J3 native lower limit is -3.14 rad)
IK_JOINT_LIMITS = (
    (max(JOINT_LIMITS[0][0], -2.80), min(JOINT_LIMITS[0][1], 2.80)),
    (max(JOINT_LIMITS[1][0], -3.14), min(JOINT_LIMITS[1][1], 0.0)),
    (max(JOINT_LIMITS[2][0], -3.14), min(JOINT_LIMITS[2][1], 0.0)),
    (max(JOINT_LIMITS[3][0], -1.87), min(JOINT_LIMITS[3][1], 1.57)),
    (max(JOINT_LIMITS[4][0], -1.57), min(JOINT_LIMITS[4][1], 1.57)),
    (max(JOINT_LIMITS[5][0], -3.14), min(JOINT_LIMITS[5][1], 3.14)),
)


@dataclass
class IKResult:
    q: np.ndarray
    success: bool
    pos_error_m: float
    rot_error_rad: float
    iterations: int


def _skew(vec: np.ndarray) -> np.ndarray:
    x, y, z = float(vec[0]), float(vec[1]), float(vec[2])
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]], dtype=np.float64)


def rot_axis(axis, angle: float) -> np.ndarray:
    a = np.asarray(axis, dtype=np.float64)
    norm = float(np.linalg.norm(a))
    if norm == 0.0:
        return np.eye(3, dtype=np.float64)
    a = a / norm
    K = _skew(a)
    return np.eye(3, dtype=np.float64) + math.sin(angle) * K + (1.0 - math.cos(angle)) * (K @ K)


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF / Pinocchio extrinsic XYZ (intrinsic ZYX): R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def matrix_to_rpy(rot: np.ndarray) -> np.ndarray:
    """Extract [roll, pitch, yaw] (rad) matching Pinocchio `pin.rpy.matrixToRpy`."""
    R = np.asarray(rot, dtype=np.float64)
    sy = math.hypot(R[0, 0], R[1, 0])
    if sy > 1e-7:
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        # Gimbal lock (pitch near +-pi/2): set yaw = 0 and solve roll cleanly
        yaw = 0.0
        pitch = math.atan2(-R[2, 0], sy)
        roll = math.atan2(-R[1, 2], R[1, 1])
    return np.array([roll, pitch, yaw], dtype=np.float64)


_JOINT_STATIC = tuple(
    (np.array(xyz, dtype=np.float64), rpy_to_matrix(*rpy), np.array(axis, dtype=np.float64))
    for xyz, rpy, axis in DM_URDF_JOINTS
)
_END_ROT = rpy_to_matrix(*DM_END_JOINT_RPY)


def forward_kinematics_chain(q6) -> tuple[np.ndarray, np.ndarray, list[np.ndarray], list[np.ndarray]]:
    """Return (end_pos, end_rot, joint_origins_world, joint_axes_world) for 6 arm joints (rad)."""
    q = np.asarray(q6, dtype=np.float64)
    if q.shape != (6,) or not np.all(np.isfinite(q)):
        raise ValueError("关节角必须为 6 个有限弧度值")
    R = np.eye(3, dtype=np.float64)
    p = np.zeros(3, dtype=np.float64)
    origins = []
    axes = []
    for idx, (xyz, R_orig, axis_local) in enumerate(_JOINT_STATIC):
        p = p + R @ xyz
        R = R @ R_orig
        origins.append(p.copy())
        axes.append(R @ axis_local)
        R = R @ rot_axis(axis_local, float(q[idx]))
    p_end = p + R @ DM_END_JOINT_XYZ
    R_end = R @ _END_ROT
    return p_end, R_end, origins, axes


def forward_kinematics(q6) -> tuple[np.ndarray, np.ndarray]:
    """Compute B601-DM `end_link` world position (m) and 3x3 rotation matrix."""
    p_end, R_end, _, _ = forward_kinematics_chain(q6)
    return p_end, R_end


def pose_dict_from_joints(q6, gripper: float | None = None) -> dict:
    """Format end-effector pose in human-friendly mm and degrees for UI & telemetry."""
    pos, rot = forward_kinematics(q6)
    rpy = matrix_to_rpy(rot)
    out = {
        "xyz_mm": [round(float(v) * 1000.0, 2) for v in pos],
        "rpy_deg": [round(math.degrees(float(v)), 2) for v in rpy],
    }
    if gripper is not None:
        out["gripper"] = round(float(gripper), 3)
    return out


def body_jacobian(q6) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Compute (pos, rot, J_local) where J_local is the 6x6 body Jacobian in `end_link` frame."""
    p_end, R_end, origins, axes = forward_kinematics_chain(q6)
    R_inv = R_end.T
    J = np.zeros((6, 6), dtype=np.float64)
    for idx in range(6):
        w_world = axes[idx]
        v_world = np.cross(w_world, p_end - origins[idx])
        J[:3, idx] = R_inv @ v_world
        J[3:, idx] = R_inv @ w_world
    return p_end, R_end, J


def so3_log(R: np.ndarray) -> np.ndarray:
    """Logarithm map SO(3) -> R^3 rotation vector."""
    cos_theta = max(-1.0, min(1.0, 0.5 * (float(np.trace(R)) - 1.0)))
    theta = math.acos(cos_theta)
    diff = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]], dtype=np.float64)
    if theta < 1e-7:
        return 0.5 * diff
    if math.pi - theta < 1e-5:
        # Near pi rotation: extract axis from (R + I) / 2
        diag = np.maximum(0.0, 0.5 * (np.diag(R) + 1.0))
        axis = np.sqrt(diag)
        idx = int(np.argmax(axis))
        for j in range(3):
            if j != idx and R[idx, j] + R[j, idx] < 0:
                axis[j] = -axis[j]
        norm = float(np.linalg.norm(axis))
        if norm > 1e-9:
            axis = axis / norm
        if float(np.dot(axis, diff)) < 0:
            axis = -axis
        return theta * axis
    return (0.5 * theta / math.sin(theta)) * diff


def se3_log6(R_cur: np.ndarray, p_cur: np.ndarray, R_des: np.ndarray, p_des: np.ndarray) -> tuple[np.ndarray, float, float]:
    """Compute 6D local SE(3) error twist log6(T_cur^{-1} * T_des) = [v_err; w_err]."""
    R_rel = R_cur.T @ R_des
    p_rel = R_cur.T @ (p_des - p_cur)
    w = so3_log(R_rel)
    theta = float(np.linalg.norm(w))
    if theta < 1e-7:
        v = p_rel
    else:
        W = _skew(w)
        theta2 = theta * theta
        # V^{-1} = I - 0.5 W + (1/theta^2) * (1 - (theta/2) cot(theta/2)) W^2
        coeff = (1.0 - 0.5 * theta / math.tan(0.5 * theta)) / theta2
        V_inv = np.eye(3, dtype=np.float64) - 0.5 * W + coeff * (W @ W)
        v = V_inv @ p_rel
    err = np.concatenate([v, w])
    pos_err = float(np.linalg.norm(p_des - p_cur))
    return err, pos_err, theta


def _active_limit_dls_step(
    q: np.ndarray,
    J: np.ndarray,
    err: np.ndarray,
    lo: np.ndarray,
    hi: np.ndarray,
    damping: float,
    step_size: float,
) -> np.ndarray:
    """Damped least-squares step with active joint-limit projection (matches Seeed CLIK)."""
    free = np.ones(6, dtype=bool)
    eps = 1e-9
    dq = np.zeros(6, dtype=np.float64)
    for _ in range(7):
        J_free = J[:, free]
        dq.fill(0.0)
        if J_free.shape[1] == 0:
            return dq
        system = J_free @ J_free.T
        system.flat[:: system.shape[0] + 1] += damping
        dq[free] = step_size * (J_free.T @ np.linalg.solve(system, err))
        at_lower = (q <= lo + eps) & (dq < 0.0)
        at_upper = (q >= hi - eps) & (dq > 0.0)
        newly_blocked = (at_lower | at_upper) & free
        if not np.any(newly_blocked):
            return dq
        free[newly_blocked] = False
    return dq


def solve_ik(
    target_pos,
    target_rot: np.ndarray,
    q_seed,
    *,
    limits=IK_JOINT_LIMITS,
    max_iter: int = 120,
    pos_tol_m: float = 1.5e-3,
    rot_tol_rad: float = 2.5e-2,
    step_size: float = 0.6,
    damping: float = 1e-4,
) -> IKResult:
    """Solve 6-DoF inverse kinematics seeded at `q_seed` for smooth teleop continuity."""
    p_des = np.asarray(target_pos, dtype=np.float64)
    R_des = np.asarray(target_rot, dtype=np.float64)
    if p_des.shape != (3,) or R_des.shape != (3, 3) or not (np.all(np.isfinite(p_des)) and np.all(np.isfinite(R_des))):
        raise ValueError("目标末端位姿包含无效数值")
    lo = np.array([lim[0] for lim in limits], dtype=np.float64)
    hi = np.array([lim[1] for lim in limits], dtype=np.float64)
    q = np.clip(np.asarray(q_seed, dtype=np.float64), lo, hi)

    p_cur, R_cur, J = body_jacobian(q)
    err, pos_err, rot_err = se3_log6(R_cur, p_cur, R_des, p_des)
    prev_norm = float(np.linalg.norm(err))
    if pos_err <= pos_tol_m and rot_err <= rot_tol_rad:
        return IKResult(q=q, success=True, pos_error_m=pos_err, rot_error_rad=rot_err, iterations=0)

    for iteration in range(1, max_iter + 1):
        lam = damping * max(1.0, prev_norm * 10.0)
        dq = _active_limit_dls_step(q, J, err, lo, hi, lam, step_size)
        if float(np.linalg.norm(dq)) < 1e-11:
            break
        alpha = 1.0
        accepted = False
        for _ in range(8):
            q_cand = np.clip(q + alpha * dq, lo, hi)
            p_cand, R_cand = forward_kinematics(q_cand)
            err_cand, p_e, r_e = se3_log6(R_cand, p_cand, R_des, p_des)
            cand_norm = float(np.linalg.norm(err_cand))
            if cand_norm < prev_norm:
                q = q_cand
                prev_norm = cand_norm
                pos_err, rot_err = p_e, r_e
                accepted = True
                break
            alpha *= 0.5
        if not accepted:
            break
        if pos_err <= pos_tol_m and rot_err <= rot_tol_rad:
            return IKResult(q=q, success=True, pos_error_m=pos_err, rot_error_rad=rot_err, iterations=iteration)
        p_cur, R_cur, J = body_jacobian(q)
        err, pos_err, rot_err = se3_log6(R_cur, p_cur, R_des, p_des)

    ok = pos_err <= pos_tol_m and rot_err <= rot_tol_rad
    return IKResult(q=q, success=ok, pos_error_m=pos_err, rot_error_rad=rot_err, iterations=max_iter)
