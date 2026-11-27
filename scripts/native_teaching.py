"""Jetson native gravity teaching worker. One owner for all seven motors."""
import json
import math
import queue
import sys
import threading
import time
from pathlib import Path

from check_dm_can import SDK_DIR, DmCanContext, check, dmcan_device_type, query
from check_native_gravity import ArmModel, field, register_float
from check_native_mit_mode import disabled, set_register
from native_feedback_cycle import FeedbackCycle, PERIOD, wait_slot
from test_supported_gravity import torque_frame

MOTORS = tuple(range(1, 8))
# Full-workspace 48V caps: J1 4340 (TMAX 28), J2-J3 4340P (TMAX 28), J4-J7 4310 (TMAX 10, J7 user cap 2 Nm).
CAPS = (10.0, 20.0, 16.0, 5.5, 4.0, 3.5, 2.0)
FEEDBACK_MARGIN = 3.0
GRIPPER_FEEDBACK_CAP = 2.5
TEACH_SPEED_LIMIT_RAD_S = 4.0
POLICY_SPEED_LIMIT_RAD_S = 1.5
POLICY_TARGET_TIMEOUT_S = 1.0
GRIPPER_SPEED_LIMIT_RAD_S = 20.0
ENTRY_SPEED_LIMIT_RAD_S = 0.8
LIMIT_MARGIN_RAD = 0.25
GRIPPER_MARGIN_RAD = 0.35
STEP_LIMIT_RAD = 0.30
GRIPPER_STEP_LIMIT_RAD = 1.50
STARTUP_SHIFT_LIMIT_RAD = 0.35
TEMP_LIMIT_C = 75
TRANSITION_SECONDS = 0.5
HOLD_KP = (6.0, 12.0, 12.0, 4.0, 2.5, 2.5)
HOLD_KD = (1.5, 2.5, 2.5, 1.2, 0.8, 0.8)
TEACH_KP = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
TEACH_KD = (0.6, 1.2, 1.2, 0.5, 0.35, 0.35)
DEFAULT_TAU_SCALE = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0)
IDLE_MAX_MISSED = 50
TEACH_MAX_MISSED = 8
TEACH_WATCHDOG_TICKS = 4000  # 4000 * 50 us = 200 ms motor CAN watchdog.
GRIPPER_TORQUE_NM = 0.3
GRIPPER_CLOSE_LIMIT = 0.1
GRIPPER_OPEN_LIMIT = 0.9
READ_BUDGET = 0.018
OPEN = math.radians(-325)


def gripper_feedforward_torque(
    raw_opening,
    grip,
    active,
    bound,
    torque=GRIPPER_TORQUE_NM,
    close_limit=GRIPPER_CLOSE_LIMIT,
    open_limit=GRIPPER_OPEN_LIMIT,
):
    """Return constant J7 feedforward torque inside (close_limit, open_limit) and zero past limits."""
    if not active:
        return 0.0
    mag = min(torque, bound)
    if grip < close_limit:
        return mag if raw_opening > close_limit else 0.0
    if grip > open_limit:
        return -mag if raw_opening < open_limit else 0.0
    if raw_opening > grip + 0.02 and raw_opening > close_limit:
        return mag
    if raw_opening < grip - 0.02 and raw_opening < open_limit:
        return -mag
    return 0.0


def emit(**message):
    print(json.dumps(message, allow_nan=False), flush=True)


def clamp(value, low, high):
    return max(low, min(high, value))


def mit_command_frame(q_des, v_des, kp, kd, tau, ranges):
    """Encode an 8-byte DaMiao MIT control frame within drive mapping limits."""
    pmax, vmax, tmax = ranges
    fields = [
        (field(clamp(q_des, -pmax, pmax), -pmax, pmax, 16), 16),
        (field(clamp(v_des, -vmax, vmax), -vmax, vmax, 12), 12),
        (field(clamp(kp, 0.0, 500.0), 0.0, 500.0, 12), 12),
        (field(clamp(kd, 0.0, 5.0), 0.0, 5.0, 12), 12),
        (field(clamp(tau, -tmax, tmax), -tmax, tmax, 12), 12),
    ]
    word = 0
    for value, bits in fields:
        word = (word << bits) | value
    return word.to_bytes(8, "big")


def load_tuning(path=None):
    """Load optional per-axis gravity tuning overrides next to the model."""
    tuning = {
        "tau_scale": list(DEFAULT_TAU_SCALE),
        "teach_kd": list(TEACH_KD),
        "speed_limit": TEACH_SPEED_LIMIT_RAD_S,
        "policy_speed_limit": POLICY_SPEED_LIMIT_RAD_S,
        "gripper_speed_limit": GRIPPER_SPEED_LIMIT_RAD_S,
        "limit_margin": LIMIT_MARGIN_RAD,
        "gripper_close_limit": GRIPPER_CLOSE_LIMIT,
        "gripper_open_limit": GRIPPER_OPEN_LIMIT,
        "gripper_torque": GRIPPER_TORQUE_NM,
    }
    if path and Path(path).is_file():
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        for key in ("tau_scale", "teach_kd"):
            if key in data:
                values = data[key]
                if not isinstance(values, list) or len(values) != 6 or any(not math.isfinite(float(x)) for x in values):
                    raise ValueError(f"{key} 必须为 6 个有限数值")
                tuning[key] = [float(x) for x in values]
        if "speed_limit" in data:
            tuning["speed_limit"] = max(0.5, float(data["speed_limit"]))
        if "policy_speed_limit" in data:
            tuning["policy_speed_limit"] = max(0.1, min(tuning["speed_limit"], float(data["policy_speed_limit"])))
        if "gripper_speed_limit" in data:
            tuning["gripper_speed_limit"] = max(0.5, float(data["gripper_speed_limit"]))
        if "limit_margin" in data:
            tuning["limit_margin"] = max(0.02, float(data["limit_margin"]))
        if "gripper_close_limit" in data:
            tuning["gripper_close_limit"] = float(data["gripper_close_limit"])
        if "gripper_open_limit" in data:
            tuning["gripper_open_limit"] = float(data["gripper_open_limit"])
        if "gripper_torque" in data:
            tuning["gripper_torque"] = float(data["gripper_torque"])
        if not (0.0 <= tuning["gripper_close_limit"] < tuning["gripper_open_limit"] <= 1.0):
            raise ValueError("夹爪失能位置需满足 0 <= gripper_close_limit < gripper_open_limit <= 1")
        if not (0.0 <= tuning["gripper_torque"] <= CAPS[-1]):
            raise ValueError(f"gripper_torque 需在 0 到 {CAPS[-1]} N·m 之间")
    return tuning


def diagnose_pose_and_gravity(q, limits, gravity, caps, margin):
    """Return a specific joint error string if pose or gravity violates limits."""
    for i, (val, (lo, hi)) in enumerate(zip(q[:6], limits)):
        low_b, high_b = lo - margin, hi + margin
        if not (math.isfinite(val) and low_b <= val <= high_b):
            return (
                f"J{i + 1} 角度超出工作范围: 当前 {val:+.3f} rad ({math.degrees(val):+.1f}°)，"
                f"允许 [{low_b:+.2f}, {high_b:+.2f}] rad"
            )
    if not (math.isfinite(q[-1]) and OPEN - GRIPPER_MARGIN_RAD <= q[-1] <= GRIPPER_MARGIN_RAD):
        return (
            f"J7(夹爪) 角度超出范围: 当前 {q[-1]:+.3f} rad ({math.degrees(q[-1]):+.1f}°)，"
            f"允许 [{OPEN - GRIPPER_MARGIN_RAD:+.2f}, {GRIPPER_MARGIN_RAD:+.2f}] rad"
        )
    for i, (g_val, cap) in enumerate(zip(gravity, caps[:6])):
        if not math.isfinite(g_val) or abs(g_val) > cap:
            return f"J{i + 1} 重力补偿需求超出安全上限: 需要 {g_val:+.2f} N·m，上限 ±{cap:.2f} N·m"
    return None


def _drain_replies(replies):
    while not replies.empty():
        try:
            replies.get_nowait()
        except queue.Empty:
            break


def _decode_frames(frames, mapping, check_temp=False):
    q, v, actual = [], [], []
    for m in MOTORS:
        _, raw, _ = frames[m]
        pmax, vmax, tmax = mapping[m - 1]
        q.append(pmax * (2 * int.from_bytes(raw[1:3], "big") / 65535 - 1))
        v.append(vmax * (2 * ((raw[3] << 4) | (raw[4] >> 4)) / 4095 - 1))
        actual.append(tmax * (2 * (((raw[4] & 15) << 8) | raw[5]) / 4095 - 1))
        if check_temp and max(raw[6:8]) >= TEMP_LIMIT_C:
            raise RuntimeError(
                f"J{m} 温度过高触发保护: MOS={raw[6]}°C, 线圈={raw[7]}°C (上限 {TEMP_LIMIT_C}°C)"
            )
    return q, v, actual


def _joint_label(index):
    return "J7(夹爪)" if index == 6 else f"J{index + 1}"


def _parse_policy_target(req_target, limits):
    if not isinstance(req_target, (list, tuple)) or len(req_target) != 7:
        raise ValueError("策略目标需要 7 个数值")
    vals = [float(x) for x in req_target]
    if any(not math.isfinite(x) for x in vals) or not 0.0 <= vals[6] <= 1.0:
        raise ValueError("策略目标包含无效数值或夹爪越界")
    for idx, (lo, hi) in enumerate(limits):
        if not lo <= vals[idx] <= hi:
            raise ValueError(f"J{idx + 1} 策略目标超出范围")
    return vals


def run(dev, replies, model, limits, tuning=None):
    tuning = tuning or load_tuning()
    tau_scale = tuning["tau_scale"]
    teach_kd = tuning["teach_kd"]
    speed_limit = tuning["speed_limit"]
    policy_speed_limit = tuning.get("policy_speed_limit", POLICY_SPEED_LIMIT_RAD_S)
    gripper_speed_limit = tuning.get("gripper_speed_limit", GRIPPER_SPEED_LIMIT_RAD_S)
    margin = tuning["limit_margin"]
    close_limit = float(tuning.get("gripper_close_limit", GRIPPER_CLOSE_LIMIT))
    open_limit = float(tuning.get("gripper_open_limit", GRIPPER_OPEN_LIMIT))
    gripper_torque = float(tuning.get("gripper_torque", GRIPPER_TORQUE_NM))

    inbox = queue.Queue()

    def commands():
        try:
            for line in sys.stdin:
                inbox.put(json.loads(line))
        finally:
            inbox.put({"action": "shutdown"})

    threading.Thread(target=commands, daemon=True).start()
    saved, armed = {}, []
    mapping = []
    for m in MOTORS:
        disabled(dev, replies, m)
        ranges = [register_float(dev, replies, m, r) for r in (21, 22, 23)]
        if not all(math.isfinite(x) and x > 0 for x in ranges) or ranges[2] < CAPS[m - 1]:
            raise ValueError(f"J{m} 电机量程参数无效或小于安全上限: mapping={ranges}, cap={CAPS[m - 1]}")
        mapping.append(ranges)
    if mapping[-1][0] < abs(OPEN):
        raise ValueError(f"J7(夹爪) 行程 {abs(OPEN):.2f} rad 超出位置量程 ±{mapping[-1][0]:.2f} rad")

    def disarm():
        errors = []
        for m in reversed(armed):
            try:
                dev.send_can(0, m, b"\xff" * 7 + b"\xfd")
            except Exception as exc:
                errors.append(f"J{m} 发送失能帧失败: {exc}")
        if armed:
            time.sleep(0.04)
            _drain_replies(replies)
        for m, (mode, timeout) in saved.items():
            try:
                _, raw = query(dev, replies, m, True)
                if raw[0] >> 4 == 13:
                    dev.send_can(0, m, b"\xff" * 7 + b"\xfb")
                    dev.send_can(0, m, b"\xff" * 7 + b"\xfd")
                    time.sleep(0.02)
                elif raw[0] >> 4 != 0:
                    dev.send_can(0, m, b"\xff" * 7 + b"\xfd")
                    time.sleep(0.02)
                _drain_replies(replies)
                disabled(dev, replies, m)
                set_register(dev, replies, m, 10, mode)
                set_register(dev, replies, m, 9, timeout)
                disabled(dev, replies, m)
            except Exception as exc:
                errors.append(f"J{m}: {exc}")
        armed.clear()
        saved.clear()
        if errors:
            raise RuntimeError("请核实失能状态 " + str(errors))

    sample = None
    cycle = FeedbackCycle(MOTORS, max_missed=IDLE_MAX_MISSED)
    slot = time.monotonic()
    heartbeat = slot
    started = slot
    last_policy_target_at = slot
    run_mode = "idle"
    grip = 0.0
    grip_active = False
    start_q = None
    command_target = None
    policy_target = None
    previous = None
    q = v = actual = gravity = None
    pose_error = None
    root_error = None

    def arm_all_motors():
        nonlocal q, v, actual, gravity, started, heartbeat, slot, grip, grip_active, start_q, previous, command_target, policy_target
        if pose_error:
            raise RuntimeError(pose_error)
        fast = [(i + 1, val) for i, val in enumerate(v) if abs(val) > ENTRY_SPEED_LIMIT_RAD_S]
        if fast:
            details = "、".join(f"J{m} 速度 {val:+.2f} rad/s" for m, val in fast)
            raise RuntimeError(f"请先托稳机械臂再使能：{details} (上限 ±{ENTRY_SPEED_LIMIT_RAD_S:.2f} rad/s)")
        for m in MOTORS:
            saved[m] = tuple(query(dev, replies, m, False, r) for r in (10, 9))
            set_register(dev, replies, m, 9, TEACH_WATCHDOG_TICKS)
            set_register(dev, replies, m, 10, 1)
        _drain_replies(replies)
        fresh = None
        fresh_reader = FeedbackCycle(MOTORS, max_missed=None)
        fresh_reader.max_hold_cycles = 0
        for _ in range(3):
            fresh = fresh_reader.read(dev, replies, time.monotonic(), 0, budget=READ_BUDGET)
            if fresh is not None:
                break
        if fresh is None:
            raise RuntimeError("使能前连续 3 次读取未收齐七轴反馈")
        fresh_q, fresh_v, fresh_actual = _decode_frames(fresh, mapping, check_temp=True)
        for m_idx in range(len(MOTORS)):
            if abs(fresh_q[m_idx] - q[m_idx]) > 0.08:
                raise RuntimeError(f"J{m_idx + 1} 使能前位置变化过大 ({fresh_q[m_idx] - q[m_idx]:+.3f} rad)")
            if abs(fresh_v[m_idx]) > ENTRY_SPEED_LIMIT_RAD_S:
                raise RuntimeError(f"J{m_idx + 1} 使能前速度过高 ({fresh_v[m_idx]:+.2f} rad/s)")
        fresh_g = [float(g) * s for g, s in zip(model.gravity(fresh_q[:6]), tau_scale)]
        for m in MOTORS:
            armed.append(m)
            dev.send_can(0, m, b"\xff" * 7 + b"\xfc")
            if m <= 6:
                tau_init = clamp(fresh_g[m - 1], -CAPS[m - 1], CAPS[m - 1])
                dev.send_can(0, m, mit_command_frame(fresh_q[m - 1], 0.0, HOLD_KP[m - 1], HOLD_KD[m - 1], tau_init, mapping[m - 1]))
            else:
                dev.send_can(0, m, torque_frame(0, mapping[m - 1][2]))
        _drain_replies(replies)
        q, v, actual, gravity = fresh_q, fresh_v, fresh_actual, fresh_g
        started = heartbeat = slot = time.monotonic()
        fresh_opening = max(0.0, min(1.0, fresh_q[-1] / OPEN))
        grip, grip_active, start_q, previous = fresh_opening, False, fresh_q[:6], fresh_q
        command_target, policy_target = list(fresh_q[:6]), list(fresh_q[:6])

    try:
        while True:
            wait_slot(slot)
            if armed and time.monotonic() - heartbeat > 3:
                raise RuntimeError("浏览器心跳超时 (>3.0 s)，已退出使能并失能")
            if armed:
                # Build MIT commands from the latest verified state; each MIT frame triggers
                # its motor's Master ID reply, halving bus traffic vs separate 0x7ff polling.
                cmd_map = {}
                if run_mode in ("policy", "policy_hold"):
                    if run_mode == "policy" and time.monotonic() - last_policy_target_at > POLICY_TARGET_TIMEOUT_S:
                        run_mode = "policy_hold"
                        policy_target = list(command_target)
                    if run_mode == "policy" and policy_target is not None:
                        max_step = policy_speed_limit * PERIOD
                        next_cmd = []
                        for idx in range(6):
                            lo, hi = limits[idx]
                            clamped_goal = clamp(policy_target[idx], lo, hi)
                            next_cmd.append(command_target[idx] + clamp(clamped_goal - command_target[idx], -max_step, max_step))
                        command_target = next_cmd
                    for idx in range(6):
                        tau_ff = clamp(gravity[idx], -CAPS[idx], CAPS[idx])
                        demand = HOLD_KP[idx] * abs(command_target[idx] - q[idx]) + HOLD_KD[idx] * abs(v[idx])
                        factor = min(1.0, max(0.0, CAPS[idx] - abs(tau_ff)) / max(demand, 1e-12))
                        cmd_map[idx + 1] = mit_command_frame(
                            command_target[idx], 0.0, HOLD_KP[idx] * factor, HOLD_KD[idx] * factor, tau_ff, mapping[idx]
                        )
                else:
                    elapsed = slot - started
                    ratio = min(1.0, max(0.0, elapsed / TRANSITION_SECONDS))
                    blend = ratio * ratio * (3.0 - 2.0 * ratio)
                    for idx in range(6):
                        q_des = start_q[idx] + blend * (q[idx] - start_q[idx])
                        kp = HOLD_KP[idx] + blend * (TEACH_KP[idx] - HOLD_KP[idx])
                        kd = HOLD_KD[idx] + blend * (teach_kd[idx] - HOLD_KD[idx])
                        tau_ff = clamp(gravity[idx], -CAPS[idx], CAPS[idx])
                        cmd_map[idx + 1] = mit_command_frame(q_des, 0.0, kp, kd, tau_ff, mapping[idx])
                bound = 2.0 - 2 * mapping[-1][2] / 4095
                grip_tau = gripper_feedforward_torque(
                    q[-1] / OPEN,
                    grip,
                    grip_active,
                    bound,
                    torque=gripper_torque,
                    close_limit=close_limit,
                    open_limit=open_limit,
                )
                cmd_map[7] = torque_frame(grip_tau, mapping[-1][2])
                frames = cycle.read(
                    dev, replies, slot, 1,
                    max_missed=TEACH_MAX_MISSED, budget=READ_BUDGET, commands=cmd_map,
                )
            else:
                frames = cycle.read(
                    dev, replies, slot, 0,
                    max_missed=IDLE_MAX_MISSED, budget=READ_BUDGET,
                )

            if frames is None:
                now = time.monotonic()
                slot = now if slot + PERIOD <= now else slot + PERIOD
                continue

            q, v, actual = _decode_frames(frames, mapping, check_temp=bool(armed))
            opening = max(0.0, min(1.0, q[-1] / OPEN))
            positions = q[:6] + [opening]
            gravity = [float(g) * s for g, s in zip(model.gravity(q[:6]), tau_scale)]
            pose_error = diagnose_pose_and_gravity(q, limits, gravity, CAPS, margin)
            if armed:
                elapsed = time.monotonic() - started
                if pose_error:
                    raise RuntimeError(pose_error)
                for idx in range(len(MOTORS)):
                    label = _joint_label(idx)
                    axis_speed_limit = gripper_speed_limit if idx == 6 else speed_limit
                    if abs(v[idx]) > axis_speed_limit:
                        raise RuntimeError(
                            f"{label} 速度超限触发保护: 当前 {v[idx]:+.2f} rad/s，上限 ±{axis_speed_limit:.1f} rad/s"
                        )
                    fb_cap = GRIPPER_FEEDBACK_CAP if idx == 6 else min(mapping[idx][2], CAPS[idx] + FEEDBACK_MARGIN)
                    if abs(actual[idx]) > fb_cap:
                        raise RuntimeError(
                            f"{label} 反馈力矩超限触发保护: 当前 {actual[idx]:+.2f} N·m，上限 ±{fb_cap:.2f} N·m"
                        )
                for idx in range(len(MOTORS)):
                    label = _joint_label(idx)
                    step_delta = q[idx] - previous[idx]
                    step_cap = GRIPPER_STEP_LIMIT_RAD if idx == 6 else STEP_LIMIT_RAD
                    if abs(step_delta) > step_cap:
                        raise RuntimeError(
                            f"{label} 单周期位置跳变保护: 变化 {step_delta:+.3f} rad ({math.degrees(step_delta):+.1f}°)，"
                            f"上限 ±{step_cap:.2f} rad"
                        )
                    if run_mode == "teaching" and idx < 6 and elapsed < TRANSITION_SECONDS:
                        shift = q[idx] - start_q[idx]
                        if abs(shift) > STARTUP_SHIFT_LIMIT_RAD:
                            raise RuntimeError(
                                f"{label} 启动过渡位移过大保护: 偏移 {shift:+.3f} rad ({math.degrees(shift):+.1f}°)，"
                                f"上限 ±{STARTUP_SHIFT_LIMIT_RAD:.2f} rad"
                            )

            previous = q
            assembled_at = max(f[2] for f in frames.values())
            active_state = run_mode if armed else "idle"
            if active_state == "policy_hold":
                active_state = "hold"
            active_action = (
                list(command_target) + [grip]
                if armed and run_mode in ("policy", "policy_hold") and command_target is not None
                else positions[:6] + [grip if armed else opening]
            )
            sample = dict(
                connected=True, powered=bool(armed), state=active_state,
                native=True, joints=positions, action=active_action,
                gripper_target=grip if armed else opening, feedback_valid=True, error=None,
                sample_timestamp=assembled_at, control_hz=50,
                feedback_timestamp=min(f[0] for f in frames.values()), feedback_timestamp_clock="dm_adapter_ticks",
            )
            emit(snapshot=sample)
            now = time.monotonic()
            slot = now if slot + PERIOD <= now else slot + PERIOD
            while not inbox.empty():
                msg = inbox.get_nowait()
                action = msg["action"]
                if action in ("shutdown", "disconnect", "hold"):
                    disarm()
                    run_mode = "idle"
                    command_target = policy_target = None
                    sample.update(powered=False, state="idle" if action == "hold" else "disconnected", connected=action == "hold")
                    emit(id=msg.get("id"), ok=True, snapshot=sample)
                    if action != "hold":
                        return
                    slot = time.monotonic()
                elif action == "teach" and (not armed or run_mode in ("policy", "policy_hold")):
                    was_armed = bool(armed)
                    try:
                        if not armed:
                            arm_all_motors()
                        else:
                            start_q = list(command_target or q[:6])
                            started = time.monotonic()
                        run_mode = "teaching"
                        emit(id=msg["id"], ok=True)
                    except Exception as exc:
                        if not was_armed and armed:
                            raise
                        emit(id=msg["id"], ok=False, error=f"无法进入手拖示教：{exc}")
                elif action == "policy_start" and (not armed or run_mode == "policy_hold"):
                    was_armed = bool(armed)
                    try:
                        if not armed:
                            arm_all_motors()
                        else:
                            command_target = list(command_target or q[:6])
                            policy_target = list(command_target)
                        req_target = msg.get("target")
                        if req_target is not None:
                            vals = _parse_policy_target(req_target, limits)
                            policy_target = vals[:6]
                            grip, grip_active = vals[6], True
                        last_policy_target_at = time.monotonic()
                        run_mode = "policy"
                        emit(id=msg["id"], ok=True)
                    except Exception as exc:
                        if not was_armed and armed:
                            raise
                        emit(id=msg["id"], ok=False, error=f"无法启动自主策略：{exc}" if not was_armed else str(exc))
                elif action == "policy_target" and armed and run_mode == "policy":
                    try:
                        vals = _parse_policy_target(msg.get("target"), limits)
                        policy_target = vals[:6]
                        grip, grip_active = vals[6], True
                        last_policy_target_at = time.monotonic()
                        emit(id=msg["id"], ok=True)
                    except Exception as exc:
                        emit(id=msg["id"], ok=False, error=str(exc))
                elif action == "policy_hold" and armed and run_mode in ("policy", "policy_hold"):
                    policy_target = list(command_target or q[:6])
                    run_mode = "policy_hold"
                    emit(id=msg["id"], ok=True)
                elif action in ("connect", "heartbeat"):
                    heartbeat = time.monotonic()
                    emit(id=msg["id"], ok=True, snapshot=sample)
                elif action == "gripper" and armed and 0 <= msg["value"] <= 1:
                    grip, grip_active = float(msg["value"]), True
                    emit(id=msg["id"], ok=True)
                elif action == "gripper_config":
                    try:
                        next_close = float(msg["close_limit"])
                        next_open = float(msg["open_limit"])
                        next_torque = float(msg["torque"])
                        if (
                            not all(math.isfinite(x) for x in (next_close, next_open, next_torque))
                            or not (0.0 <= next_close < next_open <= 1.0)
                            or not (0.0 <= next_torque <= CAPS[-1])
                        ):
                            raise ValueError("参数超出安全范围")
                    except (KeyError, TypeError, ValueError) as exc:
                        emit(id=msg.get("id"), ok=False, error=f"夹爪参数无效: {exc}")
                    else:
                        close_limit, open_limit, gripper_torque = next_close, next_open, next_torque
                        emit(id=msg["id"], ok=True)
                else:
                    emit(id=msg.get("id"), ok=False, error="当前状态不支持此操作")
    except Exception as exc:
        root_error = exc
        raise
    finally:
        if armed or saved:
            try:
                disarm()
            except Exception as disarm_exc:
                if root_error is not None:
                    raise RuntimeError(f"{root_error}；此外{disarm_exc}") from root_error
                raise


if __name__ == "__main__":
    import signal
    from xml.etree import ElementTree

    if hasattr(signal, "SIGTERM"):
        def _exit_on_sigterm(_signum, _frame):
            raise SystemExit(0)
        signal.signal(signal.SIGTERM, _exit_on_sigterm)

    path = Path(sys.argv[1])
    tuning_path = Path(sys.argv[2]) if len(sys.argv) > 2 else Path.home() / "rebot_console_data/native-teaching.json"
    tuning = load_tuning(tuning_path)
    model = ArmModel(path)
    tree = ElementTree.parse(path)
    limits = []
    for m in MOTORS[:6]:
        limit = tree.find(f"./joint[@name='joint{m}']/limit")
        limits.append((float(limit.get("lower")), float(limit.get("upper"))))
    try:
        with DmCanContext(str(SDK_DIR / "libdmcan.so")) as ctx:
            if ctx.find_devices(dmcan_device_type.USB2CANFD_S) != 1:
                raise RuntimeError("需要一台达妙 USB2CANFD-S")
            dev = ctx.get_device(0)
            dev.set_uart_auto_open(False)
            dev.open()
            try:
                check(dev, lambda device, replies: run(device, replies, model, limits, tuning), one_shot_tx=False)
            finally:
                dev.close()
    except Exception as exc:
        emit(snapshot=dict(connected=False, powered=False, state="fault", feedback_valid=False, error=str(exc)))
        raise
