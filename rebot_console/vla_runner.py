"""Safe receding-horizon VLA rollout runner with delta clamping and fail-safe hold."""
from __future__ import annotations

import math
import threading
import time

from .control import ControlError, JOINT_LIMITS, finite_vector
from .vla_client import DEFAULT_VLA_CONFIG, PolicyClient, validate_vla_config


def clamp(value, low, high):
    return max(low, min(high, value))


def clamp_and_validate_action(
    raw_action,
    prev_target,
    config,
    joint_limits=JOINT_LIMITS,
    check_initial_jump=False,
):
    """Enforce finite bounds, joint limits, initial jump check, and per-step delta clamping.

    J7 gripper stays normalized in [0, 1] (0=0 deg closed, 1=-325 deg open) and is
    routed through the motor worker's <= 2.0 N*m torque-capped gripper path.
    """
    action = finite_vector(raw_action, 7)
    prev = finite_vector(prev_target, 7)
    max_delta = float(config["max_step_delta"])
    max_grip_delta = float(config["max_gripper_step"])
    abort_excess = float(config["limit_violation_abort_rad"])
    max_initial = float(config["max_initial_jump"])

    bounded = []
    clamped = False
    for idx, (val, (lo, hi)) in enumerate(zip(action[:6], joint_limits)):
        if val < lo - abort_excess or val > hi + abort_excess:
            raise ControlError(
                f"J{idx + 1} 策略目标严重越界 ({val:+.3f} rad，允许 [{lo:.2f}, {hi:.2f}])，已安全保持"
            )
        clipped = clamp(val, lo, hi)
        if clipped != val:
            clamped = True
        bounded.append(clipped)

    grip_goal = clamp(action[6], 0.0, 1.0)
    if grip_goal != action[6]:
        clamped = True

    if check_initial_jump:
        peak_jump = max(abs(g - p) for g, p in zip(bounded, prev[:6]))
        if peak_jump > max_initial:
            raise ControlError(
                f"策略首帧目标跳变过大 ({peak_jump:.3f} rad > {max_initial:.3f} rad)，已拒绝执行并保持"
            )

    safe = []
    for goal, old in zip(bounded, prev[:6]):
        diff = goal - old
        step = clamp(diff, -max_delta, max_delta)
        if step != diff:
            clamped = True
        safe.append(old + step)

    grip_diff = grip_goal - prev[6]
    grip_step = clamp(grip_diff, -max_grip_delta, max_grip_delta)
    if grip_step != grip_diff:
        clamped = True
    safe.append(clamp(prev[6] + grip_step, 0.0, 1.0))
    return safe, clamped


class VLARunner:
    """Manages closed-loop VLA policy rollout on top of ConsoleApp control & camera hubs."""

    def __init__(self, client=None, clock=time.monotonic):
        self.client = client or PolicyClient()
        self.clock = clock
        self.lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread = None
        self._control = None
        self._cameras = None
        self._config = dict(DEFAULT_VLA_CONFIG)
        self._prefetch_future = None
        self._prefetch_lock = threading.Lock()
        self._state = {
            "running": False,
            "phase": "idle",
            "step": 0,
            "chunk_index": 0,
            "chunk_size": 0,
            "chunks_fetched": 0,
            "last_inference_ms": None,
            "clamped_steps": 0,
            "consecutive_failures": 0,
            "camera_drops": 0,
            "last_action": None,
            "warning": None,
            "error": None,
            "task": DEFAULT_VLA_CONFIG["task"],
            "model_name": DEFAULT_VLA_CONFIG["model_name"],
            "server_url": DEFAULT_VLA_CONFIG["server_url"],
        }

    def status(self):
        with self.lock:
            return dict(self._state)

    def _read_robot_state(self, control):
        snap = control.snapshot()
        if not snap.get("connected"):
            raise ControlError("机械臂未连接，已终止 VLA 执行")
        if snap.get("state") == "fault" or snap.get("error"):
            raise ControlError(snap.get("error") or "控制器故障，已终止 VLA 执行")
        if not snap.get("feedback_valid"):
            raise ControlError("关节反馈无效，已切换保持")
        return snap, finite_vector(snap.get("joints"), 7)

    def _read_cameras(self, cameras, joints, grace_s):
        """Return (front_bytes, wrist_bytes, warning_text_or_none, ready_bool)."""
        results = {}
        stale_names = []
        missing_names = []
        for name in ("front", "wrist"):
            if hasattr(cameras, "frame_with_age"):
                info = cameras.frame_with_age(name, joints)
                if info is None:
                    missing_names.append(name)
                else:
                    payload, _stamp, _mime, age = info
                    if age > grace_s:
                        missing_names.append(name)
                    else:
                        if age > 0.5:
                            stale_names.append(name)
                        results[name] = payload
            else:
                frame = cameras.frame(name, joints)
                if frame is None:
                    missing_names.append(name)
                else:
                    results[name] = frame[0]
        if missing_names:
            return None, None, f"相机 {', '.join(missing_names)} 暂时无新画面，等待恢复", False
        warning = f"相机 {', '.join(stale_names)} 短暂丢帧，已容错继续" if stale_names else None
        return results["front"], results["wrist"], warning, True

    def _capture_observation(self, control, cameras):
        snap, joints = self._read_robot_state(control)
        cam_status = cameras.status()
        for name in ("front", "wrist"):
            if not cam_status.get(name, {}).get("connected"):
                raise ControlError(f"{name} 相机未连接，已切换保持")
        front = cameras.frame("front", joints)
        wrist = cameras.frame("wrist", joints)
        if front is None or wrist is None:
            raise ControlError("相机图像已过期，已切换保持")
        return snap, joints, front[0], wrist[0]

    def _safe_hold(self, control, reason=None, phase="holding"):
        try:
            snap = control.snapshot()
            if snap.get("connected") and snap.get("state") != "fault":
                control.policy_hold()
        except Exception as exc:
            reason = f"{reason}；保持指令失败: {exc}" if reason else f"保持指令失败: {exc}"
            phase = "error"
        with self.lock:
            self._state["running"] = False
            self._state["phase"] = phase
            if reason:
                self._state["error"] = reason

    def start(self, config, control, cameras):
        cfg = validate_vla_config(config)
        with self.lock:
            if self._state["running"]:
                raise ControlError("VLA 策略已在运行中")
            snap = control.snapshot()
            if not snap.get("connected"):
                raise ControlError("请先连接机械臂设备")
            if snap.get("state") in ("teaching", "replaying", "policy"):
                raise ControlError("当前机械臂处于示教、回放或策略执行状态，请先停止并保持")
            if snap.get("state") == "fault" or not snap.get("feedback_valid"):
                raise ControlError(snap.get("error") or "请先确认关节反馈正常")
            cam_status = cameras.status()
            for name in ("front", "wrist"):
                if not cam_status.get(name, {}).get("connected"):
                    raise ControlError(f"VLA 执行需要前视与腕部两路相机（缺少 {name}）")
            joints = finite_vector(snap.get("joints"), 7)
            front = cameras.frame("front", joints)
            wrist = cameras.frame("wrist", joints)
            if front is None or wrist is None:
                raise ControlError("未能读取有效双路相机图像")

            self._config = cfg
            self._control = control
            self._cameras = cameras
            self._stop_event.clear()
            self._state.update(
                running=True,
                phase="homing" if cfg["go_home_first"] else "connecting",
                step=0,
                chunk_index=0,
                chunk_size=0,
                chunks_fetched=0,
                last_inference_ms=None,
                clamped_steps=0,
                consecutive_failures=0,
                camera_drops=0,
                last_action=list(joints),
                warning=None,
                error=None,
                task=cfg["task"],
                model_name=cfg["model_name"],
                server_url=cfg["server_url"],
            )

        try:
            control.policy_start(joints)
            if cfg["go_home_first"]:
                self._move_to_home(cfg, control)
                _, joints, front_b, wrist_b = self._capture_observation(control, cameras)
            else:
                front_b, wrist_b = front[0], wrist[0]

            initial_result = self.client.predict(cfg, joints, front_b, wrist_b, reset=True)
            first_safe, _ = clamp_and_validate_action(
                initial_result["actions"][0],
                joints,
                cfg,
                check_initial_jump=True,
            )
            del first_safe
        except Exception as exc:
            self._safe_hold(control, str(exc), phase="error")
            raise ControlError(str(exc)) from exc

        now = self.clock()
        with self.lock:
            self._state["chunks_fetched"] = 1
            self._state["chunk_size"] = len(initial_result["actions"])
            self._state["last_inference_ms"] = round(initial_result["inference_s"] * 1000.0, 1)
            self._state["phase"] = "running"

        thread = threading.Thread(
            target=self._run_loop,
            args=(cfg, control, cameras, initial_result["actions"], joints, now),
            daemon=True,
            name="rebot-vla-runner",
        )
        with self.lock:
            self._thread = thread
        thread.start()
        return self.status()

    def _move_to_home(self, cfg, control):
        home = list(cfg["home_pose"])
        period = 1.0 / cfg["control_hz"]
        snap = control.snapshot()
        current = finite_vector(snap.get("joints"), 7)
        deadline = self.clock()
        while not self._stop_event.is_set():
            snap = control.snapshot()
            if not snap.get("connected") or snap.get("state") != "policy" or not snap.get("feedback_valid"):
                raise ControlError(snap.get("error") or "归位期间控制器断开或反馈无效")
            step_pose, _ = clamp_and_validate_action(home, current, cfg, check_initial_jump=False)
            control.policy_target(step_pose)
            current = step_pose
            with self.lock:
                self._state["last_action"] = list(current)
            if all(abs(a - b) <= 1e-4 for a, b in zip(current, home)):
                return
            deadline += period
            delay = deadline - self.clock()
            if delay > 0:
                self._stop_event.wait(delay)
            else:
                deadline = self.clock()

    def _start_prefetch(self, cfg, state_vec, front_bytes, wrist_bytes, obs_step):
        with self._prefetch_lock:
            if self._prefetch_future is not None and not self._prefetch_future["done"]:
                return False
            slot = {"done": False, "result": None, "error": None, "finished_at": None, "obs_step": obs_step}
            self._prefetch_future = slot

        def _worker():
            try:
                res = self.client.predict(cfg, state_vec, front_bytes, wrist_bytes, reset=False)
                slot["result"] = res
            except Exception as exc:
                slot["error"] = str(exc)
            finally:
                slot["finished_at"] = self.clock()
                slot["done"] = True

        threading.Thread(target=_worker, daemon=True, name="rebot-vla-prefetch").start()
        return True

    def _consume_prefetch(self):
        with self._prefetch_lock:
            slot = self._prefetch_future
            if slot is None or not slot["done"]:
                return None
            self._prefetch_future = None
            return slot

    def _prefetch_in_flight(self):
        with self._prefetch_lock:
            return self._prefetch_future is not None and not self._prefetch_future["done"]

    def _run_loop(self, cfg, control, cameras, initial_chunk, initial_target, initial_chunk_time):
        period = 1.0 / cfg["control_hz"]
        chunk = list(initial_chunk)
        chunk_cursor = 0
        last_chunk_at = initial_chunk_time
        last_camera_ok_at = initial_chunk_time
        prev_target = list(initial_target)
        replan_interval = int(cfg["replan_interval"])
        prefetch_lead = int(cfg["prefetch_lead"])
        stale_timeout = float(cfg["stale_timeout_s"])
        camera_grace = float(cfg["camera_stale_grace_s"])
        camera_lost_hold = float(cfg["camera_lost_hold_s"])
        max_failures = int(cfg["max_consecutive_failures"])
        max_steps = int(cfg["max_steps"])
        step = 0
        consecutive_failures = 0
        chunk_prefetch_sent = False
        deadline = self.clock()

        try:
            while not self._stop_event.is_set():
                if step >= max_steps:
                    self._safe_hold(control, f"已达到单次最大执行步数 ({max_steps})，已保持当前位置", phase="completed")
                    return

                snap, joints = self._read_robot_state(control)
                if snap.get("state") != "policy":
                    with self.lock:
                        self._state["running"] = False
                        self._state["phase"] = "holding" if snap.get("state") == "hold" else "idle"
                    return

                prefetched = self._consume_prefetch()
                if prefetched is not None:
                    if prefetched["error"]:
                        consecutive_failures += 1
                        chunk_prefetch_sent = False
                        with self.lock:
                            self._state["consecutive_failures"] = consecutive_failures
                        if consecutive_failures >= max_failures:
                            self._safe_hold(
                                control,
                                f"连续 {consecutive_failures} 次推理失败（{prefetched['error']}），已切换安全保持",
                                phase="error",
                            )
                            return
                    elif prefetched["result"]:
                        chunk = prefetched["result"]["actions"]
                        elapsed_steps = max(0, step - int(prefetched.get("obs_step", step)))
                        chunk_cursor = min(len(chunk) - 1, elapsed_steps)
                        chunk_prefetch_sent = False
                        last_chunk_at = prefetched["finished_at"] or self.clock()
                        consecutive_failures = 0
                        with self.lock:
                            self._state["chunks_fetched"] += 1
                            self._state["chunk_size"] = len(chunk)
                            self._state["consecutive_failures"] = 0
                            self._state["last_inference_ms"] = round(
                                prefetched["result"]["inference_s"] * 1000.0, 1
                            )

                now = self.clock()
                front_b, wrist_b, cam_warning, cams_ok = self._read_cameras(cameras, joints, camera_grace)
                if cams_ok:
                    last_camera_ok_at = now
                    with self.lock:
                        self._state["warning"] = cam_warning
                else:
                    if now - last_camera_ok_at > camera_lost_hold:
                        self._safe_hold(
                            control,
                            f"相机持续丢失画面 (>{camera_lost_hold:.1f} s)，已切换安全保持",
                            phase="error",
                        )
                        return
                    with self.lock:
                        self._state["camera_drops"] += 1
                        self._state["warning"] = cam_warning

                if cams_ok and not chunk_prefetch_sent and chunk_cursor >= max(0, replan_interval - prefetch_lead):
                    if self._start_prefetch(cfg, joints, front_b, wrist_b, step):
                        chunk_prefetch_sent = True

                # Only enforce stale_timeout when we are not actively waiting for a brief camera recovery
                # with remaining safe buffered steps.
                if cams_ok and now - last_chunk_at > stale_timeout and chunk_cursor >= len(chunk):
                    self._safe_hold(
                        control,
                        f"策略动作超时未更新 (>{stale_timeout:.1f} s)，已切换安全保持",
                        phase="error",
                    )
                    return

                if chunk_cursor >= len(chunk):
                    if self._prefetch_in_flight() or not cams_ok:
                        # Pause smoothly in place (keeping motors powered at prev_target) during transient hiccup.
                        control.policy_target(prev_target)
                        with self.lock:
                            if not cams_ok:
                                self._state["warning"] = "相机短暂丢帧，已原地保持并等待恢复"
                        deadline += period
                        delay = deadline - self.clock()
                        if delay > 0:
                            self._stop_event.wait(delay)
                        elif delay < -0.1:
                            deadline = self.clock()
                        continue
                    self._safe_hold(
                        control,
                        "动作块已耗尽且未收到新推理结果，已切换安全保持",
                        phase="error",
                    )
                    return

                raw_action = chunk[chunk_cursor]
                safe_action, was_clamped = clamp_and_validate_action(
                    raw_action,
                    prev_target,
                    cfg,
                    check_initial_jump=(step == 0),
                )
                control.policy_target(safe_action)
                prev_target = safe_action
                chunk_cursor += 1
                step += 1

                with self.lock:
                    self._state["step"] = step
                    self._state["chunk_index"] = chunk_cursor
                    self._state["last_action"] = list(safe_action)
                    if was_clamped:
                        self._state["clamped_steps"] += 1

                deadline += period
                delay = deadline - self.clock()
                if delay > 0:
                    self._stop_event.wait(delay)
                elif delay < -0.1:
                    deadline = self.clock()
        except Exception as exc:
            self._safe_hold(control, str(exc), phase="error")

    def stop(self, emergency=False):
        self._stop_event.set()
        with self.lock:
            thread = self._thread
            control = self._control
        if thread and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        if control is not None:
            try:
                snap = control.snapshot()
                if snap.get("connected"):
                    if emergency:
                        control.hold()
                    elif snap.get("state") == "policy":
                        control.policy_hold()
            except Exception as exc:
                with self.lock:
                    self._state["error"] = f"停止策略时发生异常: {exc}"
        with self.lock:
            self._state["running"] = False
            if self._state["phase"] == "running":
                self._state["phase"] = "holding"
            self._thread = None
            with self._prefetch_lock:
                self._prefetch_future = None
            return dict(self._state)
