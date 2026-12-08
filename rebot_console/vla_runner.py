"""Safe receding-horizon VLA rollout runner with delta clamping and fail-safe hold."""
from __future__ import annotations

import inspect
import math
import threading
import time

from .control import ControlError, JOINT_LIMITS, finite_vector, validate_pose
from .rollout_recording import RolloutRecording
from .vla_client import DEFAULT_VLA_CONFIG, PolicyClient, validate_vla_config


def clamp(value, low, high):
    return max(low, min(high, value))


def request_timing(result):
    seconds = result.get("inference_s")
    return {"last_inference_ms": round(seconds * 1000, 1) if seconds is not None else None,
            "last_roundtrip_ms": result.get("roundtrip_ms")}


def blend_chunk_transition(new_chunk, new_cursor, old_tail, blend_steps, fallback_target=None):
    """Cosine-blend the start of a newly arrived chunk with the remaining tail of the active chunk."""
    blended = [list(row) for row in new_chunk]
    if blend_steps <= 0 or new_cursor >= len(blended):
        return blended
    tail = [list(row) for row in (old_tail or ())]
    if not tail:
        if fallback_target is None:
            return blended
        tail = [list(fallback_target)]
    n_blend = min(int(blend_steps), len(blended) - new_cursor)
    while len(tail) < n_blend:
        tail.append(list(tail[-1]))
    for idx in range(n_blend):
        alpha = 0.5 * (1.0 - math.cos(math.pi * (idx + 1) / (n_blend + 1)))
        old_row = tail[idx]
        new_row = blended[new_cursor + idx]
        blended[new_cursor + idx] = [
            (1.0 - alpha) * old_row[j] + alpha * new_row[j] for j in range(6)
        ] + [new_row[6] if alpha >= 0.5 else old_row[6]]
    return blended


def clamp_and_validate_action(
    raw_action,
    prev_target,
    config,
    joint_limits=JOINT_LIMITS,
    check_initial_jump=False,
    current_joints=None,
):
    """Enforce finite bounds, joint limits, initial jump check, and per-step delta clamping.

    J7 gripper stays normalized in [0, 1] (0=0 deg closed, 1=-325 deg open) and is
    routed through the motor worker's <= 2.0 N*m torque-capped gripper path.
    """
    action = finite_vector(raw_action, 7)
    prev = finite_vector(prev_target, 7)
    max_delta = float(config["max_step_delta"])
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
        safe.append(goal if step == diff else old + step)

    max_offset_deg = float(config.get("max_current_offset_deg", 0.0))
    if current_joints is not None and max_offset_deg > 0.0:
        cur = finite_vector(current_joints, 7)
        max_offset_rad = math.radians(max_offset_deg)
        for idx, (lo, hi) in enumerate(joint_limits):
            low = max(lo, cur[idx] - max_offset_rad)
            high = min(hi, cur[idx] + max_offset_rad)
            adjusted = clamp(safe[idx], low, high) if low <= high else clamp(safe[idx], lo, hi)
            if adjusted != safe[idx]:
                clamped = True
                safe[idx] = adjusted

    safe.append(grip_goal)
    return safe, clamped


def initial_target(joints, cfg):
    # The policy observes measured positions, while the controller accepts only bounded targets.
    try:
        target, _ = clamp_and_validate_action(joints, joints, cfg, check_initial_jump=True)
        return validate_pose(target)
    except ControlError as exc:
        raise ControlError(f"实测起始位置无法在限幅内回到工作范围：{exc}") from exc


class VLARunner:
    """Manages closed-loop VLA policy rollout on top of ConsoleApp control & camera hubs."""

    def __init__(self, client=None, clock=time.monotonic, recording_root=None):
        self.client = client or PolicyClient()
        self.clock = clock
        self.recording_root = recording_root
        self._recording = None
        self._archives = []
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
            "last_roundtrip_ms": None,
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
            archive = self._archives[-1] if self._archives else None
            return dict(self._state, recording_id=archive.id if archive else None,
                        recording_error=archive.error if archive else None,
                        saving_recording=bool(archive and not self._recording and archive.thread.is_alive()))

    def drain_recordings(self):
        with self.lock:
            archives = list(self._archives)
        for archive in archives:
            archive.thread.join()

    def _finish_recording(self, phase, reason=None):
        if self._recording:
            set_sink = getattr(self._control, "set_telemetry_sink", None)
            if set_sink:
                set_sink(None)
            self._recording.finish(phase, reason)
            self._recording = None

    def clear_error(self):
        with self.lock:
            if self._state["running"]:
                raise ControlError("请先停止策略，再清除报错")
            self._state.update(error=None, warning=None)
            if self._state["phase"] == "error":
                self._state["phase"] = "idle"

    def _read_robot_state(self, control):
        snap = control.snapshot()
        if not snap.get("connected"):
            raise ControlError("机械臂未连接，已终止 VLA 执行")
        if snap.get("state") == "fault" or snap.get("error"):
            raise ControlError(snap.get("error") or "控制器故障，已终止 VLA 执行")
        if not snap.get("powered"):
            raise ControlError("机械臂已失能，已终止 VLA 执行")
        if not snap.get("feedback_valid"):
            raise ControlError("关节反馈无效，已终止 VLA 执行")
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

    def _safe_hold(self, control, reason=None, phase="holding", stop_event=None):
        with self.lock:
            if stop_event is not None and stop_event.is_set():
                return
            try:
                snap = control.snapshot()
                if not snap.get("connected") or not snap.get("powered") or snap.get("state") == "fault":
                    raise ControlError(snap.get("error") or "控制器离线、失能或故障")
                if snap.get("state") != "hold":
                    control.policy_hold()
            except Exception as exc:
                reason = f"{reason}；无法确认位置保持：{exc}" if reason else f"无法确认位置保持：{exc}"
                phase = "error"
            self._state["running"] = False
            self._state["phase"] = phase
            if reason:
                self._state["error"] = reason
            self._finish_recording(phase, reason)

    @staticmethod
    def start_observation(cfg, control, cameras):
        snap = control.snapshot()
        if not snap.get("connected"):
            raise ControlError("请先连接机械臂设备")
        if snap.get("state") in ("teaching", "replaying", "policy"):
            raise ControlError("当前机械臂处于示教、回放或策略执行状态，请先停止并保持")
        if snap.get("state") == "fault" or not snap.get("feedback_valid"):
            raise ControlError(snap.get("error") or "请先确认关节反馈正常")
        if not snap.get("powered") or snap.get("state") != "hold":
            raise ControlError("请先使能机械臂并进入保持")
        cam_status = cameras.status()
        for name in ("front", "wrist"):
            if not cam_status.get(name, {}).get("connected"):
                raise ControlError(f"VLA 执行需要前视与腕部两路相机（缺少 {name}）")
        joints = finite_vector(snap.get("joints"), 7)
        commanded_pose = initial_target(joints, cfg)
        front = cameras.frame("front", joints)
        wrist = cameras.frame("wrist", joints)
        if front is None or wrist is None:
            raise ControlError("未能读取有效双路相机图像")
        return snap, joints, commanded_pose, front, wrist

    def start(self, config, control, cameras, *, fixed_actions=None, source_episode=None):
        cfg = validate_vla_config(config)
        if fixed_actions is not None:
            fixed_actions = [finite_vector(action, 7) for action in fixed_actions]
            if not 2 <= len(fixed_actions) <= 10000 or not source_episode:
                raise ControlError("固定轨迹需要至少两帧和来源片段")
            gain = config.get("fixed_gain_scale")
            if "fixed_gain_scale" in config and (type(gain) not in (int, float) or gain not in (1.0, 1.3)):
                raise ControlError("固定轨迹支持 1.0 或 1.3 倍增益")
            if gain not in (None, 1.0) and not hasattr(control, "policy_start_with_gain"):
                raise ControlError("固定轨迹增益需要原生达妙控制器")
            rate = cfg["control_hz"] if config.get("fixed_replay_rate_override") else 30.0
            cfg.update(fixed_gain_scale=gain, control_hz=rate, max_steps=len(fixed_actions), model_name="fixed_trajectory",
                       fixed_initial_opening=finite_vector(config.get("fixed_initial_state", fixed_actions[0]))[6])
        with self.lock:
            if self._state["running"] or (self._thread is not None and self._thread.is_alive()):
                raise ControlError("VLA 策略已在运行中")
            snap, joints, commanded_pose, front, wrist = self.start_observation(cfg, control, cameras)

            if fixed_actions is not None:
                self._check_fixed_start(fixed_actions, joints, cfg)
                reference = commanded_pose
                for action in fixed_actions:
                    reference, _ = clamp_and_validate_action(action, reference, cfg)

            if self.recording_root is not None:
                self._archives = [archive for archive in self._archives if archive.thread.is_alive()]
                self._recording = RolloutRecording(self.recording_root, cfg, cameras.mode == "mock",
                                                   source_episode=source_episode)
                self._archives.append(self._recording)
                self._recording.append(0, joints, None, front[0], wrist[0], snap.get("motor_gripper_rad"),
                                       feedback_timestamp=snap.get("sample_timestamp"))
            archive = self._recording
            prediction = archive.begin_prediction(0, joints) if archive and fixed_actions is None else None
            set_sink = getattr(control, "set_telemetry_sink", None)
            if archive and set_sink:
                set_sink(archive.append_native_cycle)

            self._config = cfg
            self._control = control
            self._cameras = cameras
            # A completed rollout can leave a prefetch result for its final observation.
            with self._prefetch_lock:
                self._prefetch_future = None
            stop_event = self._stop_event = threading.Event()
            self._state.update(
                running=True,
                phase="connecting",
                step=0,
                chunk_index=0,
                chunk_size=0,
                chunks_fetched=0,
                last_inference_ms=None,
                last_roundtrip_ms=None,
                clamped_steps=0,
                consecutive_failures=0,
                camera_drops=0,
                last_action=list(commanded_pose),
                warning=None,
                error=None,
                task=cfg["task"],
                model_name=cfg["model_name"],
                server_url=cfg["server_url"],
            )
            self._thread = threading.Thread(
                target=self._begin_rollout,
                args=(cfg, control, cameras, joints, front[0], wrist[0], stop_event, archive, prediction,
                      fixed_actions),
                daemon=True,
                name="rebot-vla-runner",
            )
            self._thread.start()
            return dict(self._state)

    def _client_supports_rtc(self):
        if isinstance(self.client, PolicyClient):
            return True
        predict_fn = getattr(self.client, "predict", None)
        if predict_fn is None:
            return False
        try:
            sig = inspect.signature(predict_fn)
        except (TypeError, ValueError):
            return False
        return (
            "prev_chunk_left_over" in sig.parameters
            or any(p.kind == inspect.Parameter.VAR_KEYWORD for p in sig.parameters.values())
        )

    def _predict(self, cfg, state, front, wrist, reset, archive, prediction, *,
                 prev_chunk_left_over=None, inference_delay=None, execution_horizon=None):
        result = error = None
        try:
            if not reset and self._client_supports_rtc() and prev_chunk_left_over:
                result = self.client.predict(
                    cfg, state, front, wrist, reset=reset,
                    prev_chunk_left_over=prev_chunk_left_over,
                    inference_delay=inference_delay,
                    execution_horizon=execution_horizon,
                )
            else:
                result = self.client.predict(cfg, state, front, wrist, reset=reset)
            return result
        except Exception as exc:
            error = str(exc)
            raise
        finally:
            if archive:
                archive.end_prediction(prediction, result, error)

    @staticmethod
    def _check_fixed_start(actions, joints, cfg):
        if max(abs(goal - actual) for goal, actual in zip(actions[0][:6], joints[:6])) > 0.08:
            raise ControlError("当前六轴姿态与固定轨迹首帧相差超过 0.08 rad，请先手拖对齐")
        if abs(joints[6] - cfg["fixed_initial_opening"]) > 0.12:
            raise ControlError("当前夹爪与固定轨迹首帧实测开度差过大，请先对齐")

    def _begin_rollout(self, cfg, control, cameras, joints, front, wrist, stop_event, archive, prediction,
                       fixed_actions):
        try:
            initial_result = (self._predict(cfg, joints, front, wrist, True, archive, prediction)
                              if fixed_actions is None else None)
            with self.lock:
                if stop_event.is_set():
                    return
                if archive and archive.error:
                    raise ControlError(f"VLA recording failed: {archive.error}")
                snap, current = self._read_robot_state(control)
                if snap.get("state") != "hold":
                    raise ControlError("机械臂已退出保持，无法启动 VLA")
                _, _, warning, ready = self._read_cameras(cameras, current, cfg["camera_stale_grace_s"])
                if not ready:
                    raise ControlError(warning or "未能读取有效双路相机图像")
                if fixed_actions is not None:
                    self._check_fixed_start(fixed_actions, current, cfg)
                chunk = initial_result["actions"] if initial_result is not None else fixed_actions
                clamp_and_validate_action(chunk[0], current, cfg, check_initial_jump=True)
                commanded_pose = initial_target(current, cfg)
                if hasattr(control, "policy_start_with_tuning"):
                    control.policy_start_with_tuning(cfg)
                elif cfg.get("fixed_gain_scale") not in (None, 1.0):
                    control.policy_start_with_gain(cfg["fixed_gain_scale"])
                else:
                    control.policy_start()
                self._state.update(
                    chunks_fetched=int(initial_result is not None),
                    chunk_size=len(chunk),
                    **(request_timing(initial_result) if initial_result is not None else {}),
                    last_action=list(commanded_pose),
                    phase="running",
                )
        except Exception as exc:
            self._safe_hold(control, str(exc), phase="error", stop_event=stop_event)
            close_fn = getattr(self.client, "close", None)
            if close_fn:
                close_fn()
            return
        prediction_id = prediction["prediction_id"] if prediction else None
        initial_roundtrip_ms = initial_result.get("roundtrip_ms") if initial_result is not None else None
        self._run_loop(cfg, control, cameras, chunk, commanded_pose, self.clock(), stop_event, prediction_id,
                       fixed=fixed_actions is not None, initial_roundtrip_ms=initial_roundtrip_ms)

    def _start_prefetch(self, cfg, state_vec, front_bytes, wrist_bytes, obs_step, *,
                        prev_chunk_left_over=None, inference_delay=None, execution_horizon=None):
        with self._prefetch_lock:
            if self._prefetch_future is not None and not self._prefetch_future["done"]:
                return False
            archive = self._recording
            prediction = archive.begin_prediction(obs_step, state_vec) if archive else None
            slot = {"done": False, "result": None, "error": None, "finished_at": None, "obs_step": obs_step,
                    "prediction_id": prediction["prediction_id"] if prediction else None}
            self._prefetch_future = slot

        def _worker():
            try:
                res = self._predict(
                    cfg, state_vec, front_bytes, wrist_bytes, False, archive, prediction,
                    prev_chunk_left_over=prev_chunk_left_over,
                    inference_delay=inference_delay,
                    execution_horizon=execution_horizon,
                )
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

    def _run_loop(self, cfg, control, cameras, initial_chunk, initial_target, initial_chunk_time, stop_event,
                  prediction_id, *, fixed=False, initial_roundtrip_ms=None):
        period = 1.0 / cfg["control_hz"]
        chunk = list(initial_chunk)
        chunk_cursor = 0
        chunk_exec_steps = 0
        last_chunk_at = initial_chunk_time
        chunk_exhausted_at = None
        last_camera_ok_at = initial_chunk_time
        prev_target = list(initial_target)
        replan_interval = int(cfg["replan_interval"])
        prefetch_lead = int(cfg["prefetch_lead"])
        blend_steps = int(cfg.get("chunk_blend_steps", 8))
        stale_timeout = float(cfg["stale_timeout_s"])
        camera_grace = float(cfg["camera_stale_grace_s"])
        camera_lost_hold = float(cfg["camera_lost_hold_s"])
        max_failures = int(cfg["max_consecutive_failures"])
        max_steps = int(cfg["max_steps"])
        est_delay_steps = (
            max(1, min(max(1, len(chunk) - 1), round(float(initial_roundtrip_ms) / 1000.0 * cfg["control_hz"])))
            if initial_roundtrip_ms is not None
            else 1
        )
        step = 0
        consecutive_failures = 0
        chunk_prefetch_sent = False
        deadline = self.clock()

        try:
            while not stop_event.is_set():
                if self._recording and self._recording.error:
                    raise ControlError(f"VLA recording failed: {self._recording.error}")
                if step >= max_steps:
                    self._safe_hold(control, f"已达到单次最大执行步数 ({max_steps})", phase="completed", stop_event=stop_event)
                    return

                snap, joints = self._read_robot_state(control)
                if snap.get("state") != "policy":
                    with self.lock:
                        if not stop_event.is_set():
                            self._state["running"] = False
                            self._state["phase"] = "holding" if snap.get("state") == "hold" else "idle"
                            self._finish_recording(self._state["phase"])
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
                                f"连续 {consecutive_failures} 次推理失败（{prefetched['error']}）",
                                phase="error",
                                stop_event=stop_event,
                            )
                            return
                    elif prefetched["result"]:
                        raw_new_chunk = prefetched["result"]["actions"]
                        old_tail = chunk[chunk_cursor:]
                        prediction_id = prefetched["prediction_id"]
                        elapsed_steps = max(0, step - int(prefetched.get("obs_step", step)))
                        new_cursor = min(len(raw_new_chunk) - 1, elapsed_steps)
                        rt_ms = prefetched["result"].get("roundtrip_ms")
                        if rt_ms is not None:
                            measured_delay = max(1, round(float(rt_ms) / 1000.0 * cfg["control_hz"]))
                            est_delay_steps = max(1, min(max(1, len(raw_new_chunk) - 1), round(0.5 * est_delay_steps + 0.5 * measured_delay)))
                        chunk = blend_chunk_transition(
                            raw_new_chunk, new_cursor, old_tail, blend_steps, fallback_target=prev_target
                        )
                        chunk_cursor = new_cursor
                        chunk_exec_steps = 0
                        chunk_prefetch_sent = False
                        last_chunk_at = prefetched["finished_at"] or self.clock()
                        chunk_exhausted_at = None
                        consecutive_failures = 0
                        with self.lock:
                            self._state["chunks_fetched"] += 1
                            self._state["chunk_size"] = len(chunk)
                            self._state["consecutive_failures"] = 0
                            self._state.update(request_timing(prefetched["result"]))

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
                            f"相机持续丢失画面 (>{camera_lost_hold:.1f} s)",
                            phase="error",
                            stop_event=stop_event,
                        )
                        return
                    with self.lock:
                        self._state["camera_drops"] += 1
                        self._state["warning"] = cam_warning

                trigger_exec = max(0, replan_interval - prefetch_lead)
                lead_budget = max(prefetch_lead, est_delay_steps + max(2, blend_steps + 4))
                buffer_low = (chunk_exec_steps >= 1 and len(chunk) > lead_budget
                              and chunk_cursor >= len(chunk) - lead_budget)
                if not fixed and cams_ok and not chunk_prefetch_sent and (chunk_exec_steps >= trigger_exec or buffer_low):
                    left_over = [list(row) for row in chunk[chunk_cursor:]] if cfg.get("rtc_enabled", True) else None
                    exec_horizon = (
                        min(len(left_over), est_delay_steps + max(6, blend_steps))
                        if left_over
                        else None
                    )
                    with self.lock:
                        if stop_event.is_set():
                            return
                        if self._start_prefetch(
                            cfg, joints, front_b, wrist_b, step,
                            prev_chunk_left_over=left_over,
                            inference_delay=est_delay_steps,
                            execution_horizon=exec_horizon,
                        ):
                            chunk_prefetch_sent = True

                if chunk_cursor >= len(chunk) and chunk_exhausted_at is None:
                    chunk_exhausted_at = now
                elif chunk_cursor < len(chunk):
                    chunk_exhausted_at = None

                # Only enforce stale_timeout after buffered chunk steps actually run dry while waiting
                # (never penalizing normal execution time of a 50-step chunk).
                if cams_ok and chunk_exhausted_at is not None and now - chunk_exhausted_at > stale_timeout:
                    self._safe_hold(
                        control,
                        f"策略动作超时未更新 (>{stale_timeout:.1f} s)",
                        phase="error",
                        stop_event=stop_event,
                    )
                    return

                if chunk_cursor >= len(chunk):
                    if self._prefetch_in_flight() or not cams_ok:
                        # Pause smoothly in place (keeping motors powered at prev_target) during transient hiccup.
                        with self.lock:
                            if stop_event.is_set():
                                return
                            command_timestamp = time.monotonic()
                            control.policy_target(prev_target)
                            if self._recording:
                                self._recording.append(step, joints, prev_target, front_b, wrist_b,
                                                       snap.get("motor_gripper_rad"),
                                                       feedback_timestamp=snap.get("sample_timestamp"),
                                                       command_timestamp=command_timestamp)
                            if not cams_ok:
                                self._state["warning"] = "相机短暂丢帧，已原地保持并等待恢复"
                        deadline += period
                        delay = deadline - self.clock()
                        if delay > 0:
                            stop_event.wait(delay)
                        elif delay < -0.1:
                            deadline = self.clock()
                        continue
                    self._safe_hold(
                        control,
                        "动作块已耗尽且未收到新推理结果",
                        phase="error",
                        stop_event=stop_event,
                    )
                    return

                raw_action = chunk[chunk_cursor]
                safe_action, was_clamped = clamp_and_validate_action(
                    raw_action,
                    prev_target,
                    cfg,
                    check_initial_jump=(step == 0),
                    current_joints=None if fixed else joints,
                )
                with self.lock:
                    if stop_event.is_set():
                        return
                    # Match the teaching console's close (0) and open (1) requests.
                    safe_action[6] = float(safe_action[6] >= 0.5)
                    command_timestamp = time.monotonic()
                    control.policy_target(safe_action)
                    prev_target = safe_action
                    step += 1
                    if self._recording:
                        self._recording.append(step, joints, safe_action, front_b, wrist_b,
                                               snap.get("motor_gripper_rad"), prediction_id=prediction_id,
                                               action_index=chunk_cursor, reference_action=raw_action if fixed else None,
                                               raw_action=raw_action if not fixed else None,
                                               feedback_timestamp=snap.get("sample_timestamp"),
                                               command_timestamp=command_timestamp)
                    chunk_cursor += 1
                    chunk_exec_steps += 1
                    self._state["step"] = step
                    self._state["chunk_index"] = chunk_cursor
                    self._state["last_action"] = list(safe_action)
                    if was_clamped:
                        self._state["clamped_steps"] += 1

                deadline += period
                delay = deadline - self.clock()
                if delay > 0:
                    stop_event.wait(delay)
                elif delay < -0.1:
                    deadline = self.clock()
        except Exception as exc:
            self._safe_hold(control, str(exc), phase="error", stop_event=stop_event)
        finally:
            close_fn = getattr(self.client, "close", None)
            if close_fn:
                close_fn()

    def stop(self):
        with self.lock:
            if not self._state["running"]:
                return dict(self._state)
            self._stop_event.set()
            thread = self._thread
            if self._state["phase"] == "connecting":
                # A pending HTTP response can finish later. Its canceled rollout cannot start motion.
                thread = self._thread = None
            self._safe_hold(self._control)
            with self._prefetch_lock:
                self._prefetch_future = None
        if thread and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        return self.status()
