"""Session state, recording and command arbitration for the teaching console."""
from __future__ import annotations

from collections import deque
import json
import os
import subprocess
import threading
import time
from pathlib import Path

from .cameras import CameraHub, FPS
from .devices import validate_camera_config
from .joint_monitor import JointMonitor
from .capture_trial import capture_trial
from .control import (
    ControlError,
    DEFAULT_GRIPPER_CONFIG,
    HardwareControl,
    MockControl,
    NativeTeachingControl,
    finite_vector,
    hardware_preflight,
    validate_gripper_config,
)
from .storage import EpisodeStore
from .vla_client import DEFAULT_VLA_CONFIG, validate_server_url, validate_vla_config
from .vla_runner import VLARunner


DEFAULT_TASK = "Pick up the red block and place it in the tray."


class ConsoleApp:
    def __init__(self, data_dir, hardware_config_path=None, allow_hardware=False, run_background=True):
        self.root = Path(data_dir).resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.store = EpisodeStore(self.root / "episodes")
        self.hardware_config_path = hardware_config_path
        self.allow_hardware = allow_hardware
        self.native_config = NativeTeachingControl.configuration(self.root) if allow_hardware and not hardware_config_path else None
        self.mode = "mock"
        self.control = MockControl()
        self.cameras = CameraHub()
        self.joint_monitor = JointMonitor()
        self.recording = None
        self.last_heartbeat = time.monotonic()
        self.record_fps = FPS
        self.last_error = None
        self.export_result = None
        self.trial_result = None
        self.pulse_process = None
        self.pulse_message = ""
        self._reported_fault = None
        self.notices = []
        self.task = DEFAULT_TASK
        self.camera_config = {}
        self.gripper_config = dict(DEFAULT_GRIPPER_CONFIG)
        self.vla_config = dict(DEFAULT_VLA_CONFIG)
        self.vla = VLARunner()
        self.vla_probe_result = None
        self._demo_deadline = None
        self.lock = threading.RLock()
        self.stop = threading.Event()
        self.thread = None
        self._run_background = run_background
        self._writer_lock = threading.Lock()
        self._writer_cond = threading.Condition(self._writer_lock)
        self._writer_queue = deque()
        self._writer_busy = False
        self._writer_stop = False
        self._writer_error = None
        self._writer_thread = threading.Thread(target=self._writer_loop, daemon=True, name="rebot-writer")
        self._writer_thread.start()
        settings = self.root / "settings.json"
        if settings.is_file():
            try:
                saved = json.loads(settings.read_text(encoding="utf-8"))
                self.task = saved.get("task") or DEFAULT_TASK
                self.camera_config = saved.get("cameras") or {}
                if isinstance(saved.get("gripper"), dict):
                    self.gripper_config = validate_gripper_config(saved["gripper"])
                if isinstance(saved.get("vla"), dict):
                    self.vla_config = validate_vla_config(saved["vla"])
            except (ValueError, OSError, ControlError):
                self.notices.append("设置文件无法读取，已使用默认值")
        if run_background:
            self.thread = threading.Thread(target=self._run, daemon=True, name="rebot-recorder")
            self.thread.start()

    def _writer_loop(self):
        while True:
            with self._writer_lock:
                while not self._writer_queue and not self._writer_stop:
                    self._writer_cond.wait()
                if not self._writer_queue and self._writer_stop:
                    return
                item = self._writer_queue.popleft()
                skip = self._writer_error is not None
                if not skip:
                    self._writer_busy = True
            if skip:
                continue
            try:
                kind = item[0]
                if kind == "append":
                    _, episode_id, frame, images = item
                    self.store.append(episode_id, frame, images)
                elif kind == "keyframe":
                    _, episode_id, extra = item
                    self.store.mark_keyframe(episode_id, **extra)
            except Exception as exc:
                with self._writer_lock:
                    if self._writer_error is None:
                        self._writer_error = exc
            finally:
                with self._writer_lock:
                    self._writer_busy = False
                    self._writer_cond.notify_all()

    def _enqueue_write(self, item):
        with self._writer_lock:
            self._writer_queue.append(item)
            self._writer_cond.notify_all()

    def _flush_writer(self, raise_on_error=True):
        with self._writer_lock:
            while self._writer_queue or self._writer_busy:
                self._writer_cond.wait()
            error = self._writer_error
            self._writer_error = None
        if raise_on_error and error is not None:
            raise error

    def _check_writer_error(self):
        with self._writer_lock:
            error = self._writer_error
            if error is not None:
                self._writer_error = None
                raise error

    def _stop_writer(self):
        with self._writer_lock:
            self._writer_stop = True
            self._writer_cond.notify_all()
        if self._writer_thread.is_alive():
            self._writer_thread.join(timeout=5)

    def _save_settings(self):
        (self.root / "settings.json").write_text(
            json.dumps(
                {
                    "task": self.task,
                    "cameras": self.camera_config,
                    "gripper": self.gripper_config,
                    "vla": self.vla_config,
                },
                ensure_ascii=False,
            ),
            encoding="utf-8",
        )

    def _run(self):
        deadline = time.monotonic()
        while not self.stop.is_set():
            try:
                self.tick()
            except Exception as exc:
                self._abort_recording(str(exc))
                with self.lock:
                    self.last_error = f"录制已停止：{exc}"
                    control = self.control
                try:
                    snap = control.snapshot()
                    if snap.get("connected") and snap.get("state") == "replaying":
                        control.hold()
                except Exception:
                    pass
            deadline += 1 / self.record_fps
            now = time.monotonic()
            if deadline < now - .1:
                deadline = now
            self.stop.wait(max(0, deadline - now))

    def _finish_recording(self):
        with self.lock:
            recording = self.recording
            self.recording = None
            self._demo_deadline = None
        if not recording:
            return None
        try:
            self._flush_writer(raise_on_error=True)
        except Exception as exc:
            self._flush_writer(raise_on_error=False)
            self.store.mark_interrupted(recording["id"], str(exc))
            raise
        return self.store.finish(recording["id"], success=None)

    def _abort_recording(self, reason):
        with self.lock:
            recording = self.recording
            self.recording = None
            self._demo_deadline = None
        if recording:
            self._flush_writer(raise_on_error=False)
            self.store.mark_interrupted(recording["id"], reason)

    def tick(self):
        self._check_writer_error()
        with self.lock:
            pulse_process = self.pulse_process
            last_heartbeat = self.last_heartbeat
            control = self.control
            mode = self.mode
            record_fps = self.record_fps
            recording = self.recording
            demo_deadline = self._demo_deadline
        if pulse_process and time.monotonic() - last_heartbeat > 3:
            try:
                pulse_process.stdin.close()
            except OSError:
                pass
        snapshot = control.snapshot()
        if snapshot.get("state") == "fault" and snapshot.get("error"):
            with self.lock:
                if snapshot["error"] != self._reported_fault:
                    self._reported_fault = snapshot["error"]
                    self.last_error = snapshot["error"]
        elif snapshot.get("state") != "fault":
            with self.lock:
                self._reported_fault = None
        if recording and (not snapshot.get("connected") or snapshot.get("state") == "fault" or snapshot.get("error")):
            reason = snapshot.get("error") or "控制器故障或已断开"
            self._abort_recording(reason)
            with self.lock:
                self.last_error = f"{reason}；当前片段已标记中断，不可导出"
            return
        if snapshot.get("connected") and snapshot.get("state") in ("teaching", "replaying", "policy"):
            if time.monotonic() - last_heartbeat > 3:
                if snapshot.get("state") == "policy" or self.vla.status()["running"]:
                    self.vla.stop(emergency=False)
                    with self.lock:
                        self.last_error = "浏览器连接超时，已停止 VLA 并保持"
                else:
                    control.hold()
                    self._abort_recording("浏览器连接超时，已停止并保持；此段需重新采集")
                    with self.lock:
                        self.last_error = "浏览器连接超时，已停止示教"
                return
        if recording and not snapshot.get("feedback_valid"):
            self._abort_recording("关节反馈无效")
            with self.lock:
                self.last_error = "关节反馈无效，已终止本段录制"
            if snapshot.get("connected") and (not snapshot.get("native") or snapshot.get("state") == "replaying"):
                control.hold()
            return
        if not recording:
            return
        if demo_deadline and time.monotonic() >= demo_deadline:
            control.hold()
            self._finish_recording()
            return
        if recording.get("auto_stop") and snapshot.get("state") != "replaying":
            self._finish_recording()
            return

        with self.lock:
            if self.recording is not recording:
                return
            recording_id = recording["id"]
            camera_names = tuple(recording["camera_names"])
            origin = recording["origin"]
            target = recording.get("target")
            previous_capture = dict(recording["previous_capture"])

        now = time.monotonic()
        if mode == "hardware":
            sample_time = snapshot.get("sample_timestamp")
            stale_budget = getattr(control, "snapshot_stale_seconds", 0.1)
            max_age = max(2 / record_fps, stale_budget) if snapshot.get("native") else (1 / record_fps)
            if not isinstance(sample_time, (float, int)) or not 0 <= now - sample_time <= max_age:
                raise ControlError("关节采样已过期，不能与当前相机画面对齐")

        period = 1 / record_fps
        base_target = now if origin is None else target + period
        captures = {}
        for name in camera_names:
            if mode == "hardware":
                last = previous_capture.get(name, 0)
                result = self.cameras.record_frame(name, base_target, last)
            else:
                result = self.cameras.frame(name, snapshot["joints"])
            if result is None:
                raise ControlError(f"{name} 相机没有有效图像，录制已终止")
            captures[name] = result

        cam_center = sum(cap[1] for cap in captures.values()) / len(captures)
        effective_origin = cam_center if origin is None else origin
        sync_limit = (2 / record_fps) if (mode == "hardware" and snapshot.get("native")) else (1 / record_fps)
        joint_snapshot = snapshot
        if mode == "hardware" and isinstance(control, HardwareControl):
            aligned = control.snapshot_near(cam_center, sync_limit)
            if isinstance(aligned, dict):
                joint_snapshot = aligned
        sample_time = joint_snapshot.get("sample_timestamp")
        images, camera_timestamps = {}, {}
        for name, (payload, captured_at, _) in captures.items():
            diff_s = abs(captured_at - (sample_time if mode == "hardware" else now))
            if diff_s > sync_limit:
                raise ControlError(
                    f"{name} 相机与关节时序相差 {diff_s * 1000:.1f} ms（阈值 {sync_limit * 1000:.1f} ms）"
                )
            images[name] = payload
            camera_timestamps[name] = captured_at - effective_origin

        frame = {
            "source_timestamp": now - effective_origin,
            "state": joint_snapshot["joints"],
            "action": joint_snapshot.get("action") or joint_snapshot["joints"],
            "gripper_target": joint_snapshot["gripper_target"],
            "feedback_valid": True,
            "mode": joint_snapshot["state"],
            "camera_timestamps": camera_timestamps,
        }
        if mode == "hardware":
            frame["action"] = finite_vector(joint_snapshot.get("action"))
            frame["joint_timestamp"] = joint_snapshot["sample_timestamp"] - effective_origin
            frame["motor_feedback_timestamp"] = joint_snapshot.get("feedback_timestamp")
            frame["motor_feedback_clock"] = joint_snapshot.get("feedback_timestamp_clock")
            if joint_snapshot.get("requested_action") is not None:
                frame["requested_action"] = finite_vector(joint_snapshot["requested_action"])

        pending = None
        with self.lock:
            if self.recording is not recording or self.recording["id"] != recording_id:
                return
            frame_index = recording["frames"]
            frame["timestamp"] = frame_index / record_fps
            recording["origin"] = effective_origin
            if origin is None:
                recording["target"] = cam_center
            else:
                phase_error = cam_center - base_target
                max_drift = max(abs(cap[1] - base_target) for cap in captures.values())
                if abs(phase_error) > period or max_drift > period:
                    recording["target"] = cam_center
                else:
                    recording["target"] = base_target + 0.25 * phase_error
            for name, (_, captured_at, _) in captures.items():
                recording["previous_capture"][name] = captured_at
            recording["frames"] = frame_index + 1
            if recording.get("pending_keyframe"):
                pending = recording.pop("pending_keyframe")
                recording["last_keyframe"] = {"frame_index": frame_index, "timestamp": frame["timestamp"], **pending}
            self._enqueue_write(("append", recording_id, frame, images))
            if pending is not None:
                self._enqueue_write(("keyframe", recording_id, pending))

        if not self._run_background:
            self._flush_writer(raise_on_error=True)

    def _start_recording(self, task, collection_kind="teaching", source_demo_id=None, auto_stop=False):
        snapshot = self.control.snapshot()
        if self.recording:
            raise ControlError("已有录制正在进行")
        if snapshot.get("state") not in ("teaching", "replaying") or not snapshot.get("feedback_valid"):
            raise ControlError("请先进入示教模式并确认关节反馈正常")
        task = str(task).strip()
        if not task or len(task) > 500:
            raise ControlError("请输入 1–500 字符的任务描述")
        names = self._recording_cameras()
        if not names:
            raise ControlError("尚无有效相机，不能录制训练数据")
        with self._writer_lock:
            self._writer_error = None
        episode_id = self.store.start(task, {"simulation": self.mode == "mock", "fps": self.record_fps,
                                           "source_demo_id": source_demo_id,
                                           "collection_kind": collection_kind,
                                           "camera_names": names,
                                           "units": "six_model_rad_gripper_0_closed_1_open"})
        self.recording = {"id": episode_id, "frames": 0, "started": time.monotonic(),
                          "origin": None, "target": None, "camera_names": names,
                          "previous_capture": {}, "auto_stop": auto_stop}
        self.task = task

    def _recording_cameras(self):
        names = [name for name, info in self.cameras.status().items() if info["connected"]]
        if self.mode == "hardware" and set(names) != set(self.camera_config):
            raise ControlError("请等待所有已配置的相机上线")
        if not names:
            raise ControlError("尚无有效相机，不能录制训练数据")
        return names

    def _export(self, ids, split):
        from .exporter import export_dataset
        try:
            summary = export_dataset(self.store, ids, self.root / "exports", "local/b601_block_to_tray",
                                     split=split, allow_simulation=self.mode == "mock")
            with self.lock:
                self.export_result = {"state": "done", "message": "导出完成", **summary}
        except Exception as exc:
            with self.lock:
                self.export_result = {"state": "error", "message": str(exc)}

    def command(self, action, **payload):
        if action == "heartbeat":
            with self.lock:
                self.last_heartbeat = time.monotonic()
                mode = self.mode
                control = self.control
            if mode == "hardware" and control.snapshot().get("connected"):
                control.heartbeat()
            return self.status()
        if action == "gripper":
            with self.lock:
                self.last_error = None
                if self.pulse_process:
                    raise ControlError("请等待重力补偿测试结束")
                if self.vla.status()["running"]:
                    raise ControlError("VLA 自主策略正在执行，请先停止策略并保持")
                control = self.control
                gripper_config = dict(self.gripper_config)
            if control.snapshot().get("state") not in ("teaching", "hold"):
                raise ControlError("当前模式不能手动控制夹爪")
            value = payload.get("value")
            control.gripper(value)
            should_flush = False
            with self.lock:
                if self.recording:
                    target = float(value)
                    marker_extra = {
                        "action": (
                            "close"
                            if target <= gripper_config["close_limit"]
                            else "open"
                            if target >= gripper_config["open_limit"]
                            else "gripper"
                        ),
                        "gripper_target": target,
                    }
                    if self.recording["frames"] > 0:
                        frame_index = self.recording["frames"] - 1
                        self.recording["last_keyframe"] = {
                            "frame_index": frame_index,
                            "timestamp": frame_index / self.record_fps,
                            **marker_extra,
                        }
                        self._enqueue_write(("keyframe", self.recording["id"], marker_extra))
                        should_flush = not self._run_background
                    else:
                        self.recording["pending_keyframe"] = marker_extra
            if should_flush:
                self._flush_writer(raise_on_error=True)
            return self.status()
        if action == "mark_keyframe":
            with self.lock:
                self.last_error = None
                if self.pulse_process:
                    raise ControlError("请等待重力补偿测试结束")
                if self.vla.status()["running"]:
                    raise ControlError("VLA 自主策略正在执行，请先停止策略并保持")
                if not self.recording or payload.get("episode_id") != self.recording["id"]:
                    raise ControlError("当前片段未在录制")
                frame_count = self.recording["frames"]
                if frame_count <= 0:
                    raise ValueError("正在等待第一帧")
                frame_index = frame_count - 1
                self.recording["last_keyframe"] = {
                    "frame_index": frame_index,
                    "timestamp": frame_index / self.record_fps,
                }
                self._enqueue_write(("keyframe", self.recording["id"], {}))
            if not self._run_background:
                self._flush_writer(raise_on_error=True)
            return self.status()
        with self.lock:
            self.last_error = None
            if self.pulse_process:
                if action == "hold":
                    self.pulse_process.stdin.close()
                    self.pulse_message = "正在停止并核实失能"
                    return self.status()
                raise ControlError("请等待重力补偿测试结束")
            if self.vla.status()["running"] and action not in ("hold", "vla_stop"):
                raise ControlError("VLA 自主策略正在执行，请先停止策略并保持")
            if action == "gravity_pulse":
                if not self.allow_hardware:
                    raise ControlError("服务未启用实机测试")
                if (self.recording or self.control.snapshot()["connected"]
                        or self.joint_monitor.snapshot()["active"]
                        or (self.trial_result or {}).get("state") == "running"):
                    raise ControlError("请先结束录制、关闭关节读取并断开设备控制")
                diagnostics = self.root / "diagnostics"
                script = Path(__file__).resolve().parents[1] / "scripts/test_supported_gravity.py"
                python = Path.home() / "rebot_lerobot/.venv/bin/python"
                vendor = diagnostics / "dmcan-2.1/venv/lib/python3.12/site-packages"
                model = diagnostics / "rebot-gravity-model.urdf"
                if not (python.is_file() and model.is_file() and vendor.is_dir()):
                    raise ControlError("未找到实机测试环境或动力学模型")
                proc = subprocess.Popen([str(python), "-u", str(script), "--console-supervised",
                                         "--supported-arm-pulse", "--stage", "100", str(model)],
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True,
                                        env={**os.environ, "PYTHONPATH": str(vendor)})
                self.pulse_process = proc
                self.last_heartbeat = time.monotonic()
                self.pulse_message = "正在准备并执行 3 秒测试"
                threading.Thread(target=self._watch_pulse, args=(proc,), daemon=True).start()
                return self.status()
            if action == "capture_test":
                if self.trial_result and self.trial_result["state"] == "running":
                    raise ControlError("正在试采")
                if (self.control.snapshot()["connected"] or self.recording or self.cameras.mode != "hardware"
                        or not all(c["connected"] for c in self.cameras.status().values())
                        or not self.joint_monitor.snapshot()["angles"]):
                    raise ControlError("试采需要两路实机画面和只读关节反馈")
                self.trial_result = {"state": "running", "message": "正在试采 10 秒"}
                threading.Thread(target=self._trial, daemon=True).start()
                return self.status()
            if self.trial_result and self.trial_result["state"] == "running" and action in ("configure", "connect", "demo", "camera_preview"):
                raise ControlError("请等待试采结束")
            preview_active = (self.cameras.active and self.cameras.mode == "hardware"
                              and not self.control.snapshot().get("connected"))
            if action in ("connect", "demo") and self.joint_monitor.snapshot()["active"]:
                raise ControlError("请先关闭关节反馈")
            direct_teach = action == "teach" and self.native_config and not self.control.snapshot()["connected"]
            if direct_teach and (self.recording or (self.trial_result or {}).get("state") == "running"):
                raise ControlError("请先结束当前采集")
            if direct_teach and self.joint_monitor.snapshot()["active"]:
                self.joint_monitor.stop()
            if preview_active and action in ("connect", "demo"):
                raise ControlError("请先关闭相机预览")
            if action == "connect" or direct_teach:
                if self.recording:
                    raise ControlError("当前片段尚未结束，不能重连或切换数据来源")
                if self.control.snapshot().get("connected"):
                    raise ControlError("设备已连接，请先断开再切换模式")
                mode = "hardware" if direct_teach else payload.get("mode", "mock")
                if mode not in ("mock", "hardware"):
                    raise ControlError("未知设备模式")
                if mode == "hardware":
                    preflight = hardware_preflight(self.hardware_config_path, self.allow_hardware)
                    if not self.native_config and not preflight["ready"]:
                        raise ControlError("；".join(preflight["missing"]))
                    self.control.close()
                    self.control = (NativeTeachingControl(self.root / "native-teaching", self.native_config)
                                    if self.native_config else HardwareControl(self.hardware_config_path))
                else:
                    self.control = MockControl()
                try:
                    self.control.connect()
                    if isinstance(self.control, NativeTeachingControl):
                        self.control.gripper_config(self.gripper_config)
                except Exception:
                    self.control.close()
                    raise
                self.mode = mode
                self.last_heartbeat = time.monotonic()
                if not preview_active:
                    self.cameras.start(mode, self.camera_config)
                if direct_teach:
                    self.control.teach()
                    self.last_heartbeat = time.monotonic()
            elif action == "front_exposure":
                self.cameras.set_front_exposure(payload.get("value"))
            elif action == "joint_preview":
                if self.recording or self.control.snapshot().get("connected"):
                    raise ControlError("请先断开控制连接")
                self.joint_monitor.start()
            elif action == "joint_stop":
                self.joint_monitor.stop()
            elif action in ("camera_preview", "camera_stop"):
                if self.recording or self.control.snapshot().get("connected"):
                    raise ControlError("请先断开机械臂，再使用独立相机预览")
                if action == "camera_preview":
                    if not self.camera_config:
                        raise ControlError("请先在设备设置中配置相机编号")
                    self.cameras.start("hardware", self.camera_config)
                else:
                    self.cameras.close()
            elif action == "disconnect":
                if self.recording:
                    raise ControlError("请先结束录制")
                self.control.disconnect()
                self.control.close()
                self.cameras.close()
            elif action == "teach":
                if self.recording or self.control.snapshot().get("state") in ("replaying", "policy"):
                    raise ControlError("请先停止当前录制、回放或 VLA 执行")
                self.control.teach()
                self.last_heartbeat = time.monotonic()
            elif action == "hold":
                if self.vla.status()["running"] or self.control.snapshot().get("state") == "policy":
                    self.vla.stop(emergency=True)
                elif self.control.snapshot().get("connected"):
                    self.control.hold()
                self._finish_recording()
            elif action == "vla_configure":
                source = payload.get("config") if isinstance(payload.get("config"), dict) else payload
                cfg = validate_vla_config({**self.vla_config, **source})
                self.vla_config = cfg
                self._save_settings()
            elif action == "vla_probe":
                target_url = payload.get("server_url") or self.vla_config["server_url"]
                checked_url = validate_server_url(target_url)
                timeout = min(2.0, float(self.vla_config["request_timeout_s"]))
                try:
                    info = self.vla.client.health(checked_url, timeout=timeout)
                    self.vla_probe_result = {"ok": True, "url": checked_url, "info": info}
                except ControlError as exc:
                    self.vla_probe_result = {"ok": False, "url": checked_url, "error": str(exc)}
                    raise
            elif action == "vla_start":
                if (self.recording or self.joint_monitor.snapshot()["active"]
                        or (self.trial_result or {}).get("state") == "running"
                        or (self.cameras.active and not self.control.snapshot().get("connected"))):
                    raise ControlError("请先结束当前录制、试采或预览，再启动 VLA 策略")
                override = payload.get("config") if isinstance(payload.get("config"), dict) else {
                    k: v for k, v in payload.items() if k in DEFAULT_VLA_CONFIG
                }
                cfg = validate_vla_config({**self.vla_config, **override})
                self.vla_config = cfg
                self._save_settings()
                self.last_heartbeat = time.monotonic()
                self.vla.start(cfg, self.control, self.cameras)
            elif action == "vla_stop":
                self.vla.stop(emergency=False)
            elif action == "record_start":
                self._start_recording(payload.get("task", self.task))
                self.last_heartbeat = time.monotonic()
            elif action == "record_stop":
                if not self.recording:
                    raise ControlError("当前没有正在录制的片段")
                self._finish_recording()
            elif action == "review":
                if not isinstance(payload.get("success"), bool):
                    raise ControlError("请明确选择成功保留或失败剔除")
                self.store.review(payload.get("id"), payload["success"], str(payload.get("note", ""))[:1000])
            elif action == "replay":
                if self.recording:
                    raise ControlError("请先停止当前录制")
                if self.control.snapshot().get("state") != "hold":
                    raise ControlError("回放前请先停止并保持，确认工作空间无人手")
                self._recording_cameras()
                episode = self.store.get(payload.get("id"))
                if episode.get("success") is not True:
                    raise ControlError("请先审查该片段并确认成功")
                if bool(episode.get("simulation")) != (self.mode == "mock"):
                    raise ControlError("模拟轨迹与实机模式不能混用")
                frames = list(self.store.read_frames(episode["id"]))
                if episode.get("collection_kind") == "teaching":
                    frames = [{**frame, "action": list(following["state"][:6]) + [frame["gripper_target"]]}
                              for frame, following in zip(frames, frames[1:])]
                try:
                    self.control.replay(frames)
                    self.last_heartbeat = time.monotonic()
                    self._start_recording(episode["task"], collection_kind="replay",
                                          source_demo_id=episode.get("source_demo_id") or episode["id"], auto_stop=True)
                except Exception:
                    self._abort_recording("回放准备失败")
                    self.control.hold()
                    raise
            elif action == "demo":
                if self.mode != "mock":
                    raise ControlError("演示动作仅限模拟模式")
                if not self.control.snapshot().get("connected"):
                    self.control.connect()
                    self.cameras.start("mock")
                if self.recording:
                    raise ControlError("请先结束当前录制")
                self.control.demo()
                self._start_recording(payload.get("task", self.task))
                self._demo_deadline = time.monotonic() + 6
                self.last_heartbeat = time.monotonic()
            elif action == "mock_pose":
                if self.mode != "mock" or self.control.snapshot().get("state") != "teaching":
                    raise ControlError("仅在模拟示教模式下可调整虚拟关节")
                self.control.set_pose(payload.get("joints"))
            elif action == "export":
                if self.recording or self.control.snapshot().get("state") in ("teaching", "replaying", "policy"):
                    raise ControlError("请先停止并保持，再导出数据")
                if self.export_result and self.export_result.get("state") == "running":
                    raise ControlError("数据正在导出，请等待完成")
                ids = payload.get("ids")
                if not isinstance(ids, list) or not ids or len(ids) > 200:
                    raise ControlError("请选择 1–200 条已审查片段")
                split = payload.get("split", "train")
                if split not in ("train", "validation"):
                    raise ControlError("数据分组应为 train 或 validation")
                self.export_result = {"state": "running", "message": "正在验证并导出数据…"}
                threading.Thread(target=self._export, args=(ids, split), daemon=True).start()
            elif action == "gripper_config":
                source = payload.get("config") if isinstance(payload.get("config"), dict) else payload
                cfg = validate_gripper_config(source)
                if self.control.snapshot().get("connected"):
                    if not isinstance(self.control, (MockControl, NativeTeachingControl)):
                        raise ControlError("当前硬件控制后端不支持在线调整夹爪参数")
                    self.control.gripper_config(cfg)
                self.gripper_config = cfg
                self._save_settings()
            elif action == "configure":
                if self.control.snapshot().get("connected"):
                    raise ControlError("修改相机设置前请先断开连接")
                config = payload.get("config")
                if not isinstance(config, dict):
                    raise ControlError("设置格式无效")
                try:
                    cameras = validate_camera_config(config.get("cameras", {}))
                except ValueError as error:
                    raise ControlError(str(error)) from error
                task = str(config.get("task", self.task)).strip()
                if not task or len(task) > 500:
                    raise ControlError("任务描述长度应为 1–500 字符")
                self.camera_config, self.task = cameras, task
                self._save_settings()
                if preview_active:
                    if cameras:
                        self.cameras.start("hardware", cameras)
                    else:
                        self.cameras.close()
            else:
                raise ControlError("未知操作")
            return self.status()

    def status(self):
        with self.lock:
            control = self.control
            mode = self.mode
            recording = None
            if self.recording:
                recording = {"id": self.recording["id"], "frames": self.recording["frames"],
                             "last_keyframe": self.recording.get("last_keyframe"),
                             "elapsed": round(time.monotonic() - self.recording["started"], 1)}
            trial_result = self.trial_result
            pulse_running = bool(self.pulse_process)
            pulse_message = self.pulse_message
            camera_config = dict(self.camera_config)
            gripper_config = dict(self.gripper_config)
            notices = self.notices[-5:]
            last_error = self.last_error
            export_result = self.export_result
            record_fps = self.record_fps
            task = self.task
            vla_config = dict(self.vla_config)
            vla_probe_result = self.vla_probe_result
        snapshot = control.snapshot()
        hardware = hardware_preflight(self.hardware_config_path, self.allow_hardware)
        if self.native_config:
            hardware = {"ready": True, "missing": [], "backend": "dmcan"}
        hardware.pop("config", None)
        return {**snapshot, "mode": mode, "recording": recording,
                "joint_preview": self.joint_monitor.snapshot(),
                "capture_test": trial_result,
                "gravity_pulse": {"enabled": self.allow_hardware, "running": pulse_running,
                                  "message": pulse_message},
                "camera_preview": self.cameras.active and self.cameras.mode == "hardware" and not snapshot.get("connected"),
                "cameras": self.cameras.status(), "camera_config": camera_config,
                "gripper_config": gripper_config,
                "front_exposure": self.cameras.front_exposure,
                "episodes_count": self.store.count(), "notices": notices,
                "hardware": hardware, "last_error": last_error,
                "export_result": export_result, "record_fps": record_fps, "task": task,
                "vla_config": vla_config, "vla": self.vla.status(),
                "vla_probe": vla_probe_result}

    def _watch_pulse(self, proc):
        with proc.stdout:
            output = proc.stdout.read()
        code = proc.wait()
        restored = "all touched drives disabled; mode and timeout restored" in output
        if code == 0 and restored:
            message = "测试完成，六轴已失能"
        else:
            errors = [s for s in output.splitlines() if "Error:" in s]
            reason = errors[-1] if errors else f"进程退出 {code}"
            message = ("测试中止，六轴已失能" if restored else "请核实驱动状态") + " · " + reason
        with self.lock:
            proc.stdin.close()
            self.pulse_message = message
            self.pulse_process = None

    def _trial(self):
        try:
            path = capture_trial(self.root, self.cameras, self.joint_monitor)
            result = {"state": "done", "message": "试采已保存 · 300 帧", "path": str(path)}
        except Exception as exc:
            result = {"state": "error", "message": f"试采中断：{exc}"}
        with self.lock:
            self.trial_result = result

    def close(self):
        with self.lock:
            proc = self.pulse_process
            if proc:
                proc.stdin.close()
        if proc:
            proc.wait(timeout=20)
        self.stop.set()
        if self.thread:
            self.thread.join(timeout=2)
        with self.lock:
            self.vla.stop(emergency=False)
        self._abort_recording("服务结束，录制未正常完成")
        self._stop_writer()
        with self.lock:
            self.control.close()
            self.joint_monitor.stop()
            self.cameras.close()
