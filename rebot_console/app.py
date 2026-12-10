"""Session state, recording and command arbitration for the teaching console."""
from __future__ import annotations

from collections import deque
import json
import math
import os
import subprocess
import threading
import time
from pathlib import Path

from .cameras import CameraHub, FPS
from .devices import validate_camera_config
from .inference_connection import transport_for, verify_transport
from .inference_service import managed_model, service_command
from .joint_monitor import JointMonitor
from .kinematics import pose_dict_from_joints
from .capture_trial import capture_trial
from .control import (
    ControlError,
    DEFAULT_GRIPPER_CONFIG,
    HardwareControl,
    JOINT_LIMITS,
    MockControl,
    NativeTeachingControl,
    finite_vector,
    hardware_preflight,
    validate_gripper_config,
)
from .monitor import MonitorRecordings
from .storage import EpisodeStore
from .vla_client import DEFAULT_VLA_CONFIG, validate_server_url, validate_vla_config
from .vla_runner import VLARunner, clamp_and_validate_action, initial_target, request_timing


DEFAULT_TASK = "Pick up the red block and place it in the tray."
PROBE_VALID_SECONDS = 60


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
        self.vla = VLARunner(recording_root=self.root / "vla_recordings")
        self.vla_preview_result = None
        self._preview_busy = False
        self.vla_probe_result = None
        self._probe_sequence = 0
        self.vla_connection = {"url": None, "connected": False, "connecting": False,
                               "transport": None, "error": None}
        self._connection_sequence = 0
        self._connection_thread = None
        self.vla_service = None
        self._service_operation = False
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
        vla_running = self.vla.status()["running"]
        if snapshot.get("connected") and (vla_running or snapshot.get("state") in ("teaching", "replaying", "policy")):
            if time.monotonic() - last_heartbeat > 3:
                if snapshot.get("state") == "policy" or vla_running:
                    vla_status = self.vla.stop()
                    with self.lock:
                        note = "已停止 VLA 并保持" if vla_status["phase"] == "holding" else "请核对控制器状态"
                        self.last_error = f"浏览器连接超时，{note}"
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

    def _require_vla_connection(self, url):
        if not self.vla_connection["connected"] or self.vla_connection["url"] != url:
            raise ControlError("请先连接所选推理服务器")

    def _connect_vla(self, url):
        transport = transport_for(url)
        with self.lock:
            if self._service_operation:
                raise ControlError("等待模型服务操作完成")
            if self.vla.status()["running"]:
                raise ControlError("请先停止推理再连接服务器")
            if self._preview_busy:
                raise ControlError("请等待试推理结束后再连接服务器")
            if self.vla_connection["connecting"]:
                raise ControlError("正在连接推理服务器")
            self._connection_sequence += 1
            self._probe_sequence += 1
            self.vla_probe_result = None
            self.vla_preview_result = None
            self.vla_service = None
            self.last_error = None
            self.vla_connection = {"url": url, "connected": False, "connecting": True,
                                   "transport": transport, "error": None}
        try:
            verify_transport(url, transport, establish=True)
        except (ControlError, OSError) as exc:
            with self.lock:
                self.vla_connection.update(connecting=False, error=str(exc))
            raise
        with self.lock:
            self.vla_connection.update(connecting=False, connected=True)
            if self._run_background and self._connection_thread is None and not self.stop.is_set():
                self._connection_thread = threading.Thread(target=self._watch_vla_connection,
                                                           name="rebot-inference-link", daemon=True)
                self._connection_thread.start()
        if managed_model(url):
            self._refresh_vla_service(url)
        return self.status()

    def _verify_vla_connection(self, url):
        with self.lock:
            self._require_vla_connection(url)
            sequence = self._connection_sequence
            transport = self.vla_connection["transport"]
        try:
            verify_transport(url, transport)
        except ControlError as exc:
            with self.lock:
                if sequence == self._connection_sequence:
                    self._connection_sequence += 1
                    self.vla_connection.update(connected=False, error=str(exc))
                    self.vla_probe_result = None
                    self.vla_preview_result = None
                    self.vla_service = None
                    self._probe_sequence += 1
            raise

    def _watch_vla_connection(self):
        while not self.stop.wait(5):
            with self.lock:
                link = self.vla_connection.copy()
            if link["connected"]:
                try:
                    self._verify_vla_connection(link["url"])
                except ControlError:
                    pass
                else:
                    if managed_model(link["url"]):
                        self._refresh_vla_service(link["url"])

    def _read_vla_service(self, url, model, remote):
        active = remote["active"]
        result = {"url": url, "model_name": model, "owned": remote["owned"],
                  "phase": {"failed": "error", "inactive": "stopped", "deactivating": "stopping"}.get(active, "starting"),
                  "error": remote.get("error"), "gpu_uuid": remote.get("gpu_uuid")}
        health = None
        if active != "deactivating" and active != "failed":
            try:
                sent = time.perf_counter()
                info = self.vla.client.health(url, timeout=2)
            except ControlError as exc:
                if active == "external":
                    result.update(phase="external", error=str(exc))
            else:
                result["phase"] = "ready" if remote["owned"] else "external"
                health = {"url": url, "ok": True, "info": info, "checked_at": time.monotonic(),
                          "roundtrip_ms": round((time.perf_counter() - sent) * 1000, 1)}
                if info.get("model") != model:
                    result.update(phase="error", error="该端口返回了其他模型")
                elif (info.get("ok") is False or info.get("ready") is False or info.get("error")
                      or str(info.get("status", "ready")).lower() not in ("ready", "ok", "healthy", "online", "running")):
                    result["phase"] = "starting" if remote["owned"] else "external"
        return result, health

    def _refresh_vla_service(self, url):
        with self.lock:
            if (self._service_operation or self._preview_busy or self.vla.status()["running"]
                    or not self.vla_connection["connected"] or self.vla_connection["url"] != url):
                return
            sequence = self._connection_sequence
            old = self.vla_service
        model = managed_model(url)
        try:
            result, health = self._read_vla_service(url, model, service_command("status", model))
        except ControlError as exc:
            result = {"url": url, "model_name": model, "phase": "error", "error": str(exc),
                      "owned": bool(old and old["url"] == url and old["owned"])}
            health = None
        with self.lock:
            if (sequence == self._connection_sequence and not self._service_operation and not self._preview_busy
                    and not self.vla.status()["running"] and old is self.vla_service):
                self.vla_service = result
                self.vla_probe_result = health
                if health is None:
                    self.vla_preview_result = None

    def _manage_vla_service(self, action, payload):
        url = validate_server_url(payload.get("server_url") or self.vla_config["server_url"])
        model = payload.get("model_name")
        if not model or managed_model(url) != model:
            raise ControlError("该地址和模型未配置远端启停")
        with self.lock:
            self._require_vla_connection(url)
            if self._service_operation or self._preview_busy or self.vla.status()["running"]:
                raise ControlError("请先停止机械臂运行并等待当前推理结束")
            previous = self.vla_service or {}
            self._service_operation = True
            self._probe_sequence += 1
            self.vla_probe_result = self.vla_preview_result = None
            self.last_error = None
            self.vla_service = {"url": url, "model_name": model, "owned": previous.get("owned", False),
                                "phase": "starting" if action == "start" else "stopping", "error": None}
        result = dict(self.vla_service)
        health = None
        try:
            gpu_uuid = payload.get("gpu_uuid") if action == "start" else None
            remote = service_command(action, model, gpu_uuid) if gpu_uuid is not None else service_command(action, model)
            result, health = self._read_vla_service(url, model, remote)
        except ControlError as exc:
            result.update(phase="error", error=str(exc))
        finally:
            with self.lock:
                self.vla_service = result
                self.vla_probe_result = health
                self._service_operation = False
        return self.status()

    def vla_gpus(self):
        with self.lock:
            link = self.vla_connection.copy()
        model = managed_model(link["url"]) if link["connected"] else None
        if not model:
            raise ControlError("请先连接可管理的推理服务器")
        return {"url": link["url"], "model_name": model, **service_command("gpus", model)}

    def _require_probe(self, cfg):
        probe = self.vla_probe_result or {}
        info = probe.get("info") or {}
        if (not probe.get("ok") or probe.get("url") != cfg["server_url"]
                or time.monotonic() - probe.get("checked_at", 0) >= PROBE_VALID_SECONDS):
            raise ControlError("请重新检测所选模型的推理服务")
        if info.get("model") != cfg["model_name"]:
            raise ControlError("服务端加载的模型与所选模型不符")
        if (info.get("ok") is False or info.get("ready") is False or info.get("error")
                or str(info.get("status", "ready")).lower() not in ("ready", "ok", "healthy", "online", "running")):
            raise ControlError("推理服务尚未就绪")

    def _policy_preview(self, payload):
        with self.lock:
            if self._service_operation or self._preview_busy or self.vla.status()["running"]:
                raise ControlError("推理请求正在进行")
            self.vla_preview_result = None
            self.last_error = None
            if self.pulse_process or self.recording or (self.trial_result or {}).get("state") == "running":
                raise ControlError("请先结束当前测试或录制")
            cfg = validate_vla_config({**self.vla_config, **payload.get("config", {}), "go_home_first": False})
            if payload.get("require_connection"):
                self._require_vla_connection(cfg["server_url"])
            self._require_probe(cfg)
            _, joints, _, front, wrist = self.vla.start_observation(cfg, self.control, self.cameras)
            preview = {key: cfg[key] for key in ("model_name", "server_url", "task")}
            preview.update(phase="pending", error=None, checked_at=time.monotonic(), config=cfg)
            self.vla_preview_result = preview
            self._preview_busy = True
        try:
            result = self.vla.client.predict(cfg, joints, front[0], wrist[0], reset=True)
            with self.lock:
                if self.vla_preview_result is not preview:
                    raise ControlError("准备状态已改变，请重新试推理")
                if payload.get("require_connection"):
                    self._require_vla_connection(cfg["server_url"])
                self._require_probe(cfg)
                if result.get("model") and result["model"] != cfg["model_name"]:
                    raise ControlError("推理响应的模型与所选模型不符")
                _, current, _, _, _ = self.vla.start_observation(cfg, self.control, self.cameras)
                clamp_and_validate_action(result["actions"][0], current, cfg, check_initial_jump=True)
                preview.update(phase="ready", checked_at=time.monotonic(), steps=len(result["actions"]),
                               **request_timing(result))
        except Exception as exc:
            with self.lock:
                preview.update(phase="error", error=str(exc))
            raise
        finally:
            with self.lock:
                self._preview_busy = False
        return self.status()

    def _prepare_recording_replay(self, kind, identity, start_time, end_time):
        if kind not in ("rollout", "episode") or not isinstance(identity, str) or not identity:
            raise ControlError("仅支持回放实机推理记录或示教采集片段")
        if (type(start_time) not in (int, float) or type(end_time) not in (int, float)
                or not math.isfinite(start_time) or not math.isfinite(end_time)):
            raise ControlError("起始时间与终止时间必须是有限数值")
        start_t, end_t = float(start_time), float(end_time)
        if start_t < 0.0 or end_t <= start_t:
            raise ControlError("终止时间必须大于起始时间，且起始时间不能小于 0")

        if kind == "rollout":
            try:
                entry, directory, log_path = MonitorRecordings(self.root, self.store)._entry("rollout", identity)
            except ValueError as exc:
                raise ControlError(str(exc)) from exc
            marker = directory / "recording.json"
            if not marker.is_file():
                marker = directory / "pending.json"
            info = json.loads(marker.read_text(encoding="utf-8"))
            if bool(info.get("simulation")) != (self.mode == "mock"):
                raise ControlError("模拟记录与实机模式不能混用")
            with log_path.open(encoding="utf-8") as handle:
                rows = [json.loads(line) for line in handle if line.strip() and line.endswith("\n")]
            if not rows:
                raise ControlError("所选记录没有可读帧")
            origin = rows[0]["time"]
            selected = [
                row for row in rows
                if row.get("command") is not None
                and start_t - 1e-6 <= (row["time"] - origin) <= end_t + 1e-6
            ]
            segment = [finite_vector(row["command"], 7) for row in selected]
            title = entry["title"]
        else:
            episode = self.store.get(identity)
            if (episode.get("status") != "finished" or episode.get("fps") != 30
                    or bool(episode.get("simulation")) != (self.mode == "mock")):
                raise ControlError("回放示教片段需要与当前模式匹配的已完成 30 Hz 片段")
            rows = self.store.read_frames(identity)
            selected = [
                row for row in rows
                if row.get("feedback_valid")
                and start_t - 1e-6 <= row["timestamp"] <= end_t + 1e-6
            ]
            if episode.get("collection_kind") == "teaching":
                segment = [finite_vector(list(row["state"][:6]) + [float(row["gripper_target"])], 7) for row in selected]
            else:
                segment = [
                    finite_vector(row["action"], 7) if row.get("action")
                    else finite_vector(list(row["state"][:6]) + [float(row["gripper_target"])], 7)
                    for row in selected
                ]
            title = episode.get("task") or identity

        if len(segment) < 2:
            raise ControlError("选定时间区间内没有足够的可回放指令帧")

        snap = self.control.snapshot()
        if not snap.get("connected"):
            raise ControlError("请先连接机械臂设备")
        if not snap.get("powered") or snap.get("state") != "hold" or not snap.get("feedback_valid"):
            raise ControlError("请先使能机械臂并进入保持状态，再开始回放")
        cur = finite_vector(snap.get("joints"), 7)
        cur_clamped = [max(lo, min(hi, val)) for val, (lo, hi) in zip(cur[:6], JOINT_LIMITS)]
        start_pose6 = [max(lo, min(hi, val)) for val, (lo, hi) in zip(segment[0][:6], JOINT_LIMITS)]
        start_grip = max(0.0, min(1.0, float(segment[0][6])))
        max_arm_diff = max(abs(b - a) for a, b in zip(cur_clamped, start_pose6))
        grip_diff = abs(start_grip - cur[6])

        if max_arm_diff > 0.015 or grip_diff > 0.05:
            ramp_s = max(1.5, min(15.0, max_arm_diff / 0.25))
            ramp_steps = max(1, int(round(ramp_s * 30)))
            settle_steps = 15
            approach = []
            for idx in range(ramp_steps + settle_steps + 1):
                u = min(1.0, idx / ramp_steps)
                s = 0.5 * (1.0 - math.cos(math.pi * u))
                pose6 = [a + s * (b - a) for a, b in zip(cur_clamped, start_pose6)]
                grip_v = max(0.0, min(1.0, cur[6] + s * (start_grip - cur[6])))
                approach.append(pose6 + [grip_v])
        else:
            approach = [list(cur_clamped) + [max(0.0, min(1.0, float(cur[6])))]]

        actions = approach + segment
        if len(actions) > 10000:
            raise ControlError("回放总步数超过单次上限 (10000 步)，请缩短时间区间")
        return actions, title, start_t, end_t, cur, f"{kind}:{identity}"

    def command(self, action, **payload):
        if action in ("vla_service_start", "vla_service_stop"):
            return self._manage_vla_service(action.removeprefix("vla_service_"), payload)
        if action == "vla_connect":
            url = validate_server_url(payload.get("server_url") or self.vla_config["server_url"])
            return self._connect_vla(url)
        if action in ("vla_probe", "vla_preview", "vla_start") and payload.get("require_connection"):
            config = payload.get("config")
            source = config if action != "vla_probe" and isinstance(config, dict) else payload
            url = validate_server_url(source.get("server_url") or self.vla_config["server_url"])
            self._verify_vla_connection(url)
        if action == "vla_probe":
            # A slow tunnel must not block heartbeats or a stop command.
            with self.lock:
                self.last_error = None
                if self._service_operation or self.vla.status()["running"]:
                    raise ControlError("请先停止推理再检测服务")
                checked_url = validate_server_url(payload.get("server_url") or self.vla_config["server_url"])
                if payload.get("require_connection"):
                    self._require_vla_connection(checked_url)
                timeout = min(2.0, float(self.vla_config["request_timeout_s"]))
                self._probe_sequence += 1
                sequence = self._probe_sequence
            try:
                sent = time.perf_counter()
                info = self.vla.client.health(checked_url, timeout=timeout)
                result = {"ok": True, "info": info, "roundtrip_ms": round((time.perf_counter() - sent) * 1000, 1)}
            except ControlError as exc:
                result = {"ok": False, "error": str(exc)}
            with self.lock:
                if sequence == self._probe_sequence:
                    self.vla_probe_result = dict(result, url=checked_url, checked_at=time.monotonic())
            if not result["ok"]:
                raise ControlError(result["error"])
            return self.status()
        if action == "vla_preview":
            return self._policy_preview(payload)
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
                self.vla_preview_result = None
                self.last_error = None
                if self.pulse_process:
                    raise ControlError("请等待重力补偿测试结束")
                if self.vla.status()["running"]:
                    if self.vla.status().get("control_mode") == "manual":
                        self.last_heartbeat = time.monotonic()
                        self.vla.manual_cartesian({"mode": "gripper", "gripper": payload.get("value")})
                        return self.status()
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
                    if self.vla.status().get("control_mode") == "manual":
                        self.last_heartbeat = time.monotonic()
                        self.vla.manual_cartesian({"mode": "gripper", "gripper": payload.get("value")})
                        return self.status()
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
            if action in ("connect", "disconnect", "enable", "disarm", "teach", "hold", "vla_configure",
                          "vla_stop", "replay", "record_start", "mock_pose", "demo", "gripper_config",
                          "configure", "front_exposure"):
                self.vla_preview_result = None
            if self.pulse_process:
                if action == "hold":
                    self.pulse_process.stdin.close()
                    self.pulse_message = "正在停止并核实失能"
                    return self.status()
                raise ControlError("请等待重力补偿测试结束")
            if self.vla.status()["running"] and action not in (
                "hold", "vla_stop", "vla_takeover", "vla_manual_cartesian", "vla_resume"
            ):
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
            if preview_active and action in ("connect", "demo"):
                raise ControlError("请先关闭相机预览")
            if action == "connect":
                if self.recording:
                    raise ControlError("当前片段尚未结束，不能重连或切换数据来源")
                if self.control.snapshot().get("connected"):
                    raise ControlError("设备已连接，请先断开再切换模式")
                mode = payload.get("mode", "mock")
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
                if self.control.snapshot().get("powered"):
                    raise ControlError("请停止并保持，支撑机械臂后先失能，再断开设备")
                self.control.disconnect()
                self.control.close()
                self.cameras.close()
            elif action == "enable":
                snapshot = self.control.snapshot()
                if not snapshot.get("connected"):
                    raise ControlError("请先连接机械臂设备")
                if snapshot.get("powered") or snapshot.get("state") not in ("idle", "hold"):
                    raise ControlError("当前状态不能使能")
                if not snapshot.get("feedback_valid"):
                    raise ControlError(snapshot.get("error") or "请先确认关节反馈正常")
                self.control.enable()
                self.last_heartbeat = time.monotonic()
            elif action == "disarm":
                if payload.get("supported") is not True:
                    raise ControlError("请确认机械臂已得到支撑")
                snapshot = self.control.snapshot()
                if self.recording or not snapshot.get("connected") or not snapshot.get("powered") or snapshot.get("state") not in ("hold", "fault"):
                    raise ControlError("请先停止并保持，再失能")
                self.control.disarm(supported=True)
            elif action == "teach":
                snapshot = self.control.snapshot()
                if payload.get("require_hold") and not (
                    snapshot.get("connected") and snapshot.get("powered") and snapshot.get("feedback_valid")
                    and snapshot.get("state") == "hold" and not snapshot.get("error")
                ):
                    raise ControlError("进入重力补偿前，请先使能并确认机械臂保持、反馈有效")
                if self.recording or snapshot.get("state") in ("replaying", "policy"):
                    raise ControlError("请先停止当前录制、回放或 VLA 执行")
                if self.mode == "hardware" and (not snapshot.get("connected") or not snapshot.get("powered")):
                    raise ControlError("请连接机械臂并先使能")
                self.control.teach()
                self.last_heartbeat = time.monotonic()
            elif action == "hold":
                if self.vla.status()["running"]:
                    self.vla.stop()
                elif self.control.snapshot().get("connected"):
                    self.control.hold()
                self._finish_recording()
            elif action == "vla_configure":
                if self.vla.status()["running"]:
                    raise ControlError("请停止当前策略后再保存执行参数")
                source = payload.get("config") if isinstance(payload.get("config"), dict) else payload
                cfg = validate_vla_config({**self.vla_config, **source, "go_home_first": False})
                self.vla_config = cfg
                self._save_settings()
            elif action == "baseline_start":
                if (self.recording or self.joint_monitor.snapshot()["active"]
                        or (self.trial_result or {}).get("state") == "running"
                        or self._service_operation or self._preview_busy):
                    raise ControlError("请先结束录制、读数预览和试推理")
                episode = self.store.get(payload.get("id"))
                if (episode.get("status") != "finished" or episode.get("collection_kind") != "teaching"
                        or episode.get("fps") != 30 or episode.get("simulation") != (self.mode == "mock")):
                    raise ControlError("固定轨迹需要与当前模式匹配的已完成 30 Hz 示教片段")
                seconds = payload.get("seconds")
                if type(seconds) not in (float, int) or not 0 < seconds <= min(300, episode["duration"]):
                    raise ControlError("固定轨迹时长无效")
                frames = [row for row in self.store.read_frames(episode["id"]) if row["timestamp"] <= seconds]
                if len(frames) < 2 or any(
                    not row.get("feedback_valid") or abs(row["timestamp"] - index / 30) > 0.001
                    for index, row in enumerate(frames)
                ) or seconds - frames[-1]["timestamp"] >= 1 / 30 + 0.001:
                    raise ControlError("选定示教区间的序列或关节反馈不完整")
                actions = [list(row["state"][:6]) + [row["gripper_target"]] for row in frames]
                cfg = {**self.vla_config, "task": f"固定轨迹 · {episode['task']} · {seconds:g} s",
                       "fixed_initial_state": frames[0]["state"]}
                rate = payload.get("replay_hz", 30)
                if type(rate) is not int or rate not in (5, 30):
                    raise ControlError("固定轨迹支持 5 或 30 Hz")
                if rate == 5:
                    actions = actions[::6]
                    cfg.update(control_hz=5, fixed_replay_rate_override=True,
                               max_step_delta=min(0.25, cfg["max_step_delta"] * 6))
                if "velocity_enabled" in payload:
                    cfg["policy_velocity_enabled"] = payload["velocity_enabled"]
                if "gain_scale" in payload:
                    cfg["fixed_gain_scale"] = payload["gain_scale"]
                self.vla_preview_result = None
                self.last_heartbeat = time.monotonic()
                self.vla.start(cfg, self.control, self.cameras,
                               fixed_actions=actions, source_episode=episode["id"])
            elif action == "replay_recording_start":
                if (self.recording or self.joint_monitor.snapshot()["active"]
                        or (self.trial_result or {}).get("state") == "running"
                        or self._service_operation or self._preview_busy):
                    raise ControlError("请先结束录制、读数预览和试推理")
                actions, title, start_t, end_t, cur_joints, source_tag = self._prepare_recording_replay(
                    payload.get("kind"),
                    payload.get("id"),
                    payload.get("start_time"),
                    payload.get("end_time"),
                )
                cfg = {
                    **self.vla_config,
                    "task": f"指令回放 · {title} · {start_t:g}–{end_t:g} s",
                    "fixed_initial_state": cur_joints,
                }
                self.vla_preview_result = None
                self.last_heartbeat = time.monotonic()
                self.vla.start(cfg, self.control, self.cameras,
                               fixed_actions=actions, source_episode=source_tag)
            elif action == "vla_start":
                if (self.recording or self.joint_monitor.snapshot()["active"]
                        or (self.trial_result or {}).get("state") == "running"
                        or (self.cameras.active and not self.control.snapshot().get("connected"))):
                    raise ControlError("请先结束当前录制、试采或预览，再启动 VLA 策略")
                override = payload.get("config") if isinstance(payload.get("config"), dict) else {
                    k: v for k, v in payload.items() if k in DEFAULT_VLA_CONFIG
                }
                cfg = validate_vla_config({**self.vla_config, **override, "go_home_first": False})
                if payload.get("require_connection"):
                    self._require_vla_connection(cfg["server_url"])
                if payload.get("require_probe"):
                    self._require_probe(cfg)
                if self._service_operation or self._preview_busy:
                    raise ControlError("等待当前试推理结束")
                if payload.get("require_preview"):
                    preview = self.vla_preview_result
                    if (not preview or preview["phase"] != "ready" or preview["config"] != cfg
                            or time.monotonic() - preview["checked_at"] >= PROBE_VALID_SECONDS):
                        raise ControlError("请按当前模型、任务和姿态重新试推理")
                self.vla_preview_result = None
                self.vla_config = cfg
                self._save_settings()
                self.last_heartbeat = time.monotonic()
                self.vla.start(cfg, self.control, self.cameras)
            elif action == "vla_stop":
                self.vla.stop()
            elif action == "vla_takeover":
                self.last_heartbeat = time.monotonic()
                self.vla.takeover()
            elif action == "vla_manual_cartesian":
                self.last_heartbeat = time.monotonic()
                self.vla.manual_cartesian(payload)
            elif action == "vla_resume":
                self.last_heartbeat = time.monotonic()
                self.vla.resume_policy()
            elif action == "clear_error":
                snapshot = self.control.snapshot()
                if snapshot.get("powered"):
                    raise ControlError("请先结束使能，再清除报错")
                if snapshot.get("state") == "fault":
                    process = getattr(self.control, "process", None)
                    if snapshot.get("connected") or (process and process.poll() is None):
                        raise ControlError("请先断开故障设备，再清除报错")
                    log = getattr(self.control, "log_file", None)
                    if log is not None:
                        log.close()
                    self.control = MockControl()
                    self.mode = "mock"
                    self._reported_fault = None
                self.vla.clear_error()
                if self.vla_probe_result and not self.vla_probe_result["ok"]:
                    self.vla_probe_result = None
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
            preview = self.vla_preview_result
            if preview:
                preview = {k: v for k, v in preview.items() if k != "config"}
                preview["fresh"] = (preview["phase"] == "ready" and
                                    time.monotonic() - preview["checked_at"] < PROBE_VALID_SECONDS)
            vla_config = dict(self.vla_config)
            vla_probe_result = self.vla_probe_result
            vla_connection = self.vla_connection.copy()
            vla_service = self.vla_service
            if vla_probe_result:
                vla_probe_result = dict(vla_probe_result, fresh=time.monotonic() - vla_probe_result["checked_at"] < PROBE_VALID_SECONDS)
        snapshot = control.snapshot()
        pose_error = None
        if snapshot.get("feedback_valid") and snapshot.get("state") == "hold":
            try:
                initial_target(snapshot.get("joints"), vla_config)
            except ControlError as exc:
                pose_error = str(exc)
        stamp = snapshot.get("sample_timestamp")
        if snapshot.get("feedback_valid") and isinstance(stamp, (int, float)):
            snapshot["feedback_age_ms"] = round(max(0, time.monotonic() - stamp) * 1000, 1)
        ee_pose = None
        if snapshot.get("connected") and snapshot.get("feedback_valid"):
            try:
                jvec = finite_vector(snapshot.get("joints"), 7)
                ee_pose = pose_dict_from_joints(jvec[:6], jvec[6])
            except (ValueError, ControlError):
                ee_pose = None
        hardware = hardware_preflight(self.hardware_config_path, self.allow_hardware)
        if self.native_config:
            hardware = {"ready": True, "missing": [], "backend": "dmcan"}
        hardware.pop("config", None)
        return {**snapshot, "ee_pose": ee_pose, "mode": mode, "recording": recording,
                "joint_preview": self.joint_monitor.snapshot(),
                "capture_test": trial_result, "vla_preview": preview,
                "gravity_pulse": {"enabled": self.allow_hardware, "running": pulse_running,
                                  "message": pulse_message},
                "camera_preview": self.cameras.active and self.cameras.mode == "hardware" and not snapshot.get("connected"),
                "cameras": self.cameras.status(), "camera_config": camera_config,
                "gripper_config": gripper_config,
                "front_exposure": self.cameras.front_exposure,
                "episodes_count": self.store.count(), "notices": notices,
                "hardware": hardware, "last_error": last_error,
                "export_result": export_result, "record_fps": record_fps, "task": task,
                "vla_config": vla_config, "vla_pose_error": pose_error, "vla": self.vla.status(),
                "vla_probe": vla_probe_result, "vla_connection": vla_connection,
                "vla_service": vla_service}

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
        if self._connection_thread:
            self._connection_thread.join(timeout=6)
        if self.thread:
            self.thread.join(timeout=2)
        with self.lock:
            self.vla.stop()
        self._abort_recording("服务结束，录制未正常完成")
        self.vla.drain_recordings()
        self._stop_writer()
        with self.lock:
            self.control.close()
            self.joint_monitor.stop()
            self.cameras.close()
