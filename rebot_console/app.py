"""Session state, recording and command arbitration for the teaching console."""
from __future__ import annotations

import json
import threading
import time
from pathlib import Path

from .cameras import CameraHub, FPS
from .devices import validate_camera_config
from .joint_monitor import JointMonitor
from .capture_trial import capture_trial
from .control import ControlError, HardwareControl, MockControl, finite_vector, hardware_preflight
from .storage import EpisodeStore


DEFAULT_TASK = "Pick up the red block and place it in the tray."


class ConsoleApp:
    def __init__(self, data_dir, hardware_config_path=None, allow_hardware=False, run_background=True):
        self.root = Path(data_dir).resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.store = EpisodeStore(self.root / "episodes")
        self.hardware_config_path = hardware_config_path
        self.allow_hardware = allow_hardware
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
        self.notices = []
        self.task = DEFAULT_TASK
        self.camera_config = {}
        self._demo_deadline = None
        self.lock = threading.RLock()
        self.stop = threading.Event()
        self.thread = None
        settings = self.root / "settings.json"
        if settings.is_file():
            try:
                saved = json.loads(settings.read_text(encoding="utf-8"))
                self.task = saved.get("task") or DEFAULT_TASK
                self.camera_config = saved.get("cameras") or {}
            except (ValueError, OSError):
                self.notices.append("设置文件无法读取，已使用默认值")
        if run_background:
            self.thread = threading.Thread(target=self._run, daemon=True, name="rebot-recorder")
            self.thread.start()

    def _run(self):
        deadline = time.monotonic()
        while not self.stop.is_set():
            try:
                self.tick()
            except Exception as exc:
                with self.lock:
                    self.last_error = f"录制已停止：{exc}"
                    self._abort_recording(str(exc))
                    try:
                        if self.control.snapshot().get("connected"):
                            self.control.hold()
                    except Exception:
                        pass
            deadline += 1 / self.record_fps
            now = time.monotonic()
            if deadline < now - .1:
                deadline = now
            self.stop.wait(max(0, deadline - now))

    def _finish_recording(self):
        if self.recording:
            recording = self.recording
            self.recording = None
            self._demo_deadline = None
            return self.store.finish(recording["id"], success=None)

    def _abort_recording(self, reason):
        if self.recording:
            recording = self.recording
            self.recording = None
            self._demo_deadline = None
            self.store.mark_interrupted(recording["id"], reason)

    def tick(self):
        with self.lock:
            snapshot = self.control.snapshot()
            if self.recording and (not snapshot.get("connected") or snapshot.get("state") == "fault" or snapshot.get("error")):
                self._abort_recording(snapshot.get("error") or "控制器故障或已断开")
                self.last_error = "控制器异常，当前片段已标记中断，不可导出"
                return
            if snapshot.get("connected") and snapshot.get("state") in ("teaching", "replaying"):
                if time.monotonic() - self.last_heartbeat > 3:
                    self.control.hold()
                    self._abort_recording("浏览器连接超时，已停止并保持；此段需重新采集")
                    self.last_error = "浏览器连接超时，已切换保持"
                    return
            if self.recording and not snapshot.get("feedback_valid"):
                self._abort_recording("关节反馈无效")
                self.last_error = "关节反馈无效，已终止本段录制"
                if snapshot.get("connected"):
                    self.control.hold()
                return
            if not self.recording:
                return
            if self._demo_deadline and time.monotonic() >= self._demo_deadline:
                self.control.hold()
                self._finish_recording()
                return
            if self.recording.get("auto_stop") and snapshot.get("state") != "replaying":
                self._finish_recording()
                return
            now = time.monotonic()
            recording = self.recording
            if self.mode == "hardware":
                sample_time = snapshot.get("sample_timestamp")
                if not isinstance(sample_time, (float, int)) or not 0 <= now - sample_time <= 1 / self.record_fps:
                    raise ControlError("关节采样已过期，不能与当前相机画面对齐")
            if recording["origin"] is None:
                recording["origin"] = now
            images, camera_timestamps = {}, {}
            for name in recording["camera_names"]:
                if self.mode == "hardware":
                    target = recording["origin"] + recording["frames"] / self.record_fps
                    last = recording["previous_capture"].get(name, 0)
                    result = self.cameras.record_frame(name, target, last)
                else:
                    result = self.cameras.frame(name, snapshot["joints"])
                if result is None:
                    raise ControlError(f"{name} 相机没有有效图像，录制已终止")
                payload, captured_at, _ = result
                if abs(captured_at - (sample_time if self.mode == "hardware" else now)) > 1 / self.record_fps:
                    raise ControlError(f"{name} 相机与关节时序相差超过一帧")
                images[name] = payload
                camera_timestamps[name] = captured_at - recording["origin"]
                recording["previous_capture"][name] = captured_at
            frame = {"timestamp": recording["frames"] / self.record_fps,
                     "source_timestamp": now - recording["origin"],
                     "state": snapshot["joints"],
                     "action": snapshot.get("action") or snapshot["joints"],
                     "gripper_target": snapshot["gripper_target"], "feedback_valid": True,
                     "mode": snapshot["state"], "camera_timestamps": camera_timestamps}
            if self.mode == "hardware":
                frame["action"] = finite_vector(snapshot.get("action"))
                frame["joint_timestamp"] = snapshot["sample_timestamp"] - recording["origin"]
                frame["motor_feedback_timestamp"] = snapshot.get("feedback_timestamp")
                frame["motor_feedback_clock"] = snapshot.get("feedback_timestamp_clock")
                if snapshot.get("requested_action") is not None:
                    frame["requested_action"] = finite_vector(snapshot["requested_action"])
            self.store.append(recording["id"], frame, images)
            recording["frames"] += 1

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
        episode_id = self.store.start(task, {"simulation": self.mode == "mock", "fps": self.record_fps,
                                           "source_demo_id": source_demo_id,
                                           "collection_kind": collection_kind,
                                           "camera_names": names,
                                           "units": "six_model_rad_gripper_0_closed_1_open"})
        self.recording = {"id": episode_id, "frames": 0, "started": time.monotonic(),
                          "origin": None, "camera_names": names, "previous_capture": {}, "auto_stop": auto_stop}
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
        with self.lock:
            if action == "heartbeat":
                self.last_heartbeat = time.monotonic()
                if self.mode == "hardware" and self.control.snapshot().get("connected"):
                    self.control.heartbeat()
                return self.status()
            self.last_error = None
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
                    if not preflight["ready"]:
                        raise ControlError("；".join(preflight["missing"]))
                    self.control = HardwareControl(self.hardware_config_path)
                else:
                    self.control = MockControl()
                try:
                    self.control.connect()
                except Exception:
                    self.control.close()
                    raise
                self.mode = mode
                self.last_heartbeat = time.monotonic()
                self.cameras.start(mode, self.camera_config)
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
                if self.recording or self.control.snapshot().get("state") == "replaying":
                    raise ControlError("请先停止当前录制或回放")
                self.control.teach()
                self.last_heartbeat = time.monotonic()
            elif action == "hold":
                if self.control.snapshot().get("connected"):
                    self.control.hold()
                self._finish_recording()
            elif action == "gripper":
                if self.control.snapshot().get("state") not in ("teaching", "hold"):
                    raise ControlError("当前模式不能手动控制夹爪")
                self.control.gripper(payload.get("value"))
            elif action == "record_start":
                self._start_recording(payload.get("task", self.task))
                self.last_heartbeat = time.monotonic()
            elif action == "mark_keyframe":
                if not self.recording or payload.get("episode_id") != self.recording["id"]:
                    raise ControlError("当前片段未在录制")
                self.recording["last_keyframe"] = self.store.mark_keyframe(self.recording["id"])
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
                if self.recording or self.control.snapshot().get("state") in ("teaching", "replaying"):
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
                (self.root / "settings.json").write_text(json.dumps({"task": task, "cameras": cameras}, ensure_ascii=False), encoding="utf-8")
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
            snapshot = self.control.snapshot()
            recording = None
            if self.recording:
                recording = {"id": self.recording["id"], "frames": self.recording["frames"],
                             "last_keyframe": self.recording.get("last_keyframe"),
                             "elapsed": round(time.monotonic() - self.recording["started"], 1)}
            hardware = hardware_preflight(self.hardware_config_path, self.allow_hardware)
            hardware.pop("config", None)
            return {**snapshot, "mode": self.mode, "recording": recording,
                    "joint_preview": self.joint_monitor.snapshot(),
                    "capture_test": self.trial_result,
                    "camera_preview": self.cameras.active and self.cameras.mode == "hardware" and not snapshot.get("connected"),
                    "cameras": self.cameras.status(), "camera_config": self.camera_config,
                    "episodes_count": len(self.store.list()), "notices": self.notices[-5:],
                    "hardware": hardware, "last_error": self.last_error,
                    "export_result": self.export_result, "record_fps": self.record_fps, "task": self.task}

    def _trial(self):
        try:
            path = capture_trial(self.root, self.cameras, self.joint_monitor)
            result = {"state": "done", "message": "试采已保存 · 300 帧", "path": str(path)}
        except Exception as exc:
            result = {"state": "error", "message": f"试采中断：{exc}"}
        with self.lock:
            self.trial_result = result

    def close(self):
        self.stop.set()
        if self.thread:
            self.thread.join(timeout=2)
        with self.lock:
            self._abort_recording("服务结束，录制未正常完成")
            self.control.close()
            self.joint_monitor.stop()
            self.cameras.close()
