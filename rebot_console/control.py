"""Control adapters. No motor modules are imported by the web process."""
from __future__ import annotations

import json
import math
import os
import subprocess
import threading
import time
from pathlib import Path


class ControlError(ValueError):
    pass


JOINT_LIMITS = [(-2.53, 2.53), (-2.96, 0), (-3.49, 0),
                (-1.39, 1.57), (-1.57, 1.57), (-2.27, 2.27)]


def finite_vector(values, length=7):
    if not isinstance(values, (list, tuple)) or len(values) != length:
        raise ControlError(f"需要 {length} 个数值")
    if any(isinstance(v, bool) or not isinstance(v, (float, int)) or not math.isfinite(v) for v in values):
        raise ControlError("数值必须有限，不能包含空值、NaN 或无穷大")
    return [float(v) for v in values]


def validate_pose(values):
    values = finite_vector(values)
    if any(not lo <= v <= hi for v, (lo, hi) in zip(values[:6], JOINT_LIMITS)):
        raise ControlError("关节目标超出工作范围")
    if not 0 <= values[6] <= 1:
        raise ControlError("夹爪开度需要在 0 到 1 之间")
    return values


def validate_replay(frames):
    if not isinstance(frames, list) or len(frames) < 2:
        raise ControlError("回放至少需要两帧有效数据")
    previous = -1.0
    for frame in frames:
        timestamp = frame.get("timestamp")
        if not isinstance(timestamp, (int, float)) or not math.isfinite(timestamp) or timestamp <= previous:
            raise ControlError("轨迹时间戳不连续或顺序错误")
        if frame.get("feedback_valid") is False:
            raise ControlError("轨迹包含无效反馈")
        validate_pose(frame.get("state"))
        validate_pose(frame.get("action"))
        previous = timestamp
    if previous > 300:
        raise ControlError("单次回放不能超过 300 秒")


class MockControl:
    """Explicit software simulator. It never opens a serial device."""
    def __init__(self):
        self.connected = False
        self.state = "disconnected"
        self.joints = [0, -0.7, -1.0, 0, 0.2, 0, 1]
        self.gripper_target = 1.0
        self.started = time.monotonic()
        self.animation = None
        self.replay_frames = None
        self.replay_done = False

    def connect(self):
        self.connected = True
        self.state = "hold"

    def _connected(self):
        if not self.connected:
            raise ControlError("请先连接设备")

    def teach(self):
        self._connected()
        self.state = "teaching"

    def hold(self):
        self._connected()
        self.state = "hold"
        self.animation = None
        self.replay_frames = None

    def disconnect(self):
        self.connected = False
        self.state = "disconnected"
        self.animation = None
        self.replay_frames = None

    def set_pose(self, values):
        self._connected()
        values = finite_vector(values, 6)
        self.joints = validate_pose(values + [self.gripper_target])

    def gripper(self, value):
        self._connected()
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not 0 <= value <= 1:
            raise ControlError("夹爪开度需要在 0 到 1 之间")
        self.gripper_target = float(value)
        self.joints[6] = self.gripper_target

    def demo(self):
        self.teach()
        self.animation = time.monotonic()

    def replay(self, frames):
        self._connected()
        validate_replay(frames)
        self.animation = None
        self.replay_frames = frames
        self.started = time.monotonic()
        self.replay_done = False
        self.state = "replaying"

    def snapshot(self):
        now = time.monotonic()
        if self.animation is not None:
            t = now - self.animation
            self.joints[:6] = [0.18 * math.sin(t), -0.7 + 0.12 * math.sin(t),
                               -1.0 + 0.15 * math.sin(t * .7), .08 * math.sin(t), .2, 0]
            self.gripper_target = 0.0 if 2 < t % 8 < 5 else 1.0
            self.joints[6] = self.gripper_target
        if self.replay_frames is not None:
            elapsed = now - self.started
            frames = self.replay_frames
            index = next((i for i, f in enumerate(frames) if f["timestamp"] > elapsed), len(frames))
            if index == len(frames):
                self.joints = list(frames[-1]["action"])
                self.replay_frames = None
                self.state = "hold"
                self.replay_done = True
            else:
                left = frames[max(0, index - 1)]
                right = frames[index]
                fraction = max(0, min(1, (elapsed - left["timestamp"]) / max(.001, right["timestamp"] - left["timestamp"])))
                self.joints = [a + (b - a) * fraction for a, b in zip(left["action"], right["action"])]
            self.gripper_target = self.joints[6]
        return {"connected": self.connected, "state": self.state, "joints": list(self.joints),
                "action": list(self.joints), "gripper_target": self.gripper_target,
                "feedback_valid": self.connected, "control_hz": 20, "powered": False,
                "replay_done": self.replay_done}

    def heartbeat(self):
        pass

    def close(self):
        self.disconnect()


def hardware_preflight(config_path, allow_hardware=False):
    missing = []
    config = {}
    if not allow_hardware:
        missing.append("服务未以 --allow-hardware 开启实机功能")
    if not config_path or not Path(config_path).is_file():
        missing.append("尚未提供实机配置文件")
    else:
        try:
            config = json.loads(Path(config_path).read_text(encoding="utf-8"))
            for key, label in [("sdk_python", "独立控制 Python"), ("sdk_root", "官方 SDK 源码")]:
                if not config.get(key) or not Path(config[key]).exists():
                    missing.append(f"缺少{label}")
            if config.get("hardware_verified") is not True:
                missing.append("机械臂尚未完成实机验收")
            if config.get("calibration_confirmed") is not True:
                missing.append("尚未确认零位、方向和夹爪端点标定")
            if (config.get("feedback_timestamp") or {}).get("verified") is not True:
                missing.append("MotorBridge 反馈新鲜度接口未验证；当前版本无公开时间戳，禁止实机使能")
        except (ValueError, OSError):
            missing.append("实机配置文件格式无效")
    return {"ready": not missing, "missing": missing, "config": config}


class HardwareControl:
    """JSONL bridge to an independently supervised SDK process."""
    def __init__(self, config_path):
        self.config_path = Path(config_path).resolve()
        self.config = json.loads(self.config_path.read_text(encoding="utf-8"))
        self.process = None
        self.current = {"connected": False, "state": "disconnected", "joints": [0] * 7,
                        "action": None, "feedback_valid": False, "powered": False,
                        "gripper_target": 1., "control_hz": 0}
        self.pending = {}
        self.lock = threading.RLock()
        self.counter = 0
        self.error = None
        self.snapshot_received = 0.0

    def _read(self):
        try:
            for line in self.process.stdout:
                try:
                    message = json.loads(line)
                except ValueError:
                    continue
                with self.lock:
                    if isinstance(message.get("snapshot"), dict):
                        self.current.update(message["snapshot"])
                        self.snapshot_received = time.monotonic()
                    pending = self.pending.get(message.get("id"))
                    if pending:
                        pending["reply"] = message
                        pending["event"].set()
        finally:
            with self.lock:
                self.current.update(connected=False, feedback_valid=False, state="fault")
                self.error = "控制进程已退出；请检查 Nano 控制日志和机械臂状态"
                for pending in self.pending.values():
                    pending["event"].set()

    def _rpc(self, action, **payload):
        with self.lock:
            if not self.process or self.process.poll() is not None:
                raise ControlError(self.error or "控制进程未启动")
            self.counter += 1
            request_id = self.counter
            pending = {"event": threading.Event(), "reply": None}
            self.pending[request_id] = pending
            try:
                self.process.stdin.write(json.dumps({"id": request_id, "action": action, **payload}) + "\n")
                self.process.stdin.flush()
            except (OSError, BrokenPipeError) as exc:
                self.pending.pop(request_id, None)
                raise ControlError("控制进程连接中断") from exc
        if not pending["event"].wait(10):
            with self.lock:
                self.pending.pop(request_id, None)
            raise ControlError("控制进程响应超时；不能确认指令已执行")
        with self.lock:
            reply = pending["reply"]
            self.pending.pop(request_id, None)
        if not reply or not reply.get("ok"):
            raise ControlError((reply or {}).get("error") or self.error or "控制指令失败")
        return reply

    def connect(self):
        env = os.environ.copy()
        package_root = str(Path(__file__).resolve().parent.parent)
        env["PYTHONPATH"] = os.pathsep.join(filter(None, [package_root, self.config.get("sdk_root"), env.get("PYTHONPATH")]))
        log = self.config_path.parent / "sdk-worker.log"
        self.log_file = log.open("a", encoding="utf-8")
        self.process = subprocess.Popen([self.config["sdk_python"], "-m", "rebot_console.sdk_worker",
                                         "--config", str(self.config_path)], stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, stderr=self.log_file, text=True,
                                        encoding="utf-8", bufsize=1, env=env)
        threading.Thread(target=self._read, daemon=True).start()
        self._rpc("connect")
        self.current["connected"] = True

    def snapshot(self):
        with self.lock:
            result = dict(self.current)
            if result.get("connected") and time.monotonic() - self.snapshot_received > .1:
                result.update(feedback_valid=False, error="控制状态已过期")
            return result

    def teach(self):
        self._rpc("teach")

    def hold(self):
        self._rpc("hold")

    def gripper(self, value):
        self._rpc("gripper", value=value)

    def heartbeat(self):
        self._rpc("heartbeat")

    def replay(self, frames):
        validate_replay(frames)
        self._rpc("replay_start", frames=frames, speed=1.)

    def disconnect(self):
        self._rpc("disconnect")

    def close(self):
        if not self.process:
            return
        if self.current.get("powered"):
            try:
                self._rpc("hold")
            except ControlError:
                pass
            return  # Never terminate an energized worker to clean up a web app.
        try:
            self._rpc("shutdown")
        finally:
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.terminate()
            self.log_file.close()
