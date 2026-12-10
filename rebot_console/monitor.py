"""Read-only footage and joint telemetry for the live monitor."""
from __future__ import annotations

import json
import math
import re
from bisect import bisect_left
from datetime import datetime, timezone
from functools import lru_cache

from .control import finite_vector


CAMERAS = ("front", "wrist")
ID_PATTERN = re.compile(r"[A-Za-z0-9_-]{1,100}")
RUN_PATTERN = re.compile(r"vla-[A-Za-z0-9-]+-\d{8}T\d{6}")
OPEN_RAD = math.radians(-325)


def _joint_angles(values, motor_gripper=False):
    try:
        angles = finite_vector(values, 7)
    except ValueError:
        return None
    if not motor_gripper:
        angles[-1] *= OPEN_RAD
    return angles


def _inside(directory, name):
    if not isinstance(name, str):
        return None
    path = (directory / name).resolve()
    return path if directory in path.parents and path.is_file() else None


def _frame(directory, time, values, images, motor_gripper=False, command=None, raw_command=None,
           control_source=None, step=None, indexed=False):
    # Our rollout writer indexes images after writing them. Verify the requested
    # path when serving it, avoiding two filesystem lookups per frame on load.
    if indexed:
        files = {name: images[name] for name in CAMERAS if isinstance(images.get(name), str)}
    else:
        files = {name: path for name in CAMERAS if (path := _inside(directory, images.get(name)))}
    return {
        "time": time,
        "joints": _joint_angles(values, motor_gripper),
        "command": _joint_angles(command),
        "raw_command": _joint_angles(raw_command),
        "control_source": control_source,
        "step": step,
        "images": files,
    }


def _load_predictions(directory):
    path = _inside(directory, "predictions.jsonl")
    if path is None:
        return {}
    predictions = {}
    try:
        with path.open(encoding="utf-8") as file:
            for line in file:
                if not line.strip() or not line.endswith("\n"):
                    continue
                row = json.loads(line)
                pid = row.get("prediction_id")
                actions = row.get("actions")
                if isinstance(pid, int) and isinstance(actions, list):
                    predictions[pid] = actions
    except (OSError, ValueError):
        return {}
    return predictions


@lru_cache(maxsize=8)
def _frames(kind, directory, log_path, log_stamp, pred_stamp=None):
    with log_path.open(encoding="utf-8") as file:
        # A process interrupted during a write may leave a torn final row.
        rows = [json.loads(line) for line in file if line.strip()
                and (kind != "rollout" or line.endswith("\n"))]
    frames = []
    if kind == "episode":
        for row in rows:
            values = row.get("state") if row.get("feedback_valid") else None
            frames.append(_frame(directory, row["timestamp"], values, row.get("images", {}), command=row.get("action")))
    elif kind == "capture":
        for row in rows:
            index = int(row["frame"])
            images = {camera: f"{camera}/{index:06d}.jpg" for camera in CAMERAS}
            frames.append(_frame(directory, row["target_monotonic"], row.get("joint_radians"), images, True))
    elif kind in ("recording", "rollout"):
        predictions = _load_predictions(directory) if kind == "rollout" else {}
        for row in rows:
            raw_action = row.get("raw_action")
            if raw_action is None and kind == "rollout":
                pid = row.get("prediction_id")
                idx = row.get("action_index")
                actions = predictions.get(pid)
                if isinstance(actions, list) and isinstance(idx, int) and 0 <= idx < len(actions):
                    raw_action = actions[idx]
            src = row.get("control_source")
            if src is None and kind == "rollout" and row.get("command") is not None:
                src = "policy"
            frame = _frame(directory, row["time"], row.get("joints"), row.get("images", {}),
                           motor_gripper=kind == "recording", command=row.get("command"),
                           raw_command=raw_action, control_source=src, step=row.get("step"),
                           indexed=kind == "rollout")
            measured = row.get("motor_gripper_rad")
            if frame["joints"] and type(measured) in (float, int) and math.isfinite(measured):
                frame["joints"][-1] = measured
            frames.append(frame)
    else:
        times = [row["elapsed_s"] for row in rows]
        photos = {int(path.name.split("-")[0][1:]) for path in directory.glob("t*-*.jpg")
                  if re.fullmatch(r"t\d{2,}-(front|wrist)\.jpg", path.name)}
        if not rows:
            return []
        for second in sorted(photos):
            index = min(bisect_left(times, second), len(rows) - 1)
            row = rows[index]
            images = {camera: f"t{second:02d}-{camera}.jpg" for camera in CAMERAS}
            frames.append(_frame(directory, times[index], row.get("joints") if row.get("feedback_valid", True) else None,
                                 images, command=row.get("last_action"), step=row.get("step")))
        if not frames or times[-1] > frames[-1]["time"]:
            images = {camera: f"after-{camera}.jpg" for camera in CAMERAS}
            row = rows[-1]
            frames.append(_frame(directory, times[-1], row.get("joints") if row.get("feedback_valid", True) else None,
                                 images, command=row.get("last_action"), step=row.get("step")))
    if frames:
        origin = frames[0]["time"]
        for frame in frames:
            frame["time"] -= origin
    return frames


class MonitorRecordings:
    def __init__(self, root, store):
        self.store = store
        self.sources = {
            "episode": (store.root, "meta.json", "frames.jsonl"),
            "capture": (root / "capture_tests", "capture.json", "frames.jsonl"),
            "recording": (root / "monitor_recordings", "recording.json", "frames.jsonl"),
            "rollout": (root / "vla_recordings", "recording.json", "frames.jsonl"),
            "run": (root / "diagnostics", "result.json", "telemetry.jsonl"),
        }

    def _entry(self, kind, identity):
        if kind not in self.sources or not ID_PATTERN.fullmatch(identity):
            raise ValueError("录像标识无效")
        if kind == "run" and not RUN_PATTERN.fullmatch(identity):
            raise ValueError("录像标识无效")
        root, marker_name, log_name = self.sources[kind]
        root = root.resolve()
        directory = (root / identity).resolve()
        if directory.parent != root:
            raise ValueError("录像目录无效")
        marker, log = _inside(directory, marker_name), _inside(directory, log_name)
        if kind == "rollout" and not marker:
            marker = _inside(directory, "pending.json")
        if marker is None or log is None:
            raise ValueError("录像不存在或仍在写入")
        info = json.loads(marker.read_text(encoding="utf-8"))
        count = info.get("frame_count", info.get("frames", 0))
        date = datetime.fromtimestamp(marker.stat().st_mtime, timezone.utc).isoformat()
        if kind == "episode":
            if info.get("simulation") is not False or info.get("status") == "recording" or not count:
                raise ValueError("录像尚未包含实机画面")
            title = info.get("task") or "实机录像"
            label = "实机采集"
            date = info.get("created_at") or date
        elif kind == "capture":
            if info.get("source") != "hardware" or not count:
                raise ValueError("没有实机试采录像")
            title, label = "双相机试采", "实机试采"
        elif kind == "rollout":
            title = info["task"]
            label = "模拟推理" if info.get("simulation") else "实机推理"
            date = info["created_at"]
        elif kind == "recording":
            if not count:
                raise ValueError("录像中没有可回放的画面")
            title, label = info.get("task") or "实机运行", "实机录像"
            date = info.get("created_at") or date
        else:
            if not any(directory.glob("t*-*.jpg")):
                raise ValueError("运行记录没有相机画面")
            title, label = "实机运行", "运行抽样"
        entry = {"kind": kind, "id": identity, "title": title, "label": label, "date": date}
        if kind == "rollout":
            entry.update(model=info.get("model"), phase=info.get("phase", "partial"), reason=info.get("reason"),
                         missing_images=info.get("missing_images", 0),
                         gripper_command_mode=info.get("gripper_command_mode"),
                         mode_segments=info.get("mode_segments", []),
                         mode_transitions=info.get("mode_transitions", []),
                         manual_frame_count=info.get("manual_frame_count", 0),
                         policy_frame_count=info.get("policy_frame_count", 0),
                         wait_frame_count=info.get("wait_frame_count", 0))
        return entry, directory, log

    def list(self):
        clips = []
        for kind, (root, _, _) in self.sources.items():
            if root.is_dir():
                for path in root.iterdir():
                    if path.is_dir():
                        try:
                            entry, _, _ = self._entry(kind, path.name)
                        except (OSError, ValueError):
                            continue
                        clips.append(entry)
        return sorted(clips, key=lambda clip: clip["date"], reverse=True)

    def _load(self, kind, identity):
        entry, directory, log = self._entry(kind, identity)
        stat = log.stat()
        pred = _inside(directory, "predictions.jsonl") if kind == "rollout" else None
        pred_stamp = (pred.stat().st_mtime_ns, pred.stat().st_size) if pred is not None else None
        return entry, _frames(kind, directory, log, (stat.st_mtime_ns, stat.st_size), pred_stamp)

    def describe(self, kind, identity):
        entry, frames = self._load(kind, identity)
        return entry, [{"time": f["time"], "joints": f["joints"], "command": f["command"],
                        "raw_command": f["raw_command"], "control_source": f["control_source"],
                        "step": f["step"], "cameras": list(f["images"])} for f in frames]

    def image(self, kind, identity, index, camera):
        _, frames = self._load(kind, identity)
        if not 0 <= index < len(frames) or camera not in frames[index]["images"]:
            raise ValueError("该帧没有这路相机画面")
        path = frames[index]["images"][camera]
        if isinstance(path, str):
            directory = (self.sources[kind][0] / identity).resolve()
            path = _inside(directory, path)
            if not path:
                raise ValueError("该帧图像文件缺失")
        payload = path.read_bytes()
        if payload.startswith(b"\x89PNG\r\n\x1a\n"):
            return payload, "image/png"
        if payload.startswith(b"\xff\xd8\xff"):
            return payload, "image/jpeg"
        raise ValueError("图像格式无效")
