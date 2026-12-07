"""Record camera observations in the background without sending control commands."""
from __future__ import annotations

import json
import threading
import time
from datetime import datetime, timezone
from uuid import uuid4

from .cameras import FPS
from .control import ControlError
from .monitor import CAMERAS, _joint_angles


class MonitorRecorder:
    def __init__(self, app):
        self.app = app
        self.lock = threading.Lock()
        self.thread = None
        self.stop_event = threading.Event()
        self.state = {"active": False, "frames": 0, "id": None, "error": None}

    def status(self):
        with self.lock:
            return dict(self.state)

    def start(self, follow_vla=False):
        with self.lock:
            if self.thread is not None and self.thread.is_alive():
                raise ControlError("已经在录像")
            hub = self.app.cameras
            if hub.mode != "hardware" or not all(hub.status()[camera]["connected"] for camera in CAMERAS):
                raise ControlError("录像需要两路实时相机")
            status = self.app.status()
            if not status.get("feedback_valid") and not status["joint_preview"].get("angles"):
                raise ControlError("录像需要有效的关节反馈")
            started = datetime.now(timezone.utc)
            identity = started.strftime("%Y%m%dT%H%M%S_") + uuid4().hex[:8]
            directory = self.app.root / "monitor_recordings" / identity
            for camera in CAMERAS:
                (directory / camera).mkdir(parents=True)
            self.stop_event = threading.Event()
            self.state = {"active": True, "frames": 0, "id": identity, "error": None}
            self.thread = threading.Thread(
                target=self._record,
                args=(directory, started.isoformat(), self.app.vla_config["task"], follow_vla),
                daemon=True,
            )
            self.thread.start()
            return dict(self.state)

    def stop(self):
        with self.lock:
            thread = self.thread
            self.stop_event.set()
        if thread is not None:
            thread.join(timeout=2)
        return self.status()

    def clear_error(self):
        with self.lock:
            self.state["error"] = None
            return dict(self.state)

    def _angles_at(self, stamp):
        control = self.app.control
        if control.snapshot().get("connected"):
            nearby = control.snapshot_near(stamp, 0.08)
            return _joint_angles(nearby["joints"]) if nearby else None
        nearby = self.app.joint_monitor.sample_near(stamp, 0, 0.08)
        return _joint_angles(nearby["angles"], motor_gripper=True) if nearby else None

    def _record(self, directory, created_at, task, follow_vla):
        hub = self.app.cameras
        generation = hub.generation
        count, origin, error = 0, None, None
        last = {camera: 0 for camera in CAMERAS}
        waiting_until = time.monotonic() + 15
        rollout_started = False
        try:
            with (directory / "frames.jsonl").open("w", encoding="utf-8") as log:
                while not self.stop_event.wait(0.5 / FPS):
                    if hub.generation != generation or not hub.active:
                        break
                    if follow_vla:
                        running = self.app.vla.status()["running"]
                        if not running and (rollout_started or time.monotonic() > waiting_until):
                            break
                        rollout_started |= running
                    frames = {camera: hub.frame(camera, []) for camera in CAMERAS}
                    if any(frame is None or frame[1] <= last[name] for name, frame in frames.items()):
                        continue
                    stamps = {name: frame[1] for name, frame in frames.items()}
                    if max(stamps.values()) - min(stamps.values()) > 2 / FPS:
                        continue
                    sample_time = sum(stamps.values()) / len(stamps)
                    if origin is None:
                        origin = sample_time
                    images = {}
                    for name, (payload, stamp, _) in frames.items():
                        images[name] = f"{name}/{count:06d}.jpg"
                        (directory / images[name]).write_bytes(payload)
                        last[name] = stamp
                    row = {"time": sample_time - origin, "joints": self._angles_at(sample_time), "images": images}
                    log.write(json.dumps(row, allow_nan=False) + "\n")
                    count += 1
                    with self.lock:
                        self.state["frames"] = count
        except (OSError, ValueError) as exc:
            error = str(exc)
        finally:
            try:
                if count:
                    info = {"created_at": created_at, "task": task, "frame_count": count}
                    (directory / "recording.json").write_text(json.dumps(info), encoding="utf-8")
            except OSError as exc:
                error = str(exc)
            with self.lock:
                self.state.update(active=False, error=error)
