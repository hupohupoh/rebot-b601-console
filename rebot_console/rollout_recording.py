"""Persist the observations and issued targets of a single policy run off the control thread."""
from __future__ import annotations

import json
import math
import queue
import threading
import time
from datetime import datetime, timezone
from uuid import uuid4

MAX_QUEUED_IMAGE_PAIRS = 24


class RolloutRecording:
    def __init__(self, root, config, simulated, source_episode=None):
        started = datetime.now(timezone.utc)
        self.id = started.strftime("%Y%m%dT%H%M%S_") + uuid4().hex[:8]
        self.directory = root / self.id
        for camera in ("front", "wrist"):
            (self.directory / camera).mkdir(parents=True)
        self.info = {
            "created_at": started.isoformat(),
            "task": config["task"],
            "model": config["model_name"],
            "simulation": simulated,
            "action_units": ["rad"] * 6 + ["opening_fraction"],
            "gripper_command_mode": "open_close",
        }
        if source_episode is not None:
            self.info["source_episode"] = source_episode
            self.info["policy_gain_scale"] = config.get("fixed_gain_scale") or 1.0
        gain_override = config.get("fixed_gain_scale")
        for key in ("policy_kp_scale", "policy_kd_scale", "policy_velocity_enabled",
                    "policy_torque_cap_nm", "policy_speed_limit_rad_s"):
            if key in config:
                self.info[key] = gain_override if gain_override is not None and key.endswith("_scale") else config[key]
        if source_episode is None and "max_current_offset_deg" in config:
            self.info["max_current_offset_deg"] = config["max_current_offset_deg"]
        # Keep the run discoverable after an abrupt process exit. Completed rows
        # reference only image files that the writer has already closed.
        (self.directory / "pending.json").write_text(json.dumps(self.info), encoding="utf-8")
        self.origin = time.monotonic()
        self.queue = queue.Queue()
        self.error = None
        self.lock = threading.Lock()
        self.next_prediction_id = 0
        self.pending_predictions = 0
        self.finished = None
        self.thread = threading.Thread(target=self._write, daemon=True, name="rebot-rollout-archive")
        self.thread.start()

    def append(self, step, joints, command, front, wrist, motor_gripper_rad=None, *,
               prediction_id=None, action_index=None, feedback_timestamp=None, command_timestamp=None,
               reference_action=None, raw_action=None, control_source="policy", ee_target_pose=None):
        if self.error:
            return
        # Bound retained image bytes when storage lags. Every target is still logged.
        if self.queue.qsize() >= MAX_QUEUED_IMAGE_PAIRS:
            front = wrist = None
        row = {"time": time.monotonic() - self.origin, "step": step,
               "control_source": control_source,
               "joints": list(joints), "command": list(command) if command is not None else None}
        if type(motor_gripper_rad) in (float, int) and math.isfinite(motor_gripper_rad):
            row["motor_gripper_rad"] = motor_gripper_rad
        if reference_action is not None:
            row["reference_action"] = list(reference_action)
        if raw_action is not None:
            row["raw_action"] = list(raw_action)
        if ee_target_pose is not None:
            row["ee_target_pose"] = dict(ee_target_pose)
        if prediction_id is not None:
            row.update(prediction_id=prediction_id, action_index=action_index)
        if type(feedback_timestamp) in (int, float) and math.isfinite(feedback_timestamp):
            row["feedback_time"] = feedback_timestamp - self.origin
        if command_timestamp is not None:
            row["command_time"] = command_timestamp - self.origin
        self.queue.put((row, (front, wrist)))

    def append_native_cycle(self, sample):
        with self.lock:
            if self.error or self.finished is not None:
                return
            row = dict(sample)
            row["time"] = row.pop("sample_timestamp") - self.origin
            if "command_timestamp" in row:
                row["command_time"] = row.pop("command_timestamp") - self.origin
                row["motor_command_times"] = [stamp - self.origin if stamp is not None else None
                                              for stamp in row.pop("motor_command_timestamps")]
            self.queue.put((row, "native"))

    def begin_prediction(self, observation_step, joints):
        with self.lock:
            prediction = {"prediction_id": self.next_prediction_id, "observation_step": observation_step,
                          "requested_time": time.monotonic() - self.origin, "input_state": list(joints)}
            self.next_prediction_id += 1
            self.pending_predictions += 1
            return prediction

    def end_prediction(self, prediction, result, error):
        with self.lock:
            if not self.error:
                inf_s = result.get("inference_s") if isinstance(result, dict) else None
                row = dict(
                    prediction,
                    returned_time=time.monotonic() - self.origin,
                    actions=result["actions"] if result is not None else None,
                    roundtrip_ms=result.get("roundtrip_ms") if isinstance(result, dict) else None,
                    inference_ms=round(float(inf_s) * 1000.0, 1) if inf_s is not None else None,
                    error=error,
                )
                self.queue.put((row, None))
            self.pending_predictions -= 1
            if self.finished is not None and not self.pending_predictions:
                self.queue.put((None, self.finished))

    def finish(self, phase, reason):
        with self.lock:
            self.finished = (phase, reason)
            # Results already requested still belong to this run, even after a stop.
            if not self.pending_predictions:
                self.queue.put((None, self.finished))

    def _write(self):
        count, missing, prediction_count, native_cycle_count, duration = 0, 0, 0, 0, 0.0
        policy_frame_count, manual_frame_count, wait_frame_count = 0, 0, 0
        mode_segments, mode_transitions = [], []
        phase, reason = "error", None
        try:
            with (
                (self.directory / "frames.jsonl").open("w", encoding="utf-8") as log,
                (self.directory / "predictions.jsonl").open("w", encoding="utf-8") as predictions,
                (self.directory / "native_control.jsonl").open("w", encoding="utf-8") as native,
            ):
                while True:
                    row, data = self.queue.get()
                    if row is None:
                        phase, reason = data
                        break
                    if data == "native":
                        native.write(json.dumps(row, allow_nan=False) + "\n")
                        native.flush()
                        native_cycle_count += 1
                        continue
                    if data is None:
                        predictions.write(json.dumps(row, allow_nan=False) + "\n")
                        predictions.flush()
                        prediction_count += 1
                        continue
                    images = {}
                    for camera, payload in zip(("front", "wrist"), data):
                        if payload:
                            ext = "png" if payload.startswith(b"\x89PNG") else "jpg"
                            relative = f"{camera}/{count:06d}.{ext}"
                            (self.directory / relative).write_bytes(payload)
                            images[camera] = relative
                    row["images"] = images
                    missing += len(images) < 2
                    if row.get("command") is not None:
                        raw_src = row.get("control_source")
                        src = raw_src if raw_src in ("manual", "policy_wait") else "policy"
                        if src == "manual":
                            manual_frame_count += 1
                        elif src == "policy_wait":
                            wait_frame_count += 1
                        else:
                            policy_frame_count += 1
                        stamp = round(float(row["time"]), 4)
                        step_no = int(row["step"])
                        if not mode_segments or mode_segments[-1]["source"] != src:
                            if mode_segments:
                                mode_transitions.append({
                                    "step": step_no,
                                    "time": stamp,
                                    "from": mode_segments[-1]["source"],
                                    "to": src,
                                })
                            mode_segments.append({
                                "source": src,
                                "start_step": step_no,
                                "end_step": step_no,
                                "start_time": stamp,
                                "end_time": stamp,
                            })
                        else:
                            mode_segments[-1]["end_step"] = step_no
                            mode_segments[-1]["end_time"] = stamp
                    log.write(json.dumps(row, allow_nan=False) + "\n")
                    log.flush()
                    duration = row["time"]
                    count += 1
        except (OSError, ValueError) as exc:
            self.error = reason = str(exc)
        try:
            info = dict(self.info, phase=phase, reason=reason, frame_count=count,
                        missing_images=missing, prediction_count=prediction_count,
                        native_cycle_count=native_cycle_count, duration=duration,
                        policy_frame_count=policy_frame_count, manual_frame_count=manual_frame_count,
                        wait_frame_count=wait_frame_count,
                        mode_segments=mode_segments, mode_transitions=mode_transitions)
            marker = self.directory / "recording.tmp"
            marker.write_text(json.dumps(info, ensure_ascii=False), encoding="utf-8")
            marker.replace(self.directory / "recording.json")
            (self.directory / "pending.json").unlink(missing_ok=True)
        except OSError as exc:
            self.error = str(exc)
        finally:
            # Release queued images promptly on ENOSPC or other writer failure.
            while not self.queue.empty():
                try:
                    self.queue.get_nowait()
                except queue.Empty:
                    break
