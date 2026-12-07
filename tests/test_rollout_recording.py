import json
import math
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from rebot_console.app import ConsoleApp
from rebot_console.monitor import MonitorRecordings
from rebot_console.rollout_recording import MAX_QUEUED_IMAGE_PAIRS, RolloutRecording


class RolloutRecordingTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.app = ConsoleApp(temp.name, run_background=False)
        self.addCleanup(self.app.close)
        self.clips = MonitorRecordings(self.app.root, self.app.store)
        self.app.command("connect", mode="mock")
        self.app.command("enable")

    def run_clip(self, predict):
        self.app.vla.client = SimpleNamespace(predict=predict)
        self.app.command("vla_start", config={"max_steps": 2})
        deadline = time.monotonic() + 3
        while self.app.vla.status()["running"] and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertFalse(self.app.vla.status()["running"])
        self.app.vla.drain_recordings()
        [clip] = self.clips.list()
        return self.clips.describe(clip["kind"], clip["id"])

    def test_automatic_clip_tracks_issued_targets_including_j7_and_both_images(self):
        def predict(config, joints, *args, **kwargs):
            target = [joints[0] + 0.1, *joints[1:6], joints[6] - .1]
            return {"actions": [target] * 10, "inference_s": .01}

        with patch.object(self.app.control, "policy_target", wraps=self.app.control.policy_target) as sent:
            info, frames = self.run_clip(predict)
        self.assertEqual(info["label"], "模拟推理")
        self.assertEqual(info["gripper_command_mode"], "open_close")
        self.assertEqual(info["phase"], "completed")
        self.assertEqual([frame["step"] for frame in frames], [0, 1, 2])
        self.assertIsNone(frames[0]["command"])
        for frame, call in zip(frames[1:], sent.call_args_list, strict=True):
            target = call.args[0]
            self.assertEqual(frame["command"][:6], target[:6])
            self.assertAlmostEqual(math.degrees(frame["command"][6]), -325 * target[6])
            self.assertEqual(frame["cameras"], ["front", "wrist"])
        self.assertEqual(frames[1]["command"], frames[2]["joints"])
        self.assertEqual(self.clips.image("rollout", info["id"], 2, "wrist")[1], "image/png")

    def test_full_prediction_is_saved_with_selected_action_and_binary_gripper_command(self):
        def predict(config, joints, *args, **kwargs):
            return {"actions": [[joints[0] + .1, *joints[1:6], value]
                                for value in (.49, .51, -.2, 1.2)], "inference_s": .01}

        info, _ = self.run_clip(predict)
        directory = self.app.root / "vla_recordings" / info["id"]
        [prediction] = [json.loads(line) for line in (directory / "predictions.jsonl").read_text().splitlines()]
        self.assertEqual([a[6] for a in prediction["actions"]], [.49, .51, -.2, 1.2])
        self.assertEqual(prediction["observation_step"], 0)
        frames = [json.loads(line) for line in (directory / "frames.jsonl").read_text().splitlines()]
        for index, frame in enumerate(frames[1:]):
            self.assertEqual(frame["prediction_id"], prediction["prediction_id"])
            self.assertEqual(frame["action_index"], index)
            self.assertEqual(frame["command"][6], index)
        self.assertAlmostEqual(frames[1]["command"][0], .05)

    def test_rejected_initial_prediction_is_saved(self):
        def predict(config, joints, *args, **kwargs):
            return {"actions": [[joints[0] + 1, *joints[1:]]] * 50, "inference_s": .01}

        info, frames = self.run_clip(predict)
        self.assertEqual(info["phase"], "error")
        self.assertEqual([frame["command"] for frame in frames], [None])
        directory = self.app.root / "vla_recordings" / info["id"]
        [prediction] = [json.loads(line) for line in (directory / "predictions.jsonl").read_text().splitlines()]
        self.assertEqual(len(prediction["actions"]), 50)

    def test_first_request_failure_records_input_without_an_issued_command(self):
        def fail(*args, **kwargs):
            raise OSError("test connection lost")

        info, frames = self.run_clip(fail)
        self.assertEqual(info["phase"], "error")
        self.assertEqual(info["reason"], "test connection lost")
        self.assertEqual(len(frames), 1)
        self.assertIsNone(frames[0]["command"])
        self.assertEqual(frames[0]["cameras"], ["front", "wrist"])

    def test_native_measured_gripper_angle_is_distinct_from_normalized_target(self):
        snapshot = self.app.control.snapshot
        with patch.object(self.app.control, "snapshot", side_effect=lambda:
                          dict(snapshot(), motor_gripper_rad=math.radians(-326.2))):
            _, frames = self.run_clip(lambda cfg, joints, *a, **kw:
                                      {"actions": [joints] * 10, "inference_s": .01})
        self.assertAlmostEqual(math.degrees(frames[1]["joints"][6]), -326.2)
        self.assertAlmostEqual(math.degrees(frames[1]["command"][6]), -325)

    def test_cancelled_first_request_cannot_append_to_a_later_run(self):
        received, release = threading.Event(), threading.Event()

        def slow_response(config, joints, *args, **kwargs):
            received.set()
            release.wait(2)
            return {"actions": [joints] * 10, "inference_s": 0.1}

        self.app.vla.client = SimpleNamespace(predict=slow_response)
        first = self.app.command("vla_start")["vla"]["recording_id"]
        self.assertTrue(received.wait(2))
        self.app.command("vla_stop")
        self.app.vla.client = SimpleNamespace(predict=lambda cfg, joints, *args, **kw:
                                               {"actions": [joints] * 10, "inference_s": 0.01})
        second = self.app.command("vla_start", config={"max_steps": 1})["vla"]["recording_id"]
        release.set()
        deadline = time.monotonic() + 3
        while self.app.vla.status()["running"] and time.monotonic() < deadline:
            time.sleep(.01)
        self.app.vla.drain_recordings()
        self.assertNotEqual(first, second)
        self.assertEqual([f["step"] for f in self.clips.describe("rollout", first)[1]], [0])
        self.assertEqual([f["step"] for f in self.clips.describe("rollout", second)[1]], [0, 1])

    def test_prefetch_returning_after_stop_is_saved_in_its_own_run(self):
        received, release = threading.Event(), threading.Event()

        def predict(cfg, joints, *args, reset=False, **kwargs):
            if not reset:
                received.set()
                release.wait(2)
            return {"actions": [joints] * 10, "inference_s": .01}

        self.app.vla.client = SimpleNamespace(predict=predict)
        config = {"replan_interval": 1, "prefetch_lead": 0, "max_steps": 30}
        identity = self.app.command("vla_start", config=config)["vla"]["recording_id"]
        try:
            self.assertTrue(received.wait(2))
            self.app.command("vla_stop")
            self.assertTrue(self.app.vla.status()["saving_recording"])
        finally:
            release.set()
        self.app.vla.drain_recordings()
        directory = self.app.root / "vla_recordings" / identity
        predictions = [json.loads(line) for line in (directory / "predictions.jsonl").read_text().splitlines()]
        self.assertEqual([row["prediction_id"] for row in predictions], [0, 1])
        self.assertEqual([row["observation_step"] for row in predictions], [0, 1])
        self.assertEqual([len(row["actions"]) for row in predictions], [10, 10])

    def test_fixed_trajectory_uses_all_steps_without_calling_the_policy(self):
        joints = self.app.control.snapshot()["joints"]
        actions = [[joints[0] + offset, *joints[1:6], grip]
                   for offset, grip in ((0, 1), (.02, 1), (.04, 0))]
        self.app.vla.client = SimpleNamespace(predict=lambda *a, **k: self.fail("called policy"))
        self.app.vla.start(self.app.vla_config, self.app.control, self.app.cameras,
                           fixed_actions=actions, source_episode="a321")
        deadline = time.monotonic() + 3
        while self.app.vla.status()["running"] and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertEqual(self.app.vla.status()["phase"], "completed")
        self.app.vla.drain_recordings()
        identity = self.app.vla.status()["recording_id"]
        directory = self.app.root / "vla_recordings" / identity
        info = json.loads((directory / "recording.json").read_text(encoding="utf-8"))
        self.assertEqual(info["source_episode"], "a321")
        self.assertEqual(info["prediction_count"], 0)
        frames = [json.loads(line) for line in (directory / "frames.jsonl").read_text().splitlines()]
        self.assertEqual([row["command"] for row in frames[1:]], actions)
        self.assertEqual([row["reference_action"] for row in frames[1:]], actions)
        self.assertEqual(self.app.control.snapshot()["state"], "hold")

    def test_native_control_rows_have_the_same_time_origin_as_rollout_frames(self):
        archive = RolloutRecording(self.app.root / "vla_recordings", self.app.vla_config, False)
        sample = {"sample_timestamp": archive.origin + .25, "position": [0]*6, "torque": [1]*6}
        archive.append_native_cycle(sample)
        archive.finish("completed", None)
        archive.append_native_cycle(sample)
        archive.thread.join(2)
        [row] = [json.loads(line) for line in (archive.directory / "native_control.jsonl").read_text().splitlines()]
        self.assertAlmostEqual(row["time"], .25)
        self.assertEqual(row["torque"], [1]*6)
        self.assertEqual(json.loads((archive.directory / "recording.json").read_text())["native_cycle_count"], 1)

    def test_slow_storage_keeps_all_targets_and_limits_retained_images(self):
        ready = threading.Event()
        write = RolloutRecording._write

        def slow_writer(archive):
            ready.wait(2)
            write(archive)

        with patch.object(RolloutRecording, "_write", slow_writer):
            archive = RolloutRecording(self.app.root / "vla_recordings", self.app.vla_config, False)
        joints = self.app.control.snapshot()["joints"]
        try:
            for step in range(80):
                archive.append(step, joints, joints, b"front", b"wrist")
            archive.finish("completed", None)
        finally:
            ready.set()
        archive.thread.join(2)
        info, frames = self.clips.describe("rollout", archive.id)
        self.assertEqual([frame["step"] for frame in frames], list(range(80)))
        self.assertEqual(info["missing_images"], 80 - MAX_QUEUED_IMAGE_PAIRS)
        self.assertTrue(all(f["command"] == f["joints"] for f in frames))

    def test_interrupted_archive_ignores_torn_tail_and_checks_indexed_paths(self):
        directory = self.app.root / "vla_recordings" / "interrupted"
        directory.mkdir(parents=True)
        (directory / "pending.json").write_text(json.dumps({
            "created_at": "2026-01-01T00:00:00Z", "task": "Interrupted", "simulation": False,
        }))
        row = {"time": .2, "step": 1, "joints": [0]*7, "command": [0]*7,
               "images": {"front": "../../outside.jpg"}}
        (directory / "frames.jsonl").write_text(json.dumps(row) + "\n" + '{"time":')
        (self.app.root / "outside.jpg").write_bytes(b"\xff\xd8\xff")
        info, frames = self.clips.describe("rollout", directory.name)
        self.assertEqual(info["phase"], "partial")
        self.assertEqual(len(frames), 1)
        with self.assertRaisesRegex(ValueError, "图像文件缺失"):
            self.clips.image("rollout", directory.name, 0, "front")

    def test_describe_exposes_raw_command_from_frames_and_legacy_predictions(self):
        directory = self.app.root / "vla_recordings" / "legacy_raw"
        directory.mkdir(parents=True)
        (directory / "recording.json").write_text(json.dumps({
            "created_at": "2026-01-01T00:00:00Z", "task": "RawCheck", "simulation": True,
            "model": "pi05_005000", "phase": "completed", "frame_count": 3,
        }))
        raw0 = [0.20, -0.7, -1.0, 0.0, 0.2, 0.0, 0.8]
        raw1 = [0.25, -0.7, -1.0, 0.0, 0.2, 0.0, 0.2]
        issued0 = [0.017, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0]
        issued1 = [0.034, -0.7, -1.0, 0.0, 0.2, 0.0, 0.0]
        (directory / "predictions.jsonl").write_text(json.dumps({
            "prediction_id": 0, "actions": [raw0, raw1], "error": None,
        }) + "\n")
        rows = [
            {"time": 0.0, "step": 0, "joints": [0.0, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0], "command": None, "images": {}},
            {"time": 0.033, "step": 1, "joints": [0.0, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0], "command": issued0,
             "prediction_id": 0, "action_index": 0, "images": {}},
            {"time": 0.066, "step": 2, "joints": [0.01, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0], "command": issued1,
             "raw_action": raw1, "images": {}},
        ]
        (directory / "frames.jsonl").write_text("\n".join(json.dumps(r) for r in rows) + "\n")
        _, frames = self.clips.describe("rollout", "legacy_raw")
        self.assertIsNone(frames[0]["raw_command"])
        self.assertAlmostEqual(frames[1]["raw_command"][0], 0.20)
        self.assertAlmostEqual(frames[1]["command"][0], 0.017)
        self.assertAlmostEqual(frames[2]["raw_command"][0], 0.25)
        self.assertAlmostEqual(frames[2]["command"][0], 0.034)

    def test_replay_recording_start_approaches_start_frame_uses_clamped_commands_and_holds(self):
        directory = self.app.root / "vla_recordings" / "src_rollout"
        directory.mkdir(parents=True)
        (directory / "recording.json").write_text(json.dumps({
            "created_at": "2026-01-01T00:00:00Z", "task": "Pick", "simulation": True,
            "model": "pi05_005000", "phase": "completed", "frame_count": 5,
        }))
        # Current mock joints start at [0, -0.7, -1.0, 0, 0.2, 0, 1.0].
        # Put segment [1.0s, 2.0s] starting at J1=0.05 (so approach is required), with raw_action far away (0.40)
        # while issued command is clamped to 0.05 -> 0.06 -> 0.07.
        rows = [
            {"time": 10.0, "step": 0, "joints": [0.0, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0], "command": None, "images": {}},
            {"time": 10.5, "step": 1, "joints": [0.0, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0],
             "command": [0.01, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0], "raw_action": [0.40, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0], "images": {}},
            {"time": 11.0, "step": 2, "joints": [0.05, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0],
             "command": [0.05, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0], "raw_action": [0.40, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0], "images": {}},
            {"time": 11.5, "step": 3, "joints": [0.08, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0],
             "command": [0.08, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0], "raw_action": [0.40, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0], "images": {}},
            {"time": 12.0, "step": 4, "joints": [0.11, -0.7, -1.0, 0.0, 0.2, 0.0, 0.0],
             "command": [0.11, -0.7, -1.0, 0.0, 0.2, 0.0, 0.0], "raw_action": [0.40, -0.7, -1.0, 0.0, 0.2, 0.0, 0.0], "images": {}},
            {"time": 12.5, "step": 5, "joints": [0.20, -0.7, -1.0, 0.0, 0.2, 0.0, 0.0],
             "command": [0.20, -0.7, -1.0, 0.0, 0.2, 0.0, 0.0], "raw_action": [0.40, -0.7, -1.0, 0.0, 0.2, 0.0, 0.0], "images": {}},
        ]
        (directory / "frames.jsonl").write_text("\n".join(json.dumps(r) for r in rows) + "\n")

        # Configure 1.0 deg inference clamp; fixed replay must NOT re-truncate issued commands by it.
        self.app.command("vla_configure", max_current_offset_deg=1.0)
        self.app.command("replay_recording_start", kind="rollout", id="src_rollout", start_time=1.0, end_time=2.0)
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and self.app.vla.status()["running"]:
            time.sleep(0.02)
        self.app.vla.drain_recordings()
        st = self.app.status()
        self.assertEqual(st["state"], "hold")
        self.assertTrue(st["powered"])
        self.assertEqual(st["vla"]["phase"], "completed")
        # Replayed [1.0s..2.0s] issued commands (0.05 -> 0.08 -> 0.11, >1 deg/step, grip=0.0), never 0.20 or raw 0.40
        self.assertAlmostEqual(st["joints"][0], 0.11, places=3)
        self.assertAlmostEqual(st["gripper_target"], 0.0, places=3)
        rec_id = st["vla"]["recording_id"]
        info, out_frames = self.clips.describe("rollout", rec_id)
        rec_json = json.loads((self.app.root / "vla_recordings" / rec_id / "recording.json").read_text(encoding="utf-8"))
        self.assertNotIn("max_current_offset_deg", rec_json)
        issued_j1 = [f["command"][0] for f in out_frames if f["command"] is not None]
        self.assertGreater(len(issued_j1), 3)  # Includes smooth approach before the 3 segment steps
        self.assertLessEqual(max(issued_j1), 0.111)
