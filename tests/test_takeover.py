"""End-to-end tests for VLA live manual takeover, Cartesian keyboard IK control, resume, and 30Hz segment tagging."""
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest

import numpy as np

from rebot_console.app import ConsoleApp
from rebot_console.control import ControlError
from rebot_console.monitor import MonitorRecordings
from scripts.vla_policy_server import MockPolicyBackend, make_policy_http_server


class RecordingPolicyBackend(MockPolicyBackend):
    def __init__(self):
        super().__init__(chunk_size=30)
        self.calls = []

    def predict(self, obs):
        self.calls.append({
            "reset": bool(obs.get("reset", False)),
            "has_leftover": obs.get("prev_chunk_left_over") is not None,
            "state": np.asarray(obs["state"], dtype=np.float32).copy(),
        })
        base = np.asarray(obs["state"], dtype=np.float32)
        chunk = np.tile(base[None, :], (30, 1))
        for i in range(30):
            chunk[i, 0] = min(0.5, base[0] + 0.008 * (i + 1))
            chunk[i, 6] = 1.0
        return chunk


class TakeoverLifecycleTests(unittest.TestCase):
    @staticmethod
    def _wait_until(predicate, timeout=4.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return True
            time.sleep(0.02)
        return False

    def test_policy_to_manual_cartesian_to_policy_records_30hz_segments(self):
        backend = RecordingPolicyBackend()
        server = make_policy_http_server(backend, host="127.0.0.1", port=0)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        temp = tempfile.TemporaryDirectory()
        app = ConsoleApp(temp.name, run_background=False)
        try:
            app.command("connect", mode="mock")
            app.command("enable")
            st0 = app.status()
            self.assertIsNotNone(st0["ee_pose"])

            app.command("vla_start", config={
                "server_url": f"http://127.0.0.1:{server.server_port}",
                "control_hz": 30.0,
                "replan_interval": 15,
                "prefetch_lead": 5,
                "max_step_delta": 0.05,
                "max_steps": 14,
                "task": "Pick up the white block and place it on B2.",
            })
            # Let autonomous policy run at least 4 steps
            self.assertTrue(self._wait_until(lambda: app.vla.status()["policy_steps"] >= 4))

            # 1st click: Takeover (hold in place + manual mode)
            st_manual = app.command("vla_takeover")
            self.assertEqual(st_manual["vla"]["control_mode"], "manual")
            self.assertEqual(st_manual["vla"]["phase"], "manual")
            self.assertEqual(st_manual["vla"]["takeover_count"], 1)
            pose0 = st_manual["vla"]["manual_target_pose"]
            self.assertIsNotNone(pose0)

            # Keyboard delta XYZ + Rz + gripper close
            st_move = app.command("vla_manual_cartesian", mode="delta", frame="base", dx_mm=10.0, dz_mm=-8.0, drz_deg=3.0)
            pose1 = st_move["vla"]["manual_target_pose"]
            self.assertAlmostEqual(pose1["xyz_mm"][0] - pose0["xyz_mm"][0], 10.0, delta=1.5)
            self.assertAlmostEqual(pose1["xyz_mm"][2] - pose0["xyz_mm"][2], -8.0, delta=1.5)

            st_grip = app.command("vla_manual_cartesian", mode="gripper", gripper=0)
            self.assertEqual(st_grip["vla"]["manual_target_pose"]["gripper"], 0.0)

            # Direct absolute pose command
            app.command(
                "vla_manual_cartesian",
                mode="absolute",
                x_mm=pose1["xyz_mm"][0] + 5.0,
                y_mm=pose1["xyz_mm"][1],
                z_mm=pose1["xyz_mm"][2],
                rx_deg=pose1["rpy_deg"][0],
                ry_deg=pose1["rpy_deg"][1],
                rz_deg=pose1["rpy_deg"][2],
            )

            # Excessive delta step and unreachable absolute pose are safely rejected without breaking manual mode
            with self.assertRaisesRegex(ControlError, "需在 -50.0 到 50.0"):
                app.command("vla_manual_cartesian", mode="delta", dx_mm=60.0)
            with self.assertRaisesRegex(ControlError, "不可达"):
                app.command("vla_manual_cartesian", mode="absolute", x_mm=880.0, y_mm=880.0, z_mm=880.0,
                            rx_deg=0.0, ry_deg=0.0, rz_deg=0.0)
            self.assertEqual(app.vla.status()["control_mode"], "manual")

            # Wait for at least 6 manual 30 Hz frames to be recorded
            self.assertTrue(self._wait_until(lambda: app.vla.status()["manual_steps"] >= 6))

            # 2nd click: Resume autonomous policy inference (must issue fresh reset=True request)
            app.command("vla_resume")
            self.assertTrue(self._wait_until(lambda: not app.vla.status()["running"], timeout=5.0))
            app.vla.drain_recordings()

            vla_end = app.vla.status()
            self.assertEqual(vla_end["phase"], "completed", vla_end["error"])
            self.assertEqual(vla_end["policy_steps"], 14)
            self.assertGreaterEqual(vla_end["manual_steps"], 6)
            self.assertEqual(app.status()["state"], "hold")

            # Verify resume issued a reset=True prediction with no leftover tail
            self.assertGreaterEqual(len(backend.calls), 2)
            self.assertTrue(any(call["reset"] and not call["has_leftover"] for call in backend.calls[1:]))

            # Verify 30 Hz recording markings in recording.json, frames.jsonl, and MonitorRecordings
            rec_id = vla_end["recording_id"]
            rec_dir = Path(temp.name) / "vla_recordings" / rec_id
            rec_info = json.loads((rec_dir / "recording.json").read_text(encoding="utf-8"))
            self.assertEqual(rec_info["policy_frame_count"], 14)
            self.assertEqual(rec_info["manual_frame_count"], vla_end["manual_steps"])
            segs = rec_info["mode_segments"]
            self.assertEqual([s["source"] for s in segs], ["policy", "manual", "policy"])
            self.assertEqual(len(rec_info["mode_transitions"]), 2)
            self.assertEqual(rec_info["mode_transitions"][0]["from"], "policy")
            self.assertEqual(rec_info["mode_transitions"][0]["to"], "manual")
            self.assertEqual(rec_info["mode_transitions"][1]["from"], "manual")
            self.assertEqual(rec_info["mode_transitions"][1]["to"], "policy")

            raw_rows = [json.loads(line) for line in (rec_dir / "frames.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
            manual_rows = [r for r in raw_rows if r.get("command") is not None and r.get("control_source") == "manual"]
            self.assertEqual(len(manual_rows), vla_end["manual_steps"])
            self.assertTrue(all("ee_target_pose" in r and "raw_action" not in r for r in manual_rows))
            self.assertTrue(all("front" in r["images"] and "wrist" in r["images"] for r in manual_rows))

            monitor = MonitorRecordings(app.root, app.store)
            entry, frames = monitor.describe("rollout", rec_id)
            self.assertEqual([s["source"] for s in entry["mode_segments"]], ["policy", "manual", "policy"])
            sources = [f["control_source"] for f in frames if f["command"] is not None]
            self.assertIn("manual", sources)
            self.assertIn("policy", sources)
        finally:
            app.close()
            temp.cleanup()
            server.shutdown()
            server.server_close()

    def test_sync_wait_mode_holds_and_tags_wait_frames(self):
        class SlowSecondChunkBackend(MockPolicyBackend):
            def __init__(self):
                super().__init__(chunk_size=20)
                self.calls = []

            def predict(self, obs):
                idx = len(self.calls)
                self.calls.append({"reset": bool(obs.get("reset", False)), "has_leftover": obs.get("prev_chunk_left_over") is not None})
                if idx == 1:
                    time.sleep(0.35)
                base = np.asarray(obs["state"], dtype=np.float32)
                chunk = np.tile(base[None, :], (20, 1))
                for k in range(20):
                    chunk[k, 0] = min(0.5, base[0] + 0.002 * (k + 1))
                    chunk[k, 6] = 1.0
                return chunk

        backend = SlowSecondChunkBackend()
        server = make_policy_http_server(backend, host="127.0.0.1", port=0)
        port = server.server_address[1]
        threading.Thread(target=server.serve_forever, daemon=True).start()
        temp = tempfile.TemporaryDirectory()
        app = ConsoleApp(temp.name, run_background=False)
        try:
            app.command("connect", mode="mock")
            app.command("enable")
            app.command("vla_start", config={
                "server_url": f"http://127.0.0.1:{port}",
                "protocol": "json_b64",
                "model_name": "pi05_sync_test",
                "task": "Pick up the white block and place it on B2.",
                "control_hz": 30.0,
                "replan_interval": 4,
                "prefetch_lead": 2,
                "sync_wait_mode": True,
                "stale_timeout_s": 0.2,
                "request_timeout_s": 3.0,
                "max_steps": 8,
                "max_step_delta": 0.1,
                "max_initial_jump": 0.5,
            })
            deadline = time.monotonic() + 8.0
            while time.monotonic() < deadline and app.vla.status()["running"]:
                time.sleep(0.03)
            app.vla.drain_recordings()
            vla_end = app.vla.status()
            self.assertEqual(vla_end["phase"], "completed", vla_end["error"])
            self.assertEqual(vla_end["policy_steps"], 8)
            self.assertEqual(len(backend.calls), 2)
            self.assertFalse(backend.calls[1]["has_leftover"])

            rec_id = vla_end["recording_id"]
            rec_dir = Path(temp.name) / "vla_recordings" / rec_id
            rec_info = json.loads((rec_dir / "recording.json").read_text(encoding="utf-8"))
            self.assertEqual(rec_info["policy_frame_count"], 8)
            self.assertGreater(rec_info["wait_frame_count"], 0)
            self.assertEqual([s["source"] for s in rec_info["mode_segments"]], ["policy", "policy_wait", "policy"])

            preds = [json.loads(line) for line in (rec_dir / "predictions.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
            self.assertEqual(len(preds), 2)
            self.assertIsNotNone(preds[0].get("roundtrip_ms"))
            self.assertIsNotNone(preds[0].get("inference_ms"))
        finally:
            app.close()
            temp.cleanup()
            server.shutdown()
            server.server_close()


if __name__ == "__main__":
    unittest.main()
