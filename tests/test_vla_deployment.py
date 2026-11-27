"""Unit and integration tests for real-robot VLA deployment pipeline."""
from __future__ import annotations

import importlib
import json
import math
import queue
import sys
import tempfile
import threading
import time
import unittest
import urllib.request
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from rebot_console.app import ConsoleApp
from rebot_console.cameras import simulated_png
from rebot_console.control import ControlError, MockControl
from rebot_console.sdk_worker import SDKWorker
from rebot_console.server import make_server
from rebot_console.vla_client import (
    DEFAULT_VLA_CONFIG,
    PolicyClient,
    decode_rgb_array,
    validate_vla_config,
)
from rebot_console.vla_runner import VLARunner, clamp_and_validate_action
from scripts.vla_policy_server import MockPolicyBackend, make_policy_http_server
from tests.test_sdk_worker import FakeRobot, configuration as sdk_configuration


def _load_native_teaching():
    name = "native_teaching"
    if name in sys.modules:
        return sys.modules[name]
    scripts_dir = str(Path(__file__).resolve().parents[1] / "scripts")
    stub_dmcan = SimpleNamespace(
        DmCanContext=object,
        dmcan_device_type=object,
        dmcan_event_flag=SimpleNamespace(RX_FRAME=1),
    )
    added = scripts_dir not in sys.path
    if added:
        sys.path.insert(0, scripts_dir)
    try:
        with patch.dict(sys.modules, {"dmcan": stub_dmcan}):
            return importlib.import_module(name)
    finally:
        if added and scripts_dir in sys.path:
            sys.path.remove(scripts_dir)


class VLAConfigAndClientTests(unittest.TestCase):
    def test_validate_vla_config_rejects_invalid_values(self):
        base = validate_vla_config({})
        self.assertEqual(base["server_url"], DEFAULT_VLA_CONFIG["server_url"])
        self.assertEqual((base["image_width"], base["image_height"]), (1280, 720))
        for bad in (
            {"server_url": "ftp://127.0.0.1:18065"},
            {"server_url": "http://127.0.0.1:18065\n"},
            {"protocol": "grpc"},
            {"front_camera_key": "overhead"},
            {"control_hz": 0},
            {"control_hz": 120},
            {"replan_interval": 5, "prefetch_lead": 5},
            {"max_step_delta": 0.9},
            {"max_step_delta": 0.0},
            {"camera_stale_grace_s": 2.0, "camera_lost_hold_s": 1.0},
            {"go_home_first": "yes"},
            {"home_pose": [0.0] * 6},
            {"task": "   "},
        ):
            with self.assertRaises(ControlError, msg=f"Expected rejection for {bad}"):
                validate_vla_config(bad)

    def test_decode_rgb_array_letterbox_and_stretch(self):
        from PIL import Image
        import io

        buf = io.BytesIO()
        Image.new("RGB", (1280, 720), (10, 120, 240)).save(buf, format="JPEG")
        jpeg_bytes = buf.getvalue()

        letter = decode_rgb_array(jpeg_bytes, width=640, height=480, resize_mode="letterbox")
        self.assertEqual(letter.shape, (480, 640, 3))
        self.assertEqual(letter.dtype, np.uint8)
        # 1280x720 -> 640x360 centered on 640x480 leaves 60px black top/bottom bars.
        self.assertTrue((letter[0, 320] == 0).all())
        self.assertGreater(int(letter[240, 320, 2]), 200)

        stretch = decode_rgb_array(jpeg_bytes, width=640, height=480, resize_mode="stretch")
        self.assertEqual(stretch.shape, (480, 640, 3))
        self.assertGreater(int(stretch[0, 320, 2]), 200)

    def test_policy_client_roundtrip_npz_and_json_b64(self):
        recorded = []

        class RecordingBackend(MockPolicyBackend):
            def predict(self, obs):
                recorded.append(obs)
                chunk = np.zeros((50, 7), dtype=np.float32)
                chunk[:, :6] = obs["state"][:6] + 0.02
                chunk[:, 6] = 0.25
                return chunk

        server = make_policy_http_server(RecordingBackend(), host="127.0.0.1", port=0)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            url = f"http://127.0.0.1:{server.server_port}"
            client = PolicyClient()
            health = client.health(url)
            self.assertEqual(health["status"], "ready")

            front_png = simulated_png([0.0] * 7, "front")
            wrist_png = simulated_png([0.0] * 7, "wrist")
            state = [0.0, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0]

            for proto, front_key in (("b601_npz", "external"), ("json_b64", "front")):
                cfg = validate_vla_config({
                    "server_url": url,
                    "protocol": proto,
                    "front_camera_key": front_key,
                    "task": "Pick up the white block and place it on B2.",
                })
                res = client.predict(cfg, state, front_png, wrist_png, reset=(proto == "b601_npz"))
                self.assertEqual(len(res["actions"]), 50)
                self.assertAlmostEqual(res["actions"][0][0], 0.02, places=4)
                self.assertAlmostEqual(res["actions"][0][6], 0.25, places=4)
                self.assertIn(front_key, recorded[-1]["images"])
                self.assertIn("wrist", recorded[-1]["images"])
                self.assertEqual(recorded[-1]["images"][front_key].shape, (720, 1280, 3))
                self.assertEqual(recorded[-1]["images"]["wrist"].shape, (720, 1280, 3))
                self.assertEqual(recorded[-1]["task"], "Pick up the white block and place it on B2.")
        finally:
            server.shutdown()
            server.server_close()


class VLASafetyGuardTests(unittest.TestCase):
    def test_delta_clamping_and_gripper_bounds(self):
        cfg = validate_vla_config({"max_step_delta": 0.05, "max_gripper_step": 0.2, "max_initial_jump": 0.3})
        prev = [0.0, -0.7, -1.0, 0.0, 0.2, 0.0, 0.8]
        raw = [0.25, -0.7, -1.0, 0.0, 0.2, 0.0, -0.3]

        safe, clamped = clamp_and_validate_action(raw, prev, cfg, check_initial_jump=True)
        self.assertTrue(clamped)
        self.assertAlmostEqual(safe[0], 0.05)
        self.assertAlmostEqual(safe[6], 0.6)

    def test_initial_jump_and_severe_limit_violation_abort(self):
        cfg = validate_vla_config({"max_step_delta": 0.05, "max_initial_jump": 0.2, "limit_violation_abort_rad": 0.25})
        prev = [0.0, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0]

        with self.assertRaisesRegex(ControlError, "首帧目标跳变过大"):
            clamp_and_validate_action([0.5, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0], prev, cfg, check_initial_jump=True)

        with self.assertRaisesRegex(ControlError, "严重越界"):
            clamp_and_validate_action([3.2, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0], prev, cfg, check_initial_jump=False)

        with self.assertRaises(ControlError):
            clamp_and_validate_action([math.nan, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0], prev, cfg)


class VLARunnerLifecycleTests(unittest.TestCase):
    def _wait_until(self, predicate, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return True
            time.sleep(0.02)
        return predicate()

    def test_receding_horizon_rollout_completes_into_hold(self):
        class SteppingBackend(MockPolicyBackend):
            def predict(self, obs):
                # Predict a gentle ramp on J1 and close gripper.
                base = np.asarray(obs["state"], dtype=np.float32)
                chunk = np.zeros((20, 7), dtype=np.float32)
                for i in range(20):
                    chunk[i, :6] = base[:6]
                    chunk[i, 0] = min(0.3, base[0] + 0.01 * (i + 1))
                    chunk[i, 6] = 0.0
                return chunk

        server = make_policy_http_server(SteppingBackend(), host="127.0.0.1", port=0)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        temp = tempfile.TemporaryDirectory()
        app = ConsoleApp(temp.name, run_background=False)
        try:
            app.command("connect", mode="mock")
            cfg = {
                "server_url": f"http://127.0.0.1:{server.server_port}",
                "control_hz": 40.0,
                "replan_interval": 4,
                "prefetch_lead": 2,
                "max_step_delta": 0.05,
                "max_gripper_step": 0.25,
                "max_steps": 10,
                "task": "Pick up the white block and place it on C3.",
            }
            state = app.command("vla_start", config=cfg)
            self.assertTrue(state["vla"]["running"])
            self.assertEqual(state["state"], "policy")

            done = self._wait_until(lambda: not app.vla.status()["running"], timeout=4.0)
            self.assertTrue(done)
            vla_status = app.vla.status()
            self.assertEqual(vla_status["phase"], "completed")
            self.assertEqual(vla_status["step"], 10)
            self.assertGreaterEqual(vla_status["chunks_fetched"], 2)
            self.assertEqual(app.control.snapshot()["state"], "hold")
            self.assertGreater(app.control.snapshot()["joints"][0], 0.08)
            self.assertAlmostEqual(app.control.snapshot()["gripper_target"], 0.0)
        finally:
            app.close()
            temp.cleanup()
            server.shutdown()
            server.server_close()

    def test_network_drop_transitions_to_safe_hold(self):
        call_count = [0]

        class FlakyBackend(MockPolicyBackend):
            def predict(self, obs):
                call_count[0] += 1
                if call_count[0] >= 2:
                    raise RuntimeError("GPU inference failure")
                return np.tile(np.asarray(obs["state"], dtype=np.float32)[None, :], (10, 1))

        server = make_policy_http_server(FlakyBackend(), host="127.0.0.1", port=0)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        temp = tempfile.TemporaryDirectory()
        app = ConsoleApp(temp.name, run_background=False)
        try:
            app.command("connect", mode="mock")
            app.command("vla_start", config={
                "server_url": f"http://127.0.0.1:{server.server_port}",
                "control_hz": 40.0,
                "replan_interval": 2,
                "prefetch_lead": 1,
                "max_consecutive_failures": 1,
                "max_steps": 50,
            })
            stopped = self._wait_until(lambda: not app.vla.status()["running"], timeout=4.0)
            self.assertTrue(stopped)
            vla_status = app.vla.status()
            self.assertEqual(vla_status["phase"], "error")
            self.assertIn("推理失败", vla_status["error"])
            self.assertEqual(app.control.snapshot()["state"], "hold")
        finally:
            app.close()
            temp.cleanup()
            server.shutdown()
            server.server_close()

    def test_smooth_homing_before_policy_and_mode_exclusivity(self):
        server = make_policy_http_server(MockPolicyBackend(chunk_size=10), host="127.0.0.1", port=0)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        temp = tempfile.TemporaryDirectory()
        app = ConsoleApp(temp.name, run_background=False)
        try:
            app.command("connect", mode="mock")
            app.command("teach")
            app.command("mock_pose", joints=[0.2, -0.7, -1.0, 0.0, 0.2, 0.0])
            # Cannot start VLA while teaching.
            with self.assertRaisesRegex(ControlError, "保持"):
                app.command("vla_start", config={"server_url": f"http://127.0.0.1:{server.server_port}"})

            app.command("hold")
            app.command("vla_start", config={
                "server_url": f"http://127.0.0.1:{server.server_port}",
                "go_home_first": True,
                "home_pose": [0.0, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0],
                "max_step_delta": 0.05,
                "control_hz": 50.0,
                "replan_interval": 5,
                "prefetch_lead": 2,
                "max_steps": 5,
            })
            # Cannot enter teaching or disconnect while VLA is running.
            with self.assertRaisesRegex(ControlError, "VLA"):
                app.command("teach")
            with self.assertRaisesRegex(ControlError, "VLA"):
                app.command("disconnect")

            done = self._wait_until(lambda: not app.vla.status()["running"], timeout=4.0)
            self.assertTrue(done)
            self.assertAlmostEqual(app.control.snapshot()["joints"][0], 0.0, places=3)
            self.assertEqual(app.control.snapshot()["state"], "hold")
        finally:
            app.close()
            temp.cleanup()
            server.shutdown()
            server.server_close()

    def test_browser_heartbeat_timeout_and_http_vla_routes(self):
        server = make_policy_http_server(MockPolicyBackend(chunk_size=50), host="127.0.0.1", port=0)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        temp = tempfile.TemporaryDirectory()
        app = ConsoleApp(temp.name, run_background=False)
        http_srv = make_server(app, port=0)
        threading.Thread(target=http_srv.serve_forever, daemon=True).start()
        base = f"http://127.0.0.1:{http_srv.server_port}"
        try:
            def post(action, **payload):
                req = urllib.request.Request(
                    base + "/api/command",
                    data=json.dumps({"action": action, **payload}).encode("utf-8"),
                    headers={"Content-Type": "application/json", "X-Rebot-Token": http_srv.token},
                )
                with urllib.request.urlopen(req, timeout=5) as resp:
                    return json.load(resp)

            probe = post("vla_probe", server_url=f"http://127.0.0.1:{server.server_port}")
            self.assertTrue(probe["status"]["vla_probe"]["ok"])

            saved = post("vla_configure", config={
                "server_url": f"http://127.0.0.1:{server.server_port}",
                "model_name": "pi05_005000",
                "task": "Pick up the white block and place it on A2.",
            })
            self.assertEqual(saved["status"]["vla_config"]["task"], "Pick up the white block and place it on A2.")

            app.command("connect", mode="mock")
            post("vla_start")
            with urllib.request.urlopen(base + "/api/vla/status", timeout=5) as resp:
                vla_api = json.load(resp)
            self.assertTrue(vla_api["vla"]["running"])

            # Simulate lost browser heartbeat -> ConsoleApp.tick() holds safely.
            app.last_heartbeat = time.monotonic() - 10.0
            app.tick()
            self.assertFalse(app.vla.status()["running"])
            self.assertEqual(app.control.snapshot()["state"], "hold")
            self.assertIn("超时", app.status()["last_error"])

            # Start again and verify emergency hold stops cleanly.
            post("vla_start")
            self.assertTrue(app.vla.status()["running"])
            post("hold")
            self.assertFalse(app.vla.status()["running"])
            self.assertEqual(app.control.snapshot()["state"], "hold")
        finally:
            http_srv.shutdown()
            http_srv.server_close()
            app.close()
            temp.cleanup()
            server.shutdown()
            server.server_close()

    def test_transient_camera_drop_does_not_abort_vla_and_sustained_drop_holds(self):
        server = make_policy_http_server(MockPolicyBackend(chunk_size=12), host="127.0.0.1", port=0)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        temp = tempfile.TemporaryDirectory()
        app = ConsoleApp(temp.name, run_background=False)
        try:
            app.command("connect", mode="mock")
            orig_frame_with_age = app.cameras.frame_with_age
            drop_window = [False]

            def flaky_frame_with_age(name, joints):
                if name == "wrist" and drop_window[0]:
                    return None
                return orig_frame_with_age(name, joints)

            app.cameras.frame_with_age = flaky_frame_with_age

            cfg = {
                "server_url": f"http://127.0.0.1:{server.server_port}",
                "control_hz": 40.0,
                "replan_interval": 4,
                "prefetch_lead": 2,
                "camera_stale_grace_s": 0.4,
                "camera_lost_hold_s": 1.2,
                "max_steps": 14,
            }
            app.command("vla_start", config=cfg)
            time.sleep(0.08)
            # Trigger transient wrist camera drop (~0.25s < 1.2s), then recover.
            drop_window[0] = True
            time.sleep(0.25)
            drop_window[0] = False

            done = self._wait_until(lambda: not app.vla.status()["running"], timeout=4.0)
            self.assertTrue(done)
            vla_status = app.vla.status()
            self.assertEqual(vla_status["phase"], "completed")
            self.assertEqual(vla_status["step"], 14)
            self.assertGreater(vla_status["camera_drops"], 0)

            # Now test sustained drop > camera_lost_hold_s -> clean transition to powered hold.
            drop_window[0] = False
            app.command("vla_start", config={
                **cfg,
                "camera_stale_grace_s": 0.15,
                "camera_lost_hold_s": 0.5,
                "max_steps": 200,
            })
            time.sleep(0.05)
            drop_window[0] = True
            stopped = self._wait_until(lambda: not app.vla.status()["running"], timeout=3.0)
            self.assertTrue(stopped)
            vla_status2 = app.vla.status()
            self.assertEqual(vla_status2["phase"], "error")
            self.assertIn("持续丢失画面", vla_status2["error"])
            self.assertEqual(app.control.snapshot()["state"], "hold")
        finally:
            app.close()
            temp.cleanup()
            server.shutdown()
            server.server_close()

    def test_camera_error_gates_across_recording_vla_and_exposure(self):
        server = make_policy_http_server(MockPolicyBackend(chunk_size=10), host="127.0.0.1", port=0)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        temp = tempfile.TemporaryDirectory()
        app = ConsoleApp(temp.name, run_background=False)
        try:
            # 1. Missing camera config blocks camera_preview.
            with self.assertRaisesRegex(ControlError, "配置相机编号"):
                app.command("camera_preview")

            # 2. Front exposure requires connected hardware front camera.
            with self.assertRaisesRegex(ValueError, "连接前视相机"):
                app.command("front_exposure", value=100)

            # 3. Missing wrist camera blocks vla_start cleanly without enabling policy.
            app.command("connect", mode="mock")
            orig_status = app.cameras.status
            app.cameras.status = lambda: {
                "front": {"connected": True, "simulated": True, "error": None, "capture_fps": 30.0},
                "wrist": {"connected": False, "simulated": True, "error": "相机读取中断，多次重连失败", "capture_fps": None},
            }
            with self.assertRaisesRegex(ControlError, "缺少 wrist"):
                app.command("vla_start", config={"server_url": f"http://127.0.0.1:{server.server_port}"})
            self.assertEqual(app.control.snapshot()["state"], "hold")

            # 4. Mid-recording missing camera frame aborts recording cleanly (interrupted) and keeps hold.
            app.cameras.status = orig_status
            app.command("teach")
            app.command("record_start", task="相机报错测试")
            ep_id = app.recording["id"]
            app.tick()
            with patch.object(app.cameras, "frame", return_value=None):
                app.stop.set()
                with patch.object(app.stop, "is_set", side_effect=[False, True]):
                    app._run()
            self.assertIsNone(app.recording)
            self.assertEqual(app.store.get(ep_id)["status"], "interrupted")
            self.assertIn("没有有效图像", app.store.get(ep_id)["interruption_reason"])
            self.assertIn("没有有效图像", app.last_error)
        finally:
            app.close()
            temp.cleanup()
            server.shutdown()
            server.server_close()


class MotorDriverPolicyModeTests(unittest.TestCase):
    def test_sdk_worker_policy_mode_slew_limits_and_holds(self):
        now = 100.0
        robot = FakeRobot(now)
        worker = SDKWorker(sdk_configuration(), robot, lambda q: [1.0] * 6, clock=lambda: now)
        self.assertTrue(worker.command({"id": 1, "action": "connect"})["ok"])
        self.assertTrue(worker.command({"id": 2, "action": "policy_start"})["ok"])
        self.assertEqual(worker.snapshot()["state"], "policy")

        # Update target +0.5 rad on J1; 0.1 s tick at max_joint_velocity=0.5 rad/s -> +0.05 rad step.
        res = worker.command({"id": 3, "action": "policy_target", "target": [0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.2]})
        self.assertTrue(res["ok"], res)
        now += 0.1
        for m in robot._motor_map.values():
            m.state.timestamp = now
        robot.callback(robot, 0.1)
        sent_j1 = robot.arm.sent[-1]["pos"][0]
        # Canonical J1 started at 0.0 (raw 0.1, zero 0.1, sign -1); +0.05 model rad -> raw 0.05.
        self.assertAlmostEqual(sent_j1, 0.05, places=4)

        # Out-of-range target rejected without losing control.
        bad = worker.command({"id": 4, "action": "policy_target", "target": [9.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.2]})
        self.assertFalse(bad["ok"])

        # policy_hold keeps motors powered in hold state.
        self.assertTrue(worker.command({"id": 5, "action": "policy_hold"})["ok"])
        self.assertEqual(worker.snapshot()["state"], "hold")
        self.assertTrue(worker.snapshot()["powered"])

    def test_native_teaching_policy_mode_and_gripper_torque_cap(self):
        nt = _load_native_teaching()
        replies = queue.Queue()
        snapshots = []
        stamp_counter = [10]

        class FakeDevice:
            def __init__(self):
                self.armed = set()
                self.sent_mit = []
                self.regs = {
                    m: {9: 0, 10: 2, 21: 12.5, 22: 10.0 if m <= 3 else 30.0, 23: 28.0 if m <= 3 else 10.0}
                    for m in nt.MOTORS
                }

            def send_can(self, ch, cid, payload):
                if cid == 0x7FF and payload[2] == 0x33:
                    m, rid = payload[0], payload[3]
                    val = self.regs[m][rid]
                    data = bytes((m, 0, 0x33, rid)) + (
                        int(val).to_bytes(4, "little") if rid in (9, 10) else __import__("struct").pack("<f", val)
                    )
                    replies.put((time.monotonic(), SimpleNamespace(can_id=0x10 + m, dlen=8, channel=0, ext=False, rtr=False, canfd=False, timestamp=1, payload=data)))
                elif cid == 0x7FF and payload[2] == 0x55:
                    m, rid = payload[0], payload[3]
                    self.regs[m][rid] = int.from_bytes(payload[4:8], "little")
                elif payload == b"\xff" * 7 + b"\xfc":
                    self.armed.add(cid)
                elif payload == b"\xff" * 7 + b"\xfd":
                    self.armed.discard(cid)
                elif 1 <= cid <= 7:
                    word = int.from_bytes(payload, "big")
                    pmax, _, tmax = self.regs[cid][21], self.regs[cid][22], self.regs[cid][23]
                    pos = ((word >> 48) & 0xFFFF) * (2 * pmax) / 65535.0 - pmax
                    kp = ((word >> 24) & 0xFFF) * 500.0 / 4095.0
                    tau = (word & 0xFFF) * (2 * tmax) / 4095.0 - tmax
                    self.sent_mit.append((cid, pos, kp, tau))

        dev = FakeDevice()

        class FakeCycle:
            def __init__(self, motors, max_missed=2, send_gap=0):
                self.motors = motors

            def read(self, device, _replies, slot, expected_state, max_missed=None, budget=None, commands=None):
                stamp_counter[0] += 1
                if commands is not None:
                    for motor, payload in commands.items():
                        device.send_can(0, motor, payload)
                out = {}
                for m in self.motors:
                    pos = -1.0 if m == 7 else 0.0
                    pmax, vmax = dev.regs[m][21], dev.regs[m][22]
                    pcode = int(round((pos + pmax) * 65535 / (2 * pmax)))
                    vcode = int(round(vmax * 4095 / (2 * vmax)))
                    raw = bytes([16 * expected_state + m, (pcode >> 8) & 0xFF, pcode & 0xFF, (vcode >> 4) & 0xFF, ((vcode & 0xF) << 4) | 0x8, 0x00, 30, 30])
                    out[m] = (stamp_counter[0], raw, time.monotonic())
                return out

        def fake_query(device, _replies, motor, status, register=10, timeout=0.5):
            if status:
                st = 1 if motor in dev.armed else 0
                return stamp_counter[0], bytes([16 * st + motor, 0x80, 0x00, 0x80, 0x08, 0x00, 30, 30])
            return dev.regs[motor][register]

        class FakeModel:
            def gravity(self, q):
                return [0.0, -5.0, -3.0, -1.0, -0.5, 0.0]

        class FakeStdin:
            def __init__(self, initial):
                self.q = queue.Queue()
                for item in initial:
                    self.q.put(item)

            def __iter__(self):
                while True:
                    item = self.q.get()
                    if item is None:
                        return
                    yield item

        limits = [(-2.53, 2.53), (-2.96, 0.0), (-3.49, 0.0), (-1.39, 1.57), (-1.57, 1.57), (-2.27, 2.27)]
        stdin = FakeStdin([json.dumps({"id": 1, "action": "policy_start"})])
        stage = ["start"]

        def on_emit(**msg):
            if "snapshot" in msg:
                snapshots.append(msg["snapshot"])
            if msg.get("id") is not None and msg.get("ok") is False:
                raise AssertionError(f"Command failed: {msg}")
            if msg.get("id") == 1 and msg.get("ok") and stage[0] == "start":
                stage[0] = "target"
                stdin.q.put(json.dumps({"id": 2, "action": "policy_target", "target": [0.2, -0.1, -0.1, 0.0, 0.0, 0.0, 0.0]}))
            elif msg.get("id") == 2 and msg.get("ok") and stage[0] == "target":
                stage[0] = "hold"
                stdin.q.put(json.dumps({"id": 3, "action": "policy_hold"}))
            elif msg.get("id") == 3 and msg.get("ok") and stage[0] == "hold":
                stage[0] = "disconnect"
                stdin.q.put(json.dumps({"id": 4, "action": "hold"}))
                stdin.q.put(json.dumps({"id": 5, "action": "disconnect"}))

        with patch.object(nt, "FeedbackCycle", FakeCycle), \
             patch.object(nt, "query", fake_query), \
             patch.object(nt, "emit", on_emit), \
             patch.object(nt, "wait_slot", lambda s: None), \
             patch.object(nt.time, "sleep", lambda s: None), \
             patch.object(nt, "PERIOD", 0.02), \
             patch.object(nt.sys, "stdin", stdin), \
             patch.object(nt, "set_register", lambda d, r, m, rid, val: dev.regs[m].__setitem__(rid, val)), \
             patch.object(nt, "disabled", lambda d, r, m: None if m not in dev.armed else (_ for _ in ()).throw(RuntimeError(f"J{m} still armed"))):
            nt.run(dev, replies, FakeModel(), limits)

        self.assertTrue(any(s.get("state") == "policy" and s.get("powered") for s in snapshots))
        self.assertTrue(any(s.get("state") == "hold" and s.get("powered") for s in snapshots))
        # Verify J7 gripper torque stays strictly <= 2.0 N*m and J1 slew step <= policy_speed_limit * 0.02 = 0.03 rad.
        j7_torques = [abs(tau) for cid, _pos, _kp, tau in dev.sent_mit if cid == 7]
        self.assertTrue(j7_torques and max(j7_torques) <= 2.0)
        j1_positions = [pos for cid, pos, _kp, _tau in dev.sent_mit if cid == 1]
        self.assertTrue(j1_positions)
        for a, b in zip(j1_positions, j1_positions[1:]):
            self.assertLessEqual(abs(b - a), 0.035)
        self.assertEqual(dev.armed, set())


if __name__ == "__main__":
    unittest.main()
