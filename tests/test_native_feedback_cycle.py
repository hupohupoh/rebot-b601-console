"""Control-cycle and native teaching regressions without hardware or the vendor SDK."""
import importlib
import json
import math
from pathlib import Path
import queue
import sys
import threading
import time
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from scripts.native_feedback_cycle import FeedbackCycle


def _load_script(name="native_teaching"):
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


class FeedbackCycleTests(TestCase):
    def setUp(self):
        self.clock = 1.0
        self.pending = []
        self.stamp = 1
        self.omit = set()
        self.state = 1
        self.cycle = FeedbackCycle(range(1, 7))
        timer = patch("scripts.native_feedback_cycle.time.monotonic", side_effect=lambda: self.clock)
        timer.start()
        self.addCleanup(timer.stop)

    def send_can(self, channel, can_id, payload):
        m = payload[0]
        if m in self.omit:
            return
        frame = SimpleNamespace(can_id=16 + m, dlen=8, channel=0, ext=False, rtr=False,
                                canfd=False, timestamp=self.stamp, payload=bytes([16 * self.state + m]) + bytes(7))
        self.pending.insert(0, (self.clock, frame))

    def get(self, timeout):
        if self.pending:
            return self.pending.pop(0)
        self.clock += timeout
        raise queue.Empty

    def poll(self, max_missed=None):
        return self.cycle.read(self, self, self.clock, 1, max_missed=max_missed)

    def test_shuffled_and_duplicate(self):
        self.assertEqual(len(self.poll()), 6)
        self.assertIsNone(self.poll())
        self.stamp += 1
        self.assertEqual(len(self.poll()), 6)
        self.assertEqual(self.cycle.missed, 0)

    def test_shared_budget_and_persistent_loss(self):
        self.omit = {1, 4, 6}
        self.assertIsNone(self.poll())
        self.assertAlmostEqual(self.clock, 1.015)
        self.clock = 1.02
        self.stamp += 1
        with self.assertRaisesRegex(RuntimeError, "missing=.*1, 4, 6"):
            self.poll()
        self.assertAlmostEqual(self.clock, 1.035)

    def test_per_call_missed_tolerance(self):
        self.omit = {2}
        for step in range(3):
            self.assertIsNone(self.poll(max_missed=4))
            self.clock = 1.0 + (step + 1) * 0.02
            self.stamp += 1
        with self.assertRaisesRegex(RuntimeError, r"4 个周期.*missing=\[2\]"):
            self.poll(max_missed=4)

    def test_commands_mode_uses_direct_mit_reply_and_retries_missing_once(self):
        sent_ids = []
        orig_send = self.send_can

        def record_send(ch, cid, payload):
            sent_ids.append((cid, payload[0]))
            if cid != 0x7FF:
                # Simulate normal MIT reply except motor 4 misses initial reply and answers retry.
                if cid == 4 and (0x7FF, 4) not in sent_ids:
                    return
                orig_send(ch, cid, bytes((cid,)) + payload[1:])
            else:
                orig_send(ch, cid, payload)

        self.send_can = record_send
        cmds = {m: bytes(8) for m in range(1, 7)}
        res = self.cycle.read(self, self, self.clock, 1, commands=cmds)
        self.assertEqual(len(res), 6)
        self.assertIn((4, 0), sent_ids)
        self.assertIn((0x7FF, 4), sent_ids)
        self.assertNotIn((0x7FF, 1), sent_ids)

    def test_fault_immediate(self):
        self.state = 13
        with self.assertRaisesRegex(RuntimeError, "drive state 13"):
            self.poll()

    def test_single_motor_miss_holds_one_cycle_then_recovers_or_rejects(self):
        self.assertEqual(len(self.poll()), 6)
        self.clock = 1.02
        self.stamp += 1
        self.omit = {3}
        held = self.poll(max_missed=3)
        self.assertIsNotNone(held)
        self.assertEqual(len(held), 6)
        self.assertEqual(self.cycle.total_held, 1)
        self.clock = 1.04
        self.stamp += 1
        self.assertIsNone(self.poll(max_missed=3))


class NativeTeachingTests(TestCase):
    def setUp(self):
        self.nt = _load_script("native_teaching")

    def test_mit_command_frame_encodes_gains_and_clamps(self):
        ranges = (12.5, 10.0, 28.0)
        raw = self.nt.mit_command_frame(0.0, 0.0, 12.0, 1.2, -10.0, ranges)
        self.assertEqual(len(raw), 8)
        word = int.from_bytes(raw, "big")
        kp_code = (word >> 24) & 0xFFF
        kd_code = (word >> 12) & 0xFFF
        tau_code = word & 0xFFF
        self.assertAlmostEqual(kp_code * 500.0 / 4095.0, 12.0, delta=0.2)
        self.assertAlmostEqual(kd_code * 5.0 / 4095.0, 1.2, delta=0.01)
        self.assertAlmostEqual(tau_code * 56.0 / 4095.0 - 28.0, -10.0, delta=0.03)

    def test_diagnose_reports_specific_joint_and_limits(self):
        limits = [(-2.8, 2.8), (-3.14, 0.0), (-3.14, 0.0), (-1.87, 1.57), (-1.57, 1.57), (-3.14, 3.14)]
        self.assertIsNone(self.nt.diagnose_pose_and_gravity(
            [0.0, 0.05, 0.0, 0.0, 0.0, 0.0, 0.0], limits, [0.0, -12.0, -7.2, -2.5, -0.7, 0.0], self.nt.CAPS, 0.25
        ))
        msg = self.nt.diagnose_pose_and_gravity(
            [0.0, -0.5, -0.5, 0.0, 0.0, 0.0, 0.0], limits, [0.0, -21.0, -7.2, -2.0, 0.0, 0.0], self.nt.CAPS, 0.25
        )
        self.assertIn("J2", msg)
        self.assertIn("-21.00", msg)
        self.assertIn("20.00", msg)

    def _make_teach_harness(self):
        nt = self.nt
        replies = queue.Queue()
        snapshots = []
        stamp_counter = [10]

        class FakeDevice:
            def __init__(self):
                self.armed = set()
                self.sent_mit = []
                self.regs = {m: {9: 0, 10: 2, 21: 12.5, 22: 10.0 if m <= 3 else 30.0, 23: 28.0 if m <= 3 else 10.0}
                             for m in nt.MOTORS}
                self.speed_override = {}
                self.pos_override = {}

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
                    pmax, vmax, tmax = self.regs[cid][21], self.regs[cid][22], self.regs[cid][23]
                    kp = ((word >> 24) & 0xFFF) * 500.0 / 4095.0
                    kd = ((word >> 12) & 0xFFF) * 5.0 / 4095.0
                    tau = (word & 0xFFF) * (2 * tmax) / 4095.0 - tmax
                    self.sent_mit.append((cid, kp, kd, tau))

        dev = FakeDevice()

        class FakeCycle:
            def __init__(self, motors, max_missed=2, send_gap=0):
                self.motors = motors
                self.missed = 0

            def read(self, device, _replies, slot, expected_state, max_missed=None, budget=None, commands=None):
                stamp_counter[0] += 1
                # Simulate 1 missed frame on the very first idle poll to verify idle does not crash.
                if expected_state == 0 and stamp_counter[0] == 11:
                    return None
                if commands is not None:
                    for motor, payload in commands.items():
                        device.send_can(0, motor, payload)
                out = {}
                for m in self.motors:
                    assert (m in dev.armed) == bool(expected_state)
                    pos = dev.pos_override.get(m, 0.0)
                    vel = dev.speed_override.get(m, 0.0)
                    pmax, vmax = dev.regs[m][21], dev.regs[m][22]
                    pcode = int(round((pos + pmax) * 65535 / (2 * pmax)))
                    vcode = int(round((vel + vmax) * 4095 / (2 * vmax)))
                    raw = bytes([16 * expected_state + m, (pcode >> 8) & 0xFF, pcode & 0xFF, (vcode >> 4) & 0xFF, ((vcode & 0xF) << 4) | 0x8, 0x00, 30, 30])
                    out[m] = (stamp_counter[0], raw, time.monotonic())
                return out

        def fake_query(device, _replies, motor, status, register=10, timeout=0.5):
            if status:
                st = 1 if motor in dev.armed else 0
                return stamp_counter[0], bytes([16 * st + motor, 0x80, 0x00, 0x80, 0x08, 0x00, 30, 30])
            return dev.regs[motor][register]

        class FakeStdin:
            def __init__(self, items):
                self.q = queue.Queue()
                for item in items:
                    self.q.put(item)

            def __iter__(self):
                while True:
                    item = self.q.get()
                    if item is None:
                        return
                    yield item

        class FakeModel:
            def gravity(self, q):
                return [0.0, -10.0, -7.2, -2.5, -0.6, 0.0]

        limits = [(-2.8, 2.8), (-3.14, 0.0), (-3.14, 0.0), (-1.87, 1.57), (-1.57, 1.57), (-3.14, 3.14)]

        def run_session(actions, on_emit, disabled_fn=None):
            stdin = FakeStdin([json.dumps(item) for item in actions])
            def _emit(**msg):
                if "snapshot" in msg:
                    snapshots.append(msg["snapshot"])
                on_emit(msg, stdin)
            default_disabled = lambda d, r, m: None if m not in dev.armed else (_ for _ in ()).throw(RuntimeError(f"J{m} still armed"))
            try:
                with patch.object(nt, "FeedbackCycle", FakeCycle), \
                     patch.object(nt, "query", fake_query), \
                     patch.object(nt, "emit", _emit), \
                     patch.object(nt, "wait_slot", lambda s: None), \
                     patch.object(nt.time, "sleep", lambda s: None), \
                     patch.object(nt, "PERIOD", 0.001), \
                     patch.object(nt.sys, "stdin", stdin), \
                     patch.object(nt, "set_register", lambda d, r, m, rid, val: dev.regs[m].__setitem__(rid, val)), \
                     patch.object(nt, "disabled", disabled_fn or default_disabled):
                    nt.run(dev, replies, FakeModel(), limits)
            finally:
                stdin.q.put(None)

        return dev, snapshots, run_session

    def test_load_tuning_defaults_include_gripper_speed_limit(self):
        tuning = self.nt.load_tuning()
        self.assertEqual(tuning["speed_limit"], 4.0)
        self.assertEqual(tuning["gripper_speed_limit"], 20.0)

    def test_run_applies_full_gravity_from_start_and_preserves_fault_cause(self):
        dev, _snapshots, run_session = self._make_teach_harness()
        with self.assertRaisesRegex(RuntimeError, r"J4 速度超限触发保护.*±4\.0 rad/s"):
            run_session(
                [{"id": 1, "action": "teach"}],
                lambda msg, _stdin: dev.speed_override.__setitem__(4, 4.5) if msg.get("id") == 1 and msg.get("ok") else None,
            )

        # Verify first J2 MIT command after enable already carries full gravity + hold gains (not 0%).
        j2_cmds = [item for item in dev.sent_mit if item[0] == 2]
        self.assertTrue(j2_cmds)
        self.assertGreater(j2_cmds[0][1], 10.0)
        self.assertAlmostEqual(j2_cmds[0][3], -10.0, delta=0.1)
        self.assertEqual(dev.armed, set())

        # Verify disarm errors never overwrite the original protection fault message.
        dev.speed_override.clear()
        with self.assertRaisesRegex(RuntimeError, r"J4 速度超限触发保护.*此外请核实失能状态"):
            run_session(
                [{"id": 1, "action": "teach"}],
                lambda msg, _stdin: dev.speed_override.__setitem__(4, 4.5) if msg.get("id") == 1 and msg.get("ok") else None,
                disabled_fn=lambda d, r, m: (_ for _ in ()).throw(RuntimeError("disarm check failed")) if dev.armed == set() and m == 1 and dev.regs[1][10] == 1 else None,
            )

    def test_gripper_allows_20_rad_s_and_rejects_above(self):
        dev, snapshots, run_session = self._make_teach_harness()
        armed_cycles = [0]

        def drive_safe_gripper(msg, stdin):
            if msg.get("id") == 1 and msg.get("ok"):
                dev.speed_override[7] = -16.5
                dev.pos_override[7] = -0.85
            elif msg.get("snapshot", {}).get("state") == "teaching":
                armed_cycles[0] += 1
                if armed_cycles[0] >= 2:
                    stdin.q.put(json.dumps({"id": 2, "action": "disconnect"}))

        run_session([{"id": 1, "action": "teach"}], drive_safe_gripper)
        self.assertGreaterEqual(armed_cycles[0], 2)
        self.assertTrue(any(s.get("state") == "teaching" for s in snapshots))
        self.assertEqual(dev.armed, set())

        dev2, _snaps2, run_session2 = self._make_teach_harness()
        with self.assertRaisesRegex(RuntimeError, r"J7\(夹爪\) 速度超限触发保护.*±20\.0 rad/s"):
            run_session2(
                [{"id": 1, "action": "teach"}],
                lambda msg, _stdin: dev2.speed_override.__setitem__(7, 20.5) if msg.get("id") == 1 and msg.get("ok") else None,
            )
        self.assertEqual(dev2.armed, set())

    def test_gripper_feedforward_torque_and_limits(self):
        nt = self.nt
        self.assertEqual(nt.gripper_feedforward_torque(0.5, 0.0, False, 2.0), 0.0)
        for opening in (1.05, 0.9, 0.5, 0.11):
            self.assertAlmostEqual(nt.gripper_feedforward_torque(opening, 0.0, True, 2.0), 0.3)
        for opening in (0.1, 0.05, -0.02):
            self.assertEqual(nt.gripper_feedforward_torque(opening, 0.0, True, 2.0), 0.0)
        for opening in (-0.02, 0.05, 0.1, 0.5, 0.89):
            self.assertAlmostEqual(nt.gripper_feedforward_torque(opening, 1.0, True, 2.0), -0.3)
        for opening in (0.9, 0.95, 1.05):
            self.assertEqual(nt.gripper_feedforward_torque(opening, 1.0, True, 2.0), 0.0)
        self.assertAlmostEqual(nt.gripper_feedforward_torque(0.05, 0.1, True, 2.0), -0.3)
        self.assertAlmostEqual(nt.gripper_feedforward_torque(0.95, 0.9, True, 2.0), 0.3)

        dev, _snaps, run_session = self._make_teach_harness()
        waypoints = iter([0.2, 0.45, 0.7, 0.92, 0.92, 0.7, 0.45, 0.2, 0.05])
        phase = ["init"]

        def drive_commands(msg, stdin):
            if msg.get("id") == 1 and msg.get("ok"):
                dev.pos_override[7] = next(waypoints) * nt.OPEN
                stdin.q.put(json.dumps({"id": 2, "action": "gripper", "value": 1.0}))
            elif msg.get("id") == 2 and msg.get("ok"):
                phase[0] = "open"
            elif msg.get("id") == 3 and msg.get("ok"):
                phase[0] = "close"
            elif "snapshot" in msg and msg["snapshot"].get("state") == "teaching":
                if phase[0] == "open":
                    nxt = next(waypoints)
                    dev.pos_override[7] = nxt * nt.OPEN
                    if nxt == 0.92:
                        phase[0] = "at_open_limit"
                elif phase[0] == "at_open_limit":
                    dev.pos_override[7] = next(waypoints) * nt.OPEN
                    stdin.q.put(json.dumps({"id": 3, "action": "gripper", "value": 0.0}))
                    phase[0] = "closing_sent"
                elif phase[0] == "close":
                    nxt = next(waypoints, None)
                    if nxt is None:
                        stdin.q.put(json.dumps({"id": 4, "action": "disconnect"}))
                        phase[0] = "done"
                    else:
                        dev.pos_override[7] = nxt * nt.OPEN

        run_session([{"id": 1, "action": "teach"}], drive_commands)
        j7_cmds = [item for item in dev.sent_mit if item[0] == 7]
        self.assertTrue(j7_cmds)
        self.assertTrue(all(kp == 0.0 and kd == 0.0 for _, kp, kd, _ in j7_cmds))
        taus = [tau for _, _, _, tau in j7_cmds]
        self.assertTrue(any(abs(t - (-0.3)) < 0.02 for t in taus))
        self.assertTrue(any(abs(t - 0.3) < 0.02 for t in taus))
        self.assertTrue(any(abs(t) < 0.02 for t in taus))
        self.assertEqual(dev.armed, set())

    def test_gripper_config_command_updates_runtime_limits_and_torque(self):
        nt = self.nt
        dev, _snaps, run_session = self._make_teach_harness()
        waypoints = iter([0.25, 0.5, 0.75, 0.82])
        phase = ["init"]
        replies_seen = []

        def drive_cfg(msg, stdin):
            if "id" in msg:
                replies_seen.append((msg["id"], msg["ok"], msg.get("error")))
            if msg.get("id") == 1 and msg.get("ok"):
                stdin.q.put(json.dumps({"id": 2, "action": "teach"}))
            elif msg.get("id") == 2 and msg.get("ok"):
                dev.pos_override[7] = next(waypoints) * nt.OPEN
                stdin.q.put(json.dumps({"id": 3, "action": "gripper", "value": 1.0}))
            elif msg.get("id") == 3 and msg.get("ok"):
                phase[0] = "open"
            elif msg.get("id") == 4:
                stdin.q.put(json.dumps({"id": 5, "action": "disconnect"}))
            elif "snapshot" in msg and msg["snapshot"].get("state") == "teaching" and phase[0] == "open":
                nxt = next(waypoints, None)
                if nxt is not None:
                    dev.pos_override[7] = nxt * nt.OPEN
                else:
                    phase[0] = "bad_cfg"
                    stdin.q.put(json.dumps({"id": 4, "action": "gripper_config", "close_limit": 0.2, "open_limit": 0.8, "torque": 2.5}))

        run_session(
            [{"id": 1, "action": "gripper_config", "close_limit": 0.2, "open_limit": 0.8, "torque": 0.45}],
            drive_cfg,
        )
        self.assertIn((1, True, None), replies_seen)
        self.assertIn((4, False, "夹爪参数无效: 参数超出安全范围"), replies_seen)
        taus = [tau for cid, _, _, tau in dev.sent_mit if cid == 7]
        self.assertTrue(any(abs(t - (-0.45)) < 0.02 for t in taus))
        self.assertAlmostEqual(taus[-1], 0.0, delta=0.02)
        self.assertEqual(dev.armed, set())


class CheckDmCanTests(TestCase):
    class _FakeTiming:
        def __init__(self, mode=0, enable_retrans=0):
            self.mode = mode
            self.enable_retrans = enable_retrans

        @classmethod
        def from_buffer_copy(cls, other):
            return cls(mode=other.mode, enable_retrans=other.enable_retrans)

        def __bytes__(self):
            return bytes((self.mode, self.enable_retrans))

    def _make_device(self, enabled=0, canfd=False, mode=0, clear_on_disable=True):
        state = {"enabled": enabled, "res": False, "timing": self._FakeTiming(mode=mode), "calls": []}

        class _FakeSub:
            def cancel(self):
                state["calls"].append("cancel")

        class _FakeDevice:
            def get_version(self):
                return "FAKE"

            def get_channel_stats(self, ch):
                return SimpleNamespace(enabled=state["enabled"])

            def get_channel_baudrate_details(self, ch):
                return state["timing"]

            def set_channel_baudrate_details(self, ch, val):
                state["timing"] = CheckDmCanTests._FakeTiming.from_buffer_copy(val)

            def get_channel_baudrate(self, ch):
                return SimpleNamespace(canfd=canfd, can_baudrate=1_000_000)

            def get_can_res(self, ch):
                return state["res"]

            def enable_can_res(self, ch, on):
                state["res"] = bool(on)

            def subscribe(self, flag, cb, channel_mask=1):
                state["calls"].append(("subscribe", flag))
                return _FakeSub()

            def enable_channel(self, ch, on):
                state["calls"].append(("enable", ch, on))
                state["enabled"] = 1 if on else 0

            def disable_channel(self, ch):
                state["calls"].append(("disable", ch))
                if clear_on_disable:
                    state["enabled"] = 0

        return _FakeDevice(), state

    def test_recovers_stale_enabled_channel_0(self):
        cdc = _load_script("check_dm_can")
        dev, state = self._make_device(enabled=1)
        read_called = []
        with patch.object(cdc, "dmcan_event_flag", SimpleNamespace(RX_FRAME=1)), \
             patch.object(cdc.time, "sleep", lambda _s: None):
            cdc.check(dev, lambda d, r: read_called.append(True), one_shot_tx=False)
        self.assertEqual(read_called, [True])
        self.assertEqual(state["enabled"], 0)
        self.assertEqual(state["calls"][0], ("disable", 0))
        self.assertIn(("enable", 0, True), state["calls"])

    def test_rejects_canfd_or_stuck_enabled_channel(self):
        cdc = _load_script("check_dm_can")
        with patch.object(cdc, "dmcan_event_flag", SimpleNamespace(RX_FRAME=1)), \
             patch.object(cdc.time, "sleep", lambda _s: None):
            dev_canfd, _ = self._make_device(enabled=0, canfd=True)
            with self.assertRaisesRegex(RuntimeError, "需要空闲的通道 0"):
                cdc.check(dev_canfd, lambda d, r: None)
            dev_stuck, _ = self._make_device(enabled=1, clear_on_disable=False)
            with self.assertRaisesRegex(RuntimeError, "需要空闲的通道 0"):
                cdc.check(dev_stuck, lambda d, r: None)
