"""50 Hz scheduling and shared feedback collection for the native commissioning loop."""
from queue import Empty
import time

PERIOD = .020
RECEIVE_BUDGET = .015  # Shared by all axes; remaining time is for computation and transmission.
DEFAULT_SEND_GAP = .00025  # 250 us spacing leaves ample room inside the 20 ms period.


class FeedbackCycle:
    def __init__(self, motors, max_missed=2, send_gap=DEFAULT_SEND_GAP, max_hold_cycles=1):
        self.motors = tuple(motors)
        self.max_missed = max_missed
        self.send_gap = send_gap
        self.max_hold_cycles = max_hold_cycles
        self.stamps = {}
        self.sent_at = {}
        self.received_at = {}
        self.last_frames = {}
        self.held_cycles = {}
        self.missed = 0
        self.total_missed = 0
        self.total_held = 0

    def read(self, device, replies, slot, expected_state, max_missed=None, budget=None, commands=None):
        """Send refresh or control frames and collect matching motor status replies.

        When `commands` is given (`{motor: 8-byte MIT frame}`), each motor replies
        directly to its control frame on `Master ID = 0x10 + motor`, halving CAN
        traffic. Any motor missing after half the budget gets a single 0x7ff retry.
        """
        limit = self.max_missed if max_missed is None else max_missed
        window = RECEIVE_BUDGET if budget is None else budget
        end = slot + window
        sent = self.sent_at = {}
        frames = {}
        for motor in self.motors:
            if sent and self.send_gap > 0:
                time.sleep(self.send_gap)
            now = time.monotonic()
            if now >= end:
                break
            sent[motor] = now
            if commands is not None:
                device.send_can(0, motor, commands[motor])
            else:
                device.send_can(0, 0x7ff, bytes((motor, 0, 0xcc, 0)))
        retried = False
        retry_at = slot + window * 0.55
        while len(frames) < len(self.motors):
            now = time.monotonic()
            remaining = end - now
            if remaining <= 0:
                break
            if commands is not None and not retried and now >= retry_at:
                retried = True
                for motor in self.motors:
                    if motor not in frames:
                        device.send_can(0, 0x7ff, bytes((motor, 0, 0xcc, 0)))
            wait = min(remaining, retry_at - now) if (commands is not None and not retried and now < retry_at) else remaining
            try:
                rx, frame = replies.get(timeout=max(0.0005, wait))
            except Empty:
                continue
            motor = frame.can_id - 0x10
            if (motor not in sent or not sent[motor] <= rx <= end or frame.channel != 0
                    or frame.ext or frame.rtr or frame.canfd or frame.dlen != 8):
                continue
            raw = bytes(frame.payload[:8])
            if raw[0] & 15 != motor or frame.timestamp <= self.stamps.get(motor, -1):
                continue
            if raw[:3] in (bytes((motor, 0, 0x33)), bytes((motor, 0, 0x55))):
                continue
            if raw[0] >> 4 != expected_state:
                raise RuntimeError(
                    f"J{motor} unexpected drive state {raw[0] >> 4} "
                    f"(expected {expected_state}, raw={raw.hex()})"
                )
            self.stamps[motor] = frame.timestamp
            self.received_at[motor] = rx
            frames[motor] = (frame.timestamp, raw, rx)
            self.last_frames[motor] = frames[motor]
            self.held_cycles[motor] = 0
        if len(frames) != len(self.motors):
            self.missed += 1
            self.total_missed += 1
            if limit and self.missed >= limit:
                missing = sorted(set(self.motors) - frames.keys())
                raise RuntimeError(
                    f"CAN 反馈连续 {self.missed} 个周期超时不完整，missing={missing}"
                )
            missing = [motor for motor in self.motors if motor not in frames]
            if self.max_hold_cycles > 0 and len(missing) == 1 and frames:
                motor = missing[0]
                previous = self.last_frames.get(motor)
                newest_rx = max(item[2] for item in frames.values())
                if (
                    previous is not None
                    and self.held_cycles.get(motor, 0) < self.max_hold_cycles
                    and newest_rx - previous[2] <= 2 * PERIOD + 0.002
                ):
                    frames[motor] = previous
                    self.held_cycles[motor] = self.held_cycles.get(motor, 0) + 1
                    self.total_held += 1
                    return frames
            return None
        self.missed = 0
        return frames


def wait_slot(slot):
    delay = slot - time.monotonic()
    if delay > 0:
        time.sleep(delay)
    if time.monotonic() >= slot + PERIOD:
        raise RuntimeError("control scheduler missed an entire period")
