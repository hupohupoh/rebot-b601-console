"""Non-blocking camera caches and clearly synthetic PNG frames."""
from __future__ import annotations

import math
import struct
import subprocess
import threading
import time
import zlib
from collections import deque
from pathlib import Path

from .devices import discover_cameras, resolve_camera_source

WIDTH, HEIGHT, FPS = 1280, 720, 30


def configure_lab_camera(source):
    """UVC controls measured on this specific pair under the lab illumination."""
    node = Path(f"/dev/video{source}" if isinstance(source, int) else source).resolve()
    presets = {
        "usb-XHH-260509-ZW_IR-Camera_01.00.00-video-index0":
            ("auto_exposure=1", "white_balance_automatic=0",
             "exposure_time_absolute=260,white_balance_temperature=4200,"
             "gamma=145,brightness=16,contrast=1,saturation=100"),
        "usb-Generic_USB_Camera_200901010001-video-index0":
            ("auto_exposure=3", "exposure_dynamic_framerate=0,white_balance_automatic=1"),
    }
    for identity, controls in presets.items():
        if (Path("/dev/v4l/by-id") / identity).resolve() == node:
            for control in controls:
                subprocess.run(["v4l2-ctl", "-d", str(node), "-c", control],
                               check=True, timeout=3, capture_output=True)
            return


def simulated_png(joints, view="front"):
    width, height = 320, 240
    data = bytearray(bytes((228, 233, 232)) * width * height)

    def rectangle(x0, y0, x1, y1, color):
        x0, x1 = max(0, int(x0)), min(width, int(x1))
        y0, y1 = max(0, int(y0)), min(height, int(y1))
        if x1 <= x0 or y1 <= y0:
            return
        row = bytes(color) * (x1 - x0)
        for y in range(y0, y1):
            index = (y * width + x0) * 3
            data[index:index + len(row)] = row

    rectangle(0, 160, width, height, (204, 213, 210))
    rectangle(15, 18, 111, 37, (13, 102, 91))
    # This deliberately abstract scene is a simulator, not generated camera evidence.
    rectangle(225, 164, 297, 209, (165, 185, 183))
    rectangle(231, 170, 291, 201, (208, 220, 217))
    x = 150 + int(joints[0] * 45)
    y = 128 + int(math.sin(joints[1]) * 15)
    if view == "wrist":
        x, y = 160, 145
    rectangle(x - 17, y + 20, x + 17, y + 50, (189, 73, 56))
    opening = 8 + int(joints[6] * 25)
    rectangle(x - opening - 7, y - 20, x - opening, y + 28, (51, 78, 74))
    rectangle(x + opening, y - 20, x + opening + 7, y + 28, (51, 78, 74))
    rectangle(x - opening - 7, y - 24, x + opening + 7, y - 16, (51, 78, 74))
    stride = width * 3
    raw = b"".join(b"\0" + data[y * stride:(y + 1) * stride] for y in range(height))

    def chunk(name, payload):
        return struct.pack(">I", len(payload)) + name + payload + struct.pack(">I", zlib.crc32(name + payload) & 0xFFFFFFFF)

    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(raw, 2)) + chunk(b"IEND", b"")


class CameraHub:
    _retry_delay = 0.015
    _reopen_delay = 0.25

    def __init__(self):
        self.mode = "mock"
        self.active = False
        self.caches = {}
        self.errors = {}
        self.drops = {}
        self.reconnects = {}
        self.front_source = None
        self.front_exposure = None
        self.stops = []
        self.workers = []
        self.generation = 0
        self.lock = threading.Condition()
        self.history = {}
        self.times = {}

    def start(self, mode, config=None):
        self.close()
        if self.workers:
            raise RuntimeError("相机仍在释放，请稍后重试")
        self.mode = mode
        self.active = True
        if mode == "hardware":
            inventory = discover_cameras() if any(isinstance(value, str) for value in (config or {}).values()) else []
            for name, index in (config or {}).items():
                if name not in ("front", "wrist"):
                    continue
                try:
                    index = resolve_camera_source(index, inventory)
                except ValueError as error:
                    self.errors[name] = str(error)
                    continue
                if name == "front":
                    self.front_source = index
                stop = threading.Event()
                self.stops.append(stop)
                worker = threading.Thread(target=self._capture, args=(name, index, stop, self.generation), daemon=True)
                self.workers.append(worker)
                worker.start()

    def _capture(self, name, index, stop, generation):
        cap = None
        consecutive_errors = 0
        reopen_attempts = 0
        max_consecutive_errors = 5
        max_reopen_attempts = 10

        def _open_capture(cv2):
            device = cv2.VideoCapture(index, cv2.CAP_V4L2)
            device.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            device.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
            device.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
            device.set(cv2.CAP_PROP_FPS, FPS)
            # A single V4L2 buffer drops frames on the Jetson's UVC cameras.
            device.set(cv2.CAP_PROP_BUFFERSIZE, 4)
            if not device.isOpened():
                device.release()
                raise RuntimeError(f"相机 {index} 无法打开")
            if (int(device.get(cv2.CAP_PROP_FRAME_WIDTH)), int(device.get(cv2.CAP_PROP_FRAME_HEIGHT))) != (WIDTH, HEIGHT) or abs(device.get(cv2.CAP_PROP_FPS) - FPS) > 0.1:
                device.release()
                raise RuntimeError("相机不支持当前 1280×720 / 30 fps 配置")
            device.set(cv2.CAP_PROP_CONVERT_RGB, 0)
            configure_lab_camera(index)
            return device

        try:
            import cv2
            cap = _open_capture(cv2)
            verified = False
            while not stop.is_set():
                ok, frame = cap.read()
                captured_at = time.monotonic()
                if not ok or frame is None:
                    consecutive_errors += 1
                    with self.lock:
                        if generation == self.generation:
                            self.drops[name] = self.drops.get(name, 0) + 1
                    if consecutive_errors < max_consecutive_errors:
                        stop.wait(self._retry_delay)
                        continue
                    reopen_attempts += 1
                    if reopen_attempts > max_reopen_attempts:
                        raise RuntimeError("相机读取中断，多次重连失败")
                    with self.lock:
                        if generation == self.generation:
                            self.errors[name] = f"相机短暂丢帧，正在自动重连 ({reopen_attempts}/{max_reopen_attempts})"
                            self.reconnects[name] = self.reconnects.get(name, 0) + 1
                            self.lock.notify_all()
                    cap.release()
                    cap = None
                    if stop.wait(self._reopen_delay):
                        break
                    try:
                        cap = _open_capture(cv2)
                        consecutive_errors = 0
                        verified = False
                    except Exception:
                        continue
                    continue

                driver_stamp = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000
                if 0 < driver_stamp <= captured_at and captured_at - driver_stamp < .5:
                    captured_at = driver_stamp
                if frame.ndim == 3 and frame.shape == (HEIGHT, WIDTH, 3):
                    ok_enc, frame = cv2.imencode(".jpg", frame)
                    if not ok_enc:
                        consecutive_errors += 1
                        continue
                payload = frame.tobytes()
                if not payload.startswith(b"\xff\xd8"):
                    consecutive_errors += 1
                    with self.lock:
                        if generation == self.generation:
                            self.drops[name] = self.drops.get(name, 0) + 1
                    continue
                if not verified:
                    decoded = cv2.imdecode(frame.reshape(-1), cv2.IMREAD_COLOR)
                    if decoded is None or decoded.shape[:2] != (HEIGHT, WIDTH):
                        raise RuntimeError("相机实际图像不是 1280×720")
                    verified = True
                consecutive_errors = 0
                reopen_attempts = 0
                self.publish(name, (payload, captured_at, "image/jpeg"), generation)
        except Exception as exc:
            with self.lock:
                if generation == self.generation:
                    self.errors[name] = str(exc)
                    self.lock.notify_all()
        finally:
            if cap is not None:
                cap.release()

    def set_front_exposure(self, value):
        if self.mode != "hardware" or not self.status()["front"]["connected"] or self.front_source is None:
            raise ValueError("请先连接前视相机")
        if type(value) is not int or not 3 <= value <= 330:
            raise ValueError("曝光范围为 0.3–33 ms")
        source = self.front_source
        node = f"/dev/video{source}" if isinstance(source, int) else source
        try:
            for control in ("auto_exposure=1", f"exposure_time_absolute={value}"):
                subprocess.run(["v4l2-ctl", "-d", node, "-c", control], check=True, timeout=2, capture_output=True)
            result = subprocess.check_output(["v4l2-ctl", "-d", node, "-C", "exposure_time_absolute"], text=True, timeout=2)
            self.front_exposure = int(result.strip().split(":")[-1])
        except (OSError, subprocess.SubprocessError, ValueError) as exc:
            raise ValueError("前视相机未确认曝光设置") from exc

    def publish(self, name, frame, generation):
        with self.lock:
            if generation != self.generation:
                return
            self.caches[name] = frame
            self.history.setdefault(name, deque(maxlen=15)).append(frame)
            self.times.setdefault(name, deque(maxlen=61)).append(frame[1])
            self.errors.pop(name, None)
            self.lock.notify_all()

    def next_preview(self, name, last, generation):
        with self.lock:
            self.lock.wait_for(lambda: self.generation != generation or name in self.errors
                               or (name in self.caches and self.caches[name][1] > last), timeout=1)
            frame = self.caches.get(name)
            if self.generation == generation and frame and frame[1] > last and time.monotonic() - frame[1] < .5:
                return frame

    def record_frame(self, name, target, last):
        # Select a distinct capture near the 30 Hz dataset timestamp. Retain both
        # sides of the target to absorb scheduler and unsynchronised UVC jitter,
        # and accept a fresh post-target capture within 2/FPS of `last` so slow
        # cameras can re-anchor phase instead of failing on cumulative drift.
        period = 1 / FPS
        with self.lock:
            self.lock.wait_for(lambda: name in self.errors or not self.active or
                               (name in self.caches and self.caches[name][1] >= target - .5 * period
                                and self.caches[name][1] > last),
                               timeout=max(0, target + 2 * period - time.monotonic()))
            if name in self.errors or not self.active:
                return None
            history = self.history.get(name, ())
            choices = [f for f in history if f[1] > last and abs(f[1] - target) <= period]
            if not choices:
                choices = [
                    f for f in history
                    if f[1] > last and (f[1] - last <= 2.0 * period if last > 0 else abs(f[1] - target) <= 2.0 * period)
                ]
            return min(choices, key=lambda f: abs(f[1] - target), default=None)

    def _fps(self, name):
        times = self.times.get(name)
        if times and len(times) > 1 and times[-1] > times[0]:
            return round((len(times) - 1) / (times[-1] - times[0]), 1)

    def frame(self, name, joints, max_age=0.5):
        if name not in ("front", "wrist"):
            return None
        if self.mode == "mock":
            if not self.active:
                return None
            return simulated_png(joints, name), time.monotonic(), "image/png"
        with self.lock:
            frame = self.caches.get(name)
        if not frame or time.monotonic() - frame[1] > max_age:
            return None
        return frame

    def frame_with_age(self, name, joints):
        """Return (payload, captured_at, mime, age_s) for the latest frame if available."""
        if name not in ("front", "wrist"):
            return None
        if self.mode == "mock":
            if not self.active:
                return None
            now = time.monotonic()
            return simulated_png(joints, name), now, "image/png", 0.0
        with self.lock:
            frame = self.caches.get(name)
        if not frame:
            return None
        age = max(0.0, time.monotonic() - frame[1])
        return frame[0], frame[1], frame[2], age

    def status(self):
        now = time.monotonic()
        with self.lock:
            return {name: {"connected": self.active and (self.mode == "mock" or
                          (name in self.caches and now - self.caches[name][1] <= .5)),
                          "simulated": self.mode == "mock", "error": self.errors.get(name),
                          "frame_age_ms": (round(max(0, now - self.caches[name][1]) * 1000, 1)
                                           if self.active and name in self.caches else None),
                          "capture_fps": self._fps(name),
                          "drops": self.drops.get(name, 0),
                          "reconnects": self.reconnects.get(name, 0)}
                    for name in ("front", "wrist")}

    def close(self):
        self.front_exposure = None
        self.front_source = None
        for stop in self.stops:
            stop.set()
        self.stops = []
        with self.lock:
            self.generation += 1
            self.caches = {}
            self.errors = {}
            self.drops = {}
            self.reconnects = {}
            self.history.clear()
            self.times.clear()
            self.lock.notify_all()
        self.active = False
        for worker in self.workers:
            worker.join(timeout=1)
        self.workers = [worker for worker in self.workers if worker.is_alive()]
