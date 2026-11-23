"""Non-blocking camera caches and clearly synthetic PNG frames."""
from __future__ import annotations

import math
import struct
import threading
import time
import zlib

from .devices import discover_cameras, resolve_camera_source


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
    def __init__(self):
        self.mode = "mock"
        self.active = False
        self.caches = {}
        self.errors = {}
        self.stops = []
        self.workers = []
        self.generation = 0
        self.lock = threading.Lock()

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
                stop = threading.Event()
                self.stops.append(stop)
                worker = threading.Thread(target=self._capture, args=(name, index, stop, self.generation), daemon=True)
                self.workers.append(worker)
                worker.start()

    def _capture(self, name, index, stop, generation):
        cap = None
        try:
            import cv2
            cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            cap.set(cv2.CAP_PROP_FPS, 30)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if not cap.isOpened():
                raise RuntimeError(f"相机 {index} 无法打开")
            while not stop.is_set():
                ok, frame = cap.read()
                captured_at = time.monotonic()
                if not ok:
                    raise RuntimeError("相机读取中断")
                ok, buffer = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
                if not ok:
                    raise RuntimeError("相机图像编码失败")
                with self.lock:
                    if stop.is_set() or generation != self.generation:
                        return
                    self.caches[name] = (buffer.tobytes(), captured_at, "image/jpeg")
                    self.errors.pop(name, None)
        except Exception as exc:
            with self.lock:
                if generation == self.generation:
                    self.errors[name] = str(exc)
        finally:
            if cap is not None:
                cap.release()

    def frame(self, name, joints):
        if name not in ("front", "wrist"):
            return None
        if self.mode == "mock":
            if not self.active:
                return None
            return simulated_png(joints, name), time.monotonic(), "image/png"
        with self.lock:
            frame = self.caches.get(name)
        if not frame or time.monotonic() - frame[1] > .5:
            return None
        return frame

    def status(self):
        now = time.monotonic()
        with self.lock:
            return {name: {"connected": self.active and (self.mode == "mock" or
                          (name in self.caches and now - self.caches[name][1] <= .5)),
                          "simulated": self.mode == "mock", "error": self.errors.get(name)}
                    for name in ("front", "wrist")}

    def close(self):
        for stop in self.stops:
            stop.set()
        self.stops = []
        with self.lock:
            self.generation += 1
            self.caches = {}
            self.errors = {}
        self.active = False
        for worker in self.workers:
            worker.join(timeout=1)
        self.workers = [worker for worker in self.workers if worker.is_alive()]
