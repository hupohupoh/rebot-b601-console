"""Read-only feedback from the Jetson's isolated DaMiao SDK environment."""
import json
from collections import deque
import subprocess
import threading
import time
from pathlib import Path

from .control import ControlError


class JointMonitor:
    def __init__(self):
        self.python = Path.home() / "rebot_console_data/diagnostics/dmcan-2.1/venv/bin/python"
        self.process = None
        self.sample = None
        self.history = deque(maxlen=12)
        self.error = None
        self.lock = threading.Lock()

    def start(self):
        with self.lock:
            if self.process and self.process.poll() is None:
                return
            if not self.python.is_file():
                raise ControlError("未找到达妙只读 SDK 环境")
            script = Path(__file__).resolve().parents[1] / "scripts/check_dm_can.py"
            proc = subprocess.Popen([str(self.python), "-u", str(script), "--stream"],
                                    stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                    encoding="utf-8", start_new_session=True)
            self.process, self.sample, self.error = proc, None, None
            self.history.clear()
            threading.Thread(target=self._read, args=(proc,), daemon=True).start()

    def _read(self, proc):
        with proc.stdout:
            for line in proc.stdout:
                if not line.startswith("{"):  # Vendor library also logs to stdout.
                    continue
                packet = json.loads(line)
                with self.lock:
                    if self.process is not proc:
                        break
                    if "error" in packet:
                        self.error, self.sample = packet["error"], None
                    else:
                        self.sample = packet
                        self.history.append(packet)
        code = proc.wait()
        with self.lock:
            proc.stdin.close()
            if self.process is proc and code and not self.error:
                self.error = "读取进程已退出，请检查调试器后重试"

    def snapshot(self):
        with self.lock:
            active = self.process is not None and self.process.poll() is None
            age = time.monotonic() - self.sample["sampled"] if self.sample else None
            fresh = active and age is not None and 0 <= age < 0.6
            return {"active": active, "angles": self.sample["angles"] if fresh else None,
                    "stamps": self.sample["stamps"] if fresh else None,
                    "age_ms": round(age * 1000) if fresh else None,
                    "error": self.error or ("关节反馈超时" if active and self.sample and not fresh else None)}

    def stop(self):
        with self.lock:
            proc = self.process
            if proc:
                proc.stdin.close()  # EOF also releases the adapter if the parent exits.
        if proc:
            try:
                proc.wait(timeout=12)
            except subprocess.TimeoutExpired as exc:
                raise ControlError("调试器仍在释放，请稍后重试") from exc
        with self.lock:
            self.process = self.sample = self.error = None

    def sample_near(self, target, last, tolerance):
        with self.lock:
            if not self.process or self.process.poll() is not None or self.error:
                return None
            choices = [s for s in self.history if s["sampled"] > last and abs(s["sampled"] - target) <= tolerance]
            return min(choices, key=lambda s: abs(s["sampled"] - target), default=None)
