"""Loopback-only HTTP application; use SSH port forwarding for access."""
from __future__ import annotations

import argparse
import hmac
import json
import mimetypes
import secrets
import signal
import struct
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from .app import ConsoleApp
from .devices import discover_cameras
from .monitor import MonitorRecordings
from .monitor_recording import MonitorRecorder


STATIC_ROUTES = {
    "/": "workbench.html", "/index.html": "workbench.html",
    "/teaching": "index.html", "/monitor": "monitor.html",
    **{"/" + filename: filename for filename in (
        "styles.css", "app.js", "monitor.css", "monitor.js", "workbench.css",
        "workbench.js", "workspace-home.js", "home.css", "replay.js", "replay.css",
        "workspace-settings.js", "settings.css", "workbench-mark.svg", "boardui/controls.css",
        "boardui/inter-latin.woff2", "boardui/jb-mono-latin.woff2",
    )},
}


class ConsoleServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def server_close(self):
        if hasattr(self, "recorder"):
            self.recorder.stop()
        super().server_close()


def make_server(app, host="127.0.0.1", port=8765):
    if host not in ("127.0.0.1", "localhost"):
        raise ValueError("服务只允许绑定本机；请使用 SSH 端口转发")
    recordings = MonitorRecordings(app.root, app.store)
    recorder = MonitorRecorder(app)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            if args and str(args[1:2]) not in ("('200',)",):
                sys.stderr.write(f"{self.address_string()} {fmt % args}\n")

        def send_bytes(self, payload, content_type, status=200):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Referrer-Policy", "no-referrer")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Content-Security-Policy", "default-src 'self'; img-src 'self' data:; style-src 'self'; script-src 'self'; connect-src 'self'; frame-ancestors 'none'")
            try:
                self.end_headers()
                self.wfile.write(payload)
            except ConnectionError:
                pass

        def json(self, obj, status=200):
            self.send_bytes(json.dumps(obj, ensure_ascii=False, allow_nan=False).encode("utf-8"),
                            "application/json; charset=utf-8", status)

        def do_GET(self):
            path = urlsplit(self.path).path
            try:
                if path == "/api/monitor/status":
                    self.json({"ok": True, "status": app.status(), "monitor_recording": recorder.status()})
                elif path == "/api/status":
                    self.json({"ok": True, "status": app.status()})
                elif path == "/api/vla/status":
                    self.json({"ok": True, "vla": app.vla.status(), "vla_config": dict(app.vla_config)})
                elif path == "/api/vla/gpus":
                    self.json({"ok": True, **app.vla_gpus()})
                elif path == "/api/monitor/recordings":
                    rollout = app.vla.status()
                    pending = rollout["running"] or rollout["saving_recording"]
                    clips = recordings.list()
                    if pending:
                        clips = [clip for clip in clips if clip["id"] != rollout["recording_id"]]
                    self.json({"ok": True, "recordings": clips, "pending": pending,
                               "pending_id": rollout["recording_id"] if pending else None,
                               "recording_error": rollout["recording_error"]})
                elif path.startswith("/api/monitor/recordings/"):
                    parts = path.removeprefix("/api/monitor/recordings/").split("/")
                    if len(parts) == 2:
                        recording, frames = recordings.describe(*parts)
                        self.json({"ok": True, "recording": recording, "frames": frames})
                    elif len(parts) == 4:
                        kind, identity, index, camera = parts
                        payload, content_type = recordings.image(kind, identity, int(index), camera)
                        self.send_bytes(payload, content_type)
                    else:
                        self.json({"ok": False, "error": "页面不存在"}, 404)
                elif path == "/api/episodes":
                    self.json({"ok": True, "episodes": app.store.list()})
                elif path.startswith("/api/episodes/"):
                    parts = path[len("/api/episodes/"):].split("/")
                    episode_id = parts[0]
                    meta = app.store.get(episode_id)
                    if len(parts) == 1:
                        self.json({"ok": True, "episode": meta})
                    elif len(parts) == 2 and parts[1] == "quality":
                        from .exporter import validate_episode
                        self.json({"ok": True, "report": validate_episode(app.store, episode_id)})
                    elif len(parts) == 2 and parts[1] == "preview":
                        if meta.get("status") == "recording":
                            raise ValueError("请先结束录制再预览")
                        query = parse_qs(urlsplit(self.path).query)
                        index = int(query.get("frame", ["0"])[0])
                        camera = query.get("camera", ["front"])[0]
                        if camera not in ("front", "wrist"):
                            raise ValueError("未知相机")
                        frames = app.store.read_frames(episode_id)
                        if not 0 <= index < len(frames):
                            raise ValueError("预览帧不存在")
                        relative = frames[index].get("images", {}).get(camera)
                        if not isinstance(relative, str):
                            raise ValueError("该相机没有录制画面")
                        directory = app.store.episode_path(episode_id)
                        image_path = (directory / relative).resolve()
                        if directory not in image_path.parents:
                            raise ValueError("图像路径无效")
                        image = image_path.read_bytes()
                        if image.startswith(b"\x89PNG\r\n\x1a\n"):
                            content_type = "image/png"
                        elif image.startswith(b"\xff\xd8\xff"):
                            content_type = "image/jpeg"
                        else:
                            raise ValueError("图像格式无效")
                        self.send_bytes(image, content_type)
                    else:
                        self.json({"ok": False, "error": "页面不存在"}, 404)
                elif path in ("/api/camera/front/stream", "/api/camera/wrist/stream"):
                    hub = app.cameras
                    name = path.split("/")[3]
                    generation = hub.generation
                    if not hub.active or hub.mode != "hardware":
                        self.json({"ok": False, "error": "实机相机未连接"}, 404)
                        return
                    self.send_response(200)
                    self.send_header("Content-Type", "application/octet-stream")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("X-Content-Type-Options", "nosniff")
                    self.end_headers()
                    last = 0
                    try:
                        self.connection.settimeout(2)
                        while (frame := hub.next_preview(name, last, generation)) is not None:
                            payload, last, _ = frame
                            self.wfile.write(struct.pack(">I", len(payload)) + payload)
                    except (TimeoutError, ConnectionError):
                        pass
                elif path in ("/api/camera/front", "/api/camera/wrist"):
                    name = path.rsplit("/", 1)[-1]
                    frame = app.cameras.frame(name, app.status()["joints"])
                    if not frame:
                        self.json({"ok": False, "error": "相机尚未连接或图像已过期"}, 404)
                    else:
                        self.send_bytes(frame[0], frame[2])
                elif path == "/api/devices":
                    serial = sorted(str(p) for pattern in ("ttyACM*", "ttyUSB*") for p in Path("/dev").glob(pattern))
                    choices = discover_cameras()
                    self.json({"ok": True, "serial": serial, "cameras": [camera["path"] for camera in choices],
                               "camera_devices": choices, "hardware": app.status()["hardware"]})
                elif path in STATIC_ROUTES:
                    filename = STATIC_ROUTES[path]
                    static = Path(__file__).parent / "static" / filename
                    if not static.is_file():
                        self.json({"ok": False, "error": "界面文件尚未安装完整"}, 503)
                    else:
                        payload = static.read_bytes()
                        if static.suffix == ".html":
                            payload = payload.replace(b"__REBOT_TOKEN__", self.server.token.encode())
                        types = {".html": "text/html; charset=utf-8", ".css": "text/css; charset=utf-8",
                                 ".js": "text/javascript; charset=utf-8", ".svg": "image/svg+xml",
                                 ".woff2": "font/woff2"}
                        self.send_bytes(payload, types[static.suffix])
                else:
                    self.json({"ok": False, "error": "页面不存在"}, 404)
            except (ValueError, KeyError, OSError) as exc:
                self.json({"ok": False, "error": str(exc)}, 400)

        def do_POST(self):
            if urlsplit(self.path).path != "/api/command":
                self.json({"ok": False, "error": "操作地址不存在"}, 404)
                return
            token = self.headers.get("X-Rebot-Token", "")
            origin = self.headers.get("Origin")
            if not hmac.compare_digest(token, self.server.token):
                self.json({"ok": False, "error": "页面会话已过期，请刷新页面"}, 403)
                return
            if origin and (urlsplit(origin).scheme not in ("http", "https") or
                           urlsplit(origin).netloc != self.headers.get("Host")):
                self.json({"ok": False, "error": "跨站操作已拒绝"}, 403)
                return
            if self.headers.get_content_type() != "application/json":
                self.json({"ok": False, "error": "操作需要 JSON 格式"}, 415)
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 1024 * 1024:
                    raise ValueError("操作请求大小无效")
                message = json.loads(self.rfile.read(length))
                if not isinstance(message, dict) or not isinstance(message.get("action"), str):
                    raise ValueError("缺少操作名称")
                action = message.pop("action")
                if action in ("demo", "mock_pose") or (action == "connect" and message.get("mode") != "hardware"):
                    raise ValueError("此控制台仅支持实机操作")
                if action == "monitor_record_start":
                    self.json({"ok": True, "monitor_recording": recorder.start(message.get("follow_vla") is True)})
                elif action == "monitor_record_stop":
                    self.json({"ok": True, "monitor_recording": recorder.stop()})
                elif action == "clear_error":
                    status = app.command(action, **message)
                    self.json({"ok": True, "status": status, "monitor_recording": recorder.clear_error()})
                else:
                    self.json({"ok": True, "status": app.command(action, **message)})
            except (ValueError, KeyError, TypeError, OSError) as exc:
                app.last_error = str(exc)
                self.json({"ok": False, "error": str(exc)}, 400)
            except Exception as exc:
                app.last_error = f"操作未完成：{exc}"
                self.json({"ok": False, "error": app.last_error}, 500)

    server = ConsoleServer((host, port), Handler)
    server.token = secrets.token_urlsafe(32)
    server.recorder = recorder
    return server


def main(argv=None):
    parser = argparse.ArgumentParser(description="reBot B601-DM 中文示教控制台")
    parser.add_argument("--host", default="127.0.0.1", choices=["127.0.0.1", "localhost"])
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--data-dir", default="./console_data")
    parser.add_argument("--hardware-config")
    parser.add_argument("--allow-hardware", action="store_true")
    args = parser.parse_args(argv)
    app = ConsoleApp(args.data_dir, args.hardware_config, args.allow_hardware)
    server = make_server(app, args.host, args.port)
    print(f"reBot Console ready: http://{args.host}:{server.server_port} — 默认模拟，不会自动连接电机", flush=True)
    previous_sigterm = signal.getsignal(signal.SIGTERM) if hasattr(signal, "SIGTERM") else None
    if hasattr(signal, "SIGTERM"):
        def _stop_on_sigterm(_signum, _frame):
            raise SystemExit(0)
        signal.signal(signal.SIGTERM, _stop_on_sigterm)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if hasattr(signal, "SIGTERM") and previous_sigterm is not None:
            signal.signal(signal.SIGTERM, previous_sigterm)
        server.server_close()
        app.close()


if __name__ == "__main__":
    main()
