"""Establish and verify the transport separately from a policy's /health response."""
import socket
import subprocess
import sys
import tempfile
from pathlib import Path
from urllib.parse import urlsplit

from .control import ControlError


TUNNEL_SCRIPT = Path(__file__).resolve().parents[1] / "scripts/connect_inference_jetson.sh"


def endpoint(url):
    parsed = urlsplit(url)
    try:
        port = parsed.port
    except ValueError as exc:
        raise ControlError("推理服务端口无效") from exc
    if not parsed.hostname or port == 0:
        raise ControlError("推理服务地址缺少有效的主机或端口")
    return parsed.hostname, port or (443 if parsed.scheme == "https" else 80)


def transport_for(url):
    host, port = endpoint(url)
    if sys.platform.startswith("linux") and host in ("127.0.0.1", "localhost") and port in (18065, 18067, 18068, 18069):
        return "ssh"
    return "tcp"


def verify_transport(url, transport, establish=False):
    host, port = endpoint(url)
    if transport == "ssh":
        args = ["bash", str(TUNNEL_SCRIPT)]
        if not establish:
            args.append("--check")
        # A detached ControlMaster must not inherit a captured output pipe.
        try:
            with tempfile.TemporaryFile() as diagnostic:
                result = subprocess.run(args, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                        stderr=diagnostic, timeout=22 if establish else 3)
                if result.returncode:
                    diagnostic.seek(0)
                    detail = diagnostic.read(1024).decode(errors="replace").strip()
                    raise ControlError("wmh 的 SSH 转发未连接" + ("：" + detail if detail else ""))
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise ControlError(f"无法连接 wmh 的 SSH 转发：{exc}") from exc
    try:
        with socket.create_connection((host, port), timeout=2):
            pass
    except (OSError, UnicodeError) as exc:
        raise ControlError(f"无法连接 {host}:{port}：{exc}") from exc
