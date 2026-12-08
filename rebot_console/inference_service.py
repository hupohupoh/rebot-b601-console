"""Jetson-side driver for the two SSH-forwarded policy services."""
import json
import os
from pathlib import Path
import re
import subprocess
from urllib.parse import urlsplit

from .control import ControlError
from .inference_connection import endpoint, transport_for


MODELS = {
    18065: "pi05_005000",
    18067: "smolvla_005000",
    18068: "pi05_v3_001500",
    18069: "pi05_v3_002500",
}
HELPER = Path(__file__).resolve().parents[1] / "scripts/remote_vla_service.py"


def _control_socket():
    runtime = os.environ.get("XDG_RUNTIME_DIR")
    if not runtime and hasattr(os, "getuid"):
        runtime = f"/run/user/{os.getuid()}"
    return Path(runtime) / "rebot-wmh.sock" if runtime else None


def managed_model(url):
    _, port = endpoint(url)
    if transport_for(url) == "ssh" and urlsplit(url).scheme == "http":
        return MODELS.get(port)
    return None


def service_command(action, model, gpu_uuid=None):
    if action not in ("start", "stop", "status", "gpus") or model not in MODELS.values():
        raise ControlError("未配置该模型的远端管理")
    if gpu_uuid is not None and (action != "start" or not isinstance(gpu_uuid, str)
                                 or not re.fullmatch(r"GPU-[0-9a-f-]{36}", gpu_uuid)):
        raise ControlError("显卡编号无效")
    try:
        source = HELPER.read_text(encoding="utf-8")
        cmd = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=15"]
        socket_path = _control_socket()
        if socket_path is not None and socket_path.exists():
            cmd.extend(["-S", str(socket_path)])
        cmd.extend(["wmh", "python3", "-", action, model, *([gpu_uuid] if gpu_uuid else [])])
        result = subprocess.run(cmd,
                                input="SOURCE = " + ascii(source) + "\n" + source,
                                capture_output=True, encoding="utf-8", timeout=45)
        if not result.stdout.strip():
            raise ControlError(result.stderr.strip() or "服务器未返回模型服务状态")
        status = json.loads(result.stdout)
        if result.returncode:
            raise ControlError(str(status.get("error") or result.stderr.strip()))
        return status
    except (OSError, subprocess.TimeoutExpired, json.JSONDecodeError) as exc:
        raise ControlError(f"远端模型服务请求失败：{exc}") from exc
