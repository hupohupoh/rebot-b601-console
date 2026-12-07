"""HTTP/NPZ and JSON policy client for remote B601-DM VLA inference servers."""
from __future__ import annotations

import base64
import io
import json
import math
import time
import urllib.error
import urllib.request
from urllib.parse import urlsplit

from .control import ControlError, finite_vector, validate_pose

DEFAULT_HOME_POSE = [0.0, -0.7, -1.0, 0.0, 0.2, 0.0, 1.0]

DEFAULT_VLA_CONFIG = {
    "server_url": "http://127.0.0.1:18065",
    "protocol": "b601_npz",
    "model_name": "pi05_005000",
    "front_camera_key": "external",
    "image_width": 1280,
    "image_height": 720,
    "image_resize_mode": "letterbox",
    "task": "Pick up the white block and place it on A1.",
    "control_hz": 30.0,
    "replan_interval": 15,
    "prefetch_lead": 5,
    "policy_kp_scale": 1.0,
    "policy_kd_scale": 1.0,
    "policy_velocity_enabled": True,
    "policy_torque_cap_nm": 20.0,
    "policy_speed_limit_rad_s": 1.5,
    "max_current_offset_deg": 0.0,
    "max_step_delta": 0.05,
    "max_initial_jump": 0.35,
    "limit_violation_abort_rad": 0.30,
    "request_timeout_s": 2.0,
    "stale_timeout_s": 1.5,
    "camera_stale_grace_s": 1.0,
    "camera_lost_hold_s": 3.0,
    "max_consecutive_failures": 2,
    "max_steps": 900,
    "seed": 0,
    "go_home_first": False,
    "home_pose": list(DEFAULT_HOME_POSE),
}


def _finite_number(value, label, minimum=None, maximum=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ControlError(f"{label} 必须是有限数值")
    number = float(value)
    if minimum is not None and number < minimum:
        raise ControlError(f"{label} 不能小于 {minimum}")
    if maximum is not None and number > maximum:
        raise ControlError(f"{label} 不能大于 {maximum}")
    return number


def _bounded_int(value, label, minimum, maximum):
    if isinstance(value, bool) or not isinstance(value, int):
        if isinstance(value, float) and value.is_integer():
            value = int(value)
        else:
            raise ControlError(f"{label} 必须是整数")
    if value < minimum or value > maximum:
        raise ControlError(f"{label} 需要在 {minimum} 到 {maximum} 之间")
    return int(value)


def validate_server_url(url):
    if not isinstance(url, str):
        raise ControlError("推理服务地址格式无效")
    if any(ch in ("\r", "\n", "\t") or ord(ch) < 32 for ch in url):
        raise ControlError("推理服务地址不能包含换行或控制字符")
    cleaned = url.strip().rstrip("/")
    if not cleaned or any(ch.isspace() for ch in cleaned):
        raise ControlError("推理服务地址不能包含空白或控制字符")
    parsed = urlsplit(cleaned)
    if parsed.scheme not in ("http", "https") or not parsed.netloc:
        raise ControlError("推理服务地址必须为 http:// 或 https://")
    return cleaned


def validate_vla_config(config):
    """Validate autonomous VLA rollout configuration, failing closed on invalid inputs."""
    if not isinstance(config, dict):
        raise ControlError("VLA 参数格式无效")
    merged = {**DEFAULT_VLA_CONFIG, **config}
    server_url = validate_server_url(merged["server_url"])
    protocol = merged["protocol"]
    if protocol not in ("b601_npz", "json_b64"):
        raise ControlError("推理协议仅支持 b601_npz 或 json_b64")
    model_name = str(merged["model_name"]).strip()
    if not model_name or len(model_name) > 120:
        raise ControlError("模型名称长度应为 1–120 字符")
    front_camera_key = merged["front_camera_key"]
    if front_camera_key not in ("external", "front"):
        raise ControlError("前视图像字段名仅支持 external 或 front")
    image_width = _bounded_int(merged["image_width"], "image_width", 64, 1920)
    image_height = _bounded_int(merged["image_height"], "image_height", 64, 1080)
    image_resize_mode = merged["image_resize_mode"]
    if image_resize_mode not in ("letterbox", "stretch"):
        raise ControlError("图像缩放模式仅支持 letterbox 或 stretch")
    task = str(merged["task"]).strip()
    if not task or len(task) > 500:
        raise ControlError("VLA 任务指令长度应为 1–500 字符")
    control_hz = _finite_number(merged["control_hz"], "control_hz", 1.0, 50.0)
    replan_interval = _bounded_int(merged["replan_interval"], "replan_interval", 1, 50)
    prefetch_lead = _bounded_int(merged["prefetch_lead"], "prefetch_lead", 0, max(0, replan_interval - 1))
    max_current_offset_deg = _finite_number(
        merged["max_current_offset_deg"], "相对当前角度限幅", 0.0, 30.0
    )
    max_step_delta = _finite_number(merged["max_step_delta"], "max_step_delta", 0.002, 0.25)
    max_initial_jump = _finite_number(merged["max_initial_jump"], "max_initial_jump", 0.02, 1.5)
    limit_violation_abort_rad = _finite_number(
        merged["limit_violation_abort_rad"], "limit_violation_abort_rad", 0.01, 1.0
    )
    request_timeout_s = _finite_number(merged["request_timeout_s"], "request_timeout_s", 0.1, 15.0)
    stale_timeout_s = _finite_number(merged["stale_timeout_s"], "stale_timeout_s", 0.2, 15.0)
    camera_stale_grace_s = _finite_number(merged["camera_stale_grace_s"], "camera_stale_grace_s", 0.1, 5.0)
    camera_lost_hold_s = _finite_number(merged["camera_lost_hold_s"], "camera_lost_hold_s", 0.5, 15.0)
    if camera_lost_hold_s < camera_stale_grace_s:
        raise ControlError("camera_lost_hold_s 不能小于 camera_stale_grace_s")
    max_consecutive_failures = _bounded_int(
        merged["max_consecutive_failures"], "max_consecutive_failures", 1, 10
    )
    max_steps = _bounded_int(merged["max_steps"], "max_steps", 1, 10000)
    seed = _bounded_int(merged["seed"], "seed", 0, 2**31 - 1)
    go_home_first = merged["go_home_first"]
    if type(go_home_first) is not bool:
        raise ControlError("go_home_first 必须为布尔值")
    home_pose = validate_pose(merged["home_pose"])
    velocity_enabled = merged["policy_velocity_enabled"]
    if type(velocity_enabled) is not bool:
        raise ControlError("目标速度开关必须为布尔值")
    return {
        "server_url": server_url,
        "protocol": protocol,
        "model_name": model_name,
        "front_camera_key": front_camera_key,
        "image_width": image_width,
        "image_height": image_height,
        "image_resize_mode": image_resize_mode,
        "task": task,
        "control_hz": round(control_hz, 3),
        "replan_interval": replan_interval,
        "prefetch_lead": prefetch_lead,
        "policy_kp_scale": _finite_number(merged["policy_kp_scale"], "KP 倍率", 0.5, 20.0),
        "policy_kd_scale": _finite_number(merged["policy_kd_scale"], "KD 倍率", 0.5, 2.0),
        "policy_velocity_enabled": velocity_enabled,
        "policy_torque_cap_nm": _finite_number(merged["policy_torque_cap_nm"], "六轴力矩上限", 1.0, 20.0),
        "policy_speed_limit_rad_s": _finite_number(merged["policy_speed_limit_rad_s"], "六轴角速度上限", 0.1, 1.5),
        "max_current_offset_deg": round(max_current_offset_deg, 3),
        "max_step_delta": round(max_step_delta, 4),
        "max_initial_jump": round(max_initial_jump, 4),
        "limit_violation_abort_rad": round(limit_violation_abort_rad, 4),
        "request_timeout_s": round(request_timeout_s, 3),
        "stale_timeout_s": round(stale_timeout_s, 3),
        "camera_stale_grace_s": round(camera_stale_grace_s, 3),
        "camera_lost_hold_s": round(camera_lost_hold_s, 3),
        "max_consecutive_failures": max_consecutive_failures,
        "max_steps": max_steps,
        "seed": seed,
        "go_home_first": go_home_first,
        "home_pose": home_pose,
    }


def decode_rgb_array(payload_bytes, width=1280, height=720, resize_mode="letterbox"):
    """Decode JPEG/PNG camera bytes into an RGB uint8 numpy array of shape (height, width, 3)."""
    import numpy as np

    if not isinstance(payload_bytes, (bytes, bytearray)) or not payload_bytes:
        raise ControlError("相机图像字节为空")
    try:
        from PIL import Image

        with Image.open(io.BytesIO(payload_bytes)) as img:
            rgb = img.convert("RGB")
            if rgb.size != (width, height):
                if resize_mode == "letterbox":
                    scale = min(width / rgb.width, height / rgb.height)
                    new_w = max(1, int(round(rgb.width * scale)))
                    new_h = max(1, int(round(rgb.height * scale)))
                    resized = rgb.resize((new_w, new_h), Image.Resampling.BILINEAR)
                    canvas = Image.new("RGB", (width, height), (0, 0, 0))
                    canvas.paste(resized, ((width - new_w) // 2, (height - new_h) // 2))
                    rgb = canvas
                else:
                    rgb = rgb.resize((width, height), Image.Resampling.BILINEAR)
            arr = np.asarray(rgb, dtype=np.uint8)
            return np.ascontiguousarray(arr)
    except ImportError:
        import cv2

        buf = np.frombuffer(payload_bytes, dtype=np.uint8)
        bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if bgr is None:
            raise ControlError("无法解码相机图像")
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        src_h, src_w = rgb.shape[:2]
        if (src_w, src_h) != (width, height):
            if resize_mode == "letterbox":
                scale = min(width / src_w, height / src_h)
                new_w = max(1, int(round(src_w * scale)))
                new_h = max(1, int(round(src_h * scale)))
                resized = cv2.resize(rgb, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
                canvas = np.zeros((height, width, 3), dtype=np.uint8)
                y0 = (height - new_h) // 2
                x0 = (width - new_w) // 2
                canvas[y0:y0 + new_h, x0:x0 + new_w] = resized
                rgb = canvas
            else:
                rgb = cv2.resize(rgb, (width, height), interpolation=cv2.INTER_LINEAR)
        return np.ascontiguousarray(rgb, dtype=np.uint8)


def encode_jpeg_bytes(rgb_array, quality=85):
    """Encode an RGB uint8 numpy array into compact JPEG bytes for JSON transport."""
    try:
        from PIL import Image

        buf = io.BytesIO()
        Image.fromarray(rgb_array, mode="RGB").save(buf, format="JPEG", quality=quality)
        return buf.getvalue()
    except ImportError:
        import cv2

        bgr = cv2.cvtColor(rgb_array, cv2.COLOR_RGB2BGR)
        ok, encoded = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        if not ok:
            raise ControlError("JPEG 编码失败")
        return encoded.tobytes()


def validate_action_chunk(raw_actions):
    """Validate policy action chunk: non-empty list of finite 7D vectors."""
    if not isinstance(raw_actions, list) or not raw_actions:
        raise ControlError("推理服务未返回有效动作序列")
    chunk = []
    for step in raw_actions:
        chunk.append(finite_vector(step, 7))
    return chunk


class PolicyClient:
    """Client for remote VLA policy inference servers (`b601_npz` or `json_b64`)."""

    def health(self, server_url, timeout=2.0):
        base = validate_server_url(server_url)
        last_exc = None
        for suffix in ("/health", "/"):
            req = urllib.request.Request(base + suffix, method="GET")
            try:
                with urllib.request.urlopen(req, timeout=timeout) as resp:
                    payload = json.loads(resp.read().decode("utf-8"))
                if isinstance(payload, dict):
                    return payload
                raise ControlError("推理服务健康检查返回格式无效")
            except urllib.error.HTTPError as exc:
                last_exc = exc
                if exc.code == 404 and suffix == "/health":
                    continue
                raise ControlError(f"推理服务返回 HTTP {exc.code}") from exc
            except (OSError, ValueError) as exc:
                last_exc = exc
                break
        raise ControlError(f"无法连接推理服务 {base}: {last_exc}")

    def predict(self, config, state, front_bytes, wrist_bytes, reset=False):
        import numpy as np

        state_vec = finite_vector(state, 7)
        width = int(config["image_width"])
        height = int(config["image_height"])
        resize_mode = config["image_resize_mode"]
        front_rgb = decode_rgb_array(front_bytes, width, height, resize_mode)
        wrist_rgb = decode_rgb_array(wrist_bytes, width, height, resize_mode)
        front_key = config["front_camera_key"]
        protocol = config["protocol"]
        timeout = float(config["request_timeout_s"])
        base = validate_server_url(config["server_url"])

        if protocol == "b601_npz":
            buf = io.BytesIO()
            payload_arrays = {
                "model": np.array(config["model_name"]),
                "seed": np.array(int(config["seed"]), dtype=np.int64),
                "reset": np.array(bool(reset)),
                "task": np.array(config["task"]),
                "state": np.asarray(state_vec, dtype=np.float32),
                front_key: front_rgb,
                "wrist": wrist_rgb,
            }
            np.savez(buf, **payload_arrays)
            body = buf.getvalue()
            url = base + "/"
            headers = {"Content-Type": "application/octet-stream"}
        else:
            front_b64 = base64.b64encode(encode_jpeg_bytes(front_rgb)).decode("ascii")
            wrist_b64 = base64.b64encode(encode_jpeg_bytes(wrist_rgb)).decode("ascii")
            body = json.dumps(
                {
                    "model": config["model_name"],
                    "seed": int(config["seed"]),
                    "reset": bool(reset),
                    "task": config["task"],
                    "state": state_vec,
                    "images": {front_key: front_b64, "wrist": wrist_b64},
                },
                allow_nan=False,
            ).encode("utf-8")
            url = base + "/predict"
            headers = {"Content-Type": "application/json"}

        req = urllib.request.Request(url, data=body, headers=headers, method="POST")
        sent = time.monotonic()
        try:
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                response_body = resp.read()
            roundtrip_ms = (time.monotonic() - sent) * 1000
            data = json.loads(response_body.decode("utf-8"))
        except urllib.error.HTTPError as exc:
            detail = exc.read().decode("utf-8", errors="replace").strip()
            raise ControlError(f"推理请求失败 (HTTP {exc.code}): {detail[:200]}") from exc
        except (OSError, TimeoutError, ValueError) as exc:
            raise ControlError(f"推理通信超时或失败: {exc}") from exc

        if not isinstance(data, dict):
            raise ControlError("推理服务返回格式无效")
        actions = validate_action_chunk(data.get("actions"))
        return {
            "actions": actions,
            "inference_s": float(data["inference_s"]) if data.get("inference_s") is not None else None,
            "roundtrip_ms": round(roundtrip_ms, 1),
            "model": str(data.get("model") or config["model_name"]),
        }
