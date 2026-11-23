"""Read-only V4L2 discovery and validation of camera role selections."""
from __future__ import annotations

import os
import re
import struct
from pathlib import Path


def _read_capabilities(path):
    import fcntl

    buffer = bytearray(104)  # struct v4l2_capability, Linux UAPI.
    descriptor = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
    try:
        fcntl.ioctl(descriptor, 0x80685600, buffer, True)  # VIDIOC_QUERYCAP
    finally:
        os.close(descriptor)
    fields = struct.unpack("=16s32s32sIII3I", buffer)
    capabilities = fields[5] if fields[4] & 0x80000000 else fields[4]
    decode = lambda value: value.split(b"\0", 1)[0].decode(errors="replace")
    return {"name": decode(fields[1]), "bus": decode(fields[2]),
            "capture": bool(capabilities & (0x1 | 0x1000)) and bool(capabilities & 0x04000000)}


def discover_cameras(dev_root=Path("/dev"), sys_root=Path("/sys/class/video4linux")):
    """List capture nodes, never streaming or returning metadata-only nodes."""
    dev_root, sys_root = Path(dev_root), Path(sys_root)
    aliases = {}
    # Prefer a camera's own identity; USB port identity is the second choice.
    for directory in ("by-id", "by-path"):
        for link in sorted((dev_root / "v4l" / directory).glob("*")):
            try:
                if link.is_symlink():
                    aliases.setdefault(str(link.resolve()), str(link))
            except OSError:
                continue
    cameras = []
    nodes = [node for node in sys_root.glob("video*") if re.fullmatch(r"video\d+", node.name)]
    for node in sorted(nodes, key=lambda item: int(item.name[5:])):
        path = dev_root / node.name
        try:
            info = _read_capabilities(path)
            if not info["capture"]:
                continue
            parts = [part.strip() for part in info["name"].split(":")]
            name = parts[0] if len(parts) == 2 and parts[0] == parts[1] else info["name"]
            cameras.append({"id": aliases.get(str(path.resolve()), str(path)), "path": str(path),
                            "index": int(node.name[5:]), "name": name or node.name, "bus": info["bus"]})
        except (OSError, ImportError, ValueError):
            continue
    return cameras


def _camera_match(value, cameras):
    return next((camera for camera in cameras
                 if (type(value) is int and camera["index"] == value)
                 or (isinstance(value, str) and camera["id"] == value)), None)


def resolve_camera_source(value, cameras=None):
    """Keep legacy integer configs; stable paths must be in the scanned inventory."""
    if type(value) is int and 0 <= value <= 16:
        return value
    if isinstance(value, str):
        camera = _camera_match(value, discover_cameras() if cameras is None else cameras)
        if camera:
            return camera["id"]
        raise ValueError("所选相机未连接，请刷新设备")
    raise ValueError("相机选择无效")


def validate_camera_config(config, cameras=None):
    if not isinstance(config, dict) or any(role not in ("front", "wrist") for role in config):
        raise ValueError("相机设置格式无效")
    cameras = discover_cameras() if cameras is None else cameras
    physical = set()
    for value in config.values():
        source = resolve_camera_source(value, cameras)
        camera = _camera_match(value, cameras)
        identity = camera["path"] if camera else source
        if identity in physical:
            raise ValueError("两路相机需要选择不同的设备")
        physical.add(identity)
    return dict(config)
