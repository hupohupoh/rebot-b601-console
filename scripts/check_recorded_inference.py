"""Send three paired observations from a historical Jetson recording to the ready model."""
import argparse
import io
import json
import math
from pathlib import Path
from urllib.request import urlopen

from PIL import Image

from rebot_console.monitor import MonitorRecordings, OPEN_RAD
from rebot_console.storage import EpisodeStore
from rebot_console.vla_client import PolicyClient, validate_vla_config


def status():
    with urlopen("http://127.0.0.1:8765/api/status", timeout=3) as response:
        state = json.load(response)["status"]
    if state["powered"] or state["vla"]["running"]:
        raise RuntimeError("历史录像验证需要机械臂失能，且没有正在运行的推理任务")
    return state


def check(root, identity):
    before = status()
    service = before.get("vla_service")
    if not service or service["phase"] not in ("ready", "external"):
        raise RuntimeError("请先在工作台连接服务器并启动模型")
    records = MonitorRecordings(root, EpisodeStore(root / "episodes"))
    entry, frames = records.describe("recording", identity)
    config = validate_vla_config({**before["vla_config"], "server_url": service["url"],
                                  "model_name": service["model_name"], "task": entry["title"],
                                  "request_timeout_s": 15})
    client = PolicyClient()
    usable = [i for i, frame in enumerate(frames)
              if frame["joints"] and set(frame["cameras"]) == {"front", "wrist"}]
    if not usable:
        raise ValueError("录像没有同时包含双路画面与关节反馈的帧")
    output = []
    for index in sorted({usable[0], usable[len(usable) // 2], usable[-1]}):
        frame = frames[index]
        state = [*frame["joints"][:6], min(1.0, max(0.0, frame["joints"][-1] / OPEN_RAD))]
        front, wrist = (records.image("recording", identity, index, role)[0] for role in ("front", "wrist"))
        result = client.predict(config, state, front, wrist, reset=True)
        actions = result["actions"]
        if result["model"] != config["model_name"]:
            raise ValueError("返回的模型标识与预期不符")
        output.append({"frame": index, "time_s": frame["time"], "input_state": state,
                       "image_sizes": {role: Image.open(io.BytesIO(data)).size
                                       for role, data in (("front", front), ("wrist", wrist))},
                       "roundtrip_ms": result["roundtrip_ms"], "inference_s": result["inference_s"],
                       "gripper_opening_range": [min(row[6] for row in actions), max(row[6] for row in actions)],
                       "gripper_out_of_range_count": sum(not 0 <= row[6] <= 1 for row in actions),
                       "shape": [len(actions), len(actions[0])], "first_target_deg":
                           [math.degrees(value) for value in actions[0][:6]] + [-325 * actions[0][6]],
                       "actions": actions})
    after = status()
    return {"recording": entry, "total_frames": len(frames), "model": config["model_name"],
            "task": config["task"], "samples": output, "arm_after": {key: after[key] for key in ("connected", "powered")}}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording")
    parser.add_argument("--data-dir", type=Path, default=Path.home() / "rebot_console_data")
    args = parser.parse_args()
    print(json.dumps(check(args.data_dir, args.recording), ensure_ascii=False, indent=2, allow_nan=False))
