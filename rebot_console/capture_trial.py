"""Capture a short observation-only hardware clip using the live acquisition buffers."""
import json
import io
import time
from pathlib import Path
from uuid import uuid4

from .cameras import FPS


def capture_trial(root: Path, cameras, monitor):
    from PIL import Image, ImageStat

    directory = root / "capture_tests" / uuid4().hex
    names = ("front", "wrist")
    for name in names:
        (directory / name).mkdir(parents=True)
    previous = dict(front=0, wrist=0)
    luma = {name: [] for name in names}
    last_joint = 0
    origin = time.monotonic()
    with (directory / "frames.jsonl").open("w", encoding="utf-8") as log:
        for index in range(10 * FPS):
            target = origin + index / FPS
            # Sample shortly after the target to include frames either side of it.
            time.sleep(max(0, target + .080 - time.monotonic()))
            row = {"frame": index, "target_monotonic": target, "camera_monotonic": {}}
            for name in names:
                frame = cameras.record_frame(name, target, previous[name])
                if frame is None:
                    raise ValueError(f"第 {index+1} 帧缺少 {name} 的新画面")
                payload, stamp, _ = frame
                if previous[name] and stamp - previous[name] > 1.5/FPS:
                    raise ValueError(f"第 {index+1} 帧 {name} 相机掉帧")
                if index % FPS == 0:
                    with Image.open(io.BytesIO(payload)) as image:
                        if image.size != (1280, 720):
                            raise ValueError(f"{name} 图像尺寸异常")
                        gray = image.convert("L")
                        low, high = gray.getextrema()
                        if high <= 4 or low >= 251:
                            raise ValueError(f"{name} 画面接近全黑或全白，请检查曝光")
                        luma[name].append(round(ImageStat.Stat(gray).mean[0], 1))
                previous[name] = row["camera_monotonic"][name] = stamp
                (directory / name / f"{index:06d}.jpg").write_bytes(payload)
            joint = monitor.sample_near(target, last_joint, 1/FPS)
            if (not joint or abs(previous["front"] - previous["wrist"]) > 1/FPS
                    or any(abs(joint["sampled"] - t) > 1/FPS for t in previous.values())):
                raise ValueError(f"第 {index+1} 帧缺少同步关节反馈")
            last_joint = joint["sampled"]
            row.update(joint_monotonic=last_joint, joint_radians=joint["angles"], motor_stamps=joint["stamps"])
            log.write(json.dumps(row, allow_nan=False) + "\n")
    (directory / "capture.json").write_text(json.dumps(dict(source="hardware", kind="observation_only",
        fps=FPS, frames=10*FPS, width=1280, height=720, cameras=names, mean_luma_per_second=luma)), encoding="utf-8")
    return directory
