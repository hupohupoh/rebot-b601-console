"""Export and verify a 10-second read-only hardware trial on the Jetson."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory


def export_trial(directory):
    import av
    import numpy as np
    import pyarrow.parquet as pq
    from PIL import Image
    from lerobot.configs import RGBEncoderConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    meta = json.loads((directory / "capture.json").read_text())
    if meta.get("rejected_reason"):
        raise ValueError(meta["rejected_reason"])
    rows = [json.loads(line) for line in (directory / "frames.jsonl").read_text().splitlines()]
    if (meta.get("kind"), meta.get("source"), meta.get("fps"), meta.get("frames"), len(rows)) != (
            "observation_only", "hardware", 30, 300, 300):
        raise ValueError("需要完整的 10 秒实机试采")
    names = ("front", "wrist")
    state = np.array([row["joint_radians"] for row in rows], dtype=np.float32)
    if state.shape != (300, 7) or not np.isfinite(state).all():
        raise ValueError("关节数据无效")
    features = {"observation.state": dict(dtype="float32", shape=(7,),
                names=["j1", "j2", "j3", "j4", "j5", "j6", "gripper_motor_rad"])}
    for name in names:
        stamps = np.array([row["camera_monotonic"][name] for row in rows])
        if not np.all((np.diff(stamps) > 0) & (np.diff(stamps) < .05)):
            raise ValueError(f"{name} 时间戳重复或存在掉帧")
        features[f"observation.images.{name}"] = dict(dtype="video", shape=(720, 1280, 3),
                                                       names=["height", "width", "channels"])

    def verify(root):
        table = pq.read_table(root / "data")
        if (not np.allclose(table["observation.state"].to_pylist(), state)
                or not np.allclose(table["timestamp"].to_pylist(), np.arange(300)/30, atol=.0001)):
            raise ValueError("回读关节或时间戳与原始记录不符")
        for name in names:
            video, = (root / "videos" / f"observation.images.{name}").rglob("*.mp4")
            with av.open(str(video)) as container:
                stream = container.streams.video[0]
                times = [float(frame.time) for frame in container.decode(stream)]
                if ((stream.width, stream.height, stream.average_rate) != (1280, 720, 30)
                        or len(times) != 300 or not np.allclose(np.diff(times), 1/30, atol=.0001)):
                    raise ValueError(f"{name} 视频未通过 720p30 逐帧验证")

    result = directory / "lerobot"
    if result.exists():
        verify(result)
        return result
    with TemporaryDirectory(dir=directory) as temp:
        build = Path(temp) / "dataset"
        dataset = LeRobotDataset.create(repo_id="local/b601_capture_test", root=build, fps=30,
            features=features, robot_type="rebot_b601_dm",
            rgb_encoder=RGBEncoderConfig(vcodec="h264", preset="veryfast", crf=18))
        try:
            for index, angles in enumerate(state):
                item = {"observation.state": angles, "task": "Read-only camera and joint acquisition test"}
                for name in names:
                    with Image.open(directory / name / f"{index:06d}.jpg") as image:
                        if image.size != (1280, 720):
                            raise ValueError(f"{name} 第 {index} 帧分辨率异常")
                        item[f"observation.images.{name}"] = np.asarray(image.convert("RGB"))
                dataset.add_frame(item)
            dataset.save_episode()
        finally:
            dataset.finalize()
        verify(build)
        build.rename(result)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    print(export_trial(parser.parse_args().directory))
