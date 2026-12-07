"""Estimate moving-friction feedforward from unloaded native-control logs."""
import argparse
from bisect import bisect_left, bisect_right
from collections import defaultdict
import json
import math
from pathlib import Path
from statistics import median

AXES = 7
HALF_WINDOW_S = 0.10
POSE_BIN_RAD = 0.04
SPEED_BIN_RAD_S = 0.05
MIN_MATCHED_POSES = 5


def read_log(path):
    with path.open(encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
                if type(row["time"]) not in (int, float) or not math.isfinite(row["time"]):
                    raise ValueError("invalid time")
                for key in ("position", "velocity", "torque"):
                    vector = row[key]
                    if len(vector) != AXES or not all(
                        type(value) in (int, float) and math.isfinite(value) for value in vector
                    ):
                        raise ValueError(f"invalid {key}")
            except (ValueError, TypeError, KeyError) as error:
                raise ValueError(f"{path}:{line_number}: {error}") from error
            yield row


def steady_windows(rows):
    times = [row["time"] for row in rows]
    if any(right <= left for left, right in zip(times, times[1:])):
        raise ValueError("each input log must have strictly increasing timestamps")
    for center in rows:
        t = center["time"]
        if t - times[0] < HALF_WINDOW_S or times[-1] - t < HALF_WINDOW_S:
            continue
        left = bisect_left(times, t - HALF_WINDOW_S - 1e-8)
        right = bisect_right(times, t + HALF_WINDOW_S + 1e-8)
        window = rows[left:right]
        if len(window) < 8 or times[right - 1] - times[left] < 0.16:
            continue
        if any(b - a > 0.045 for a, b in zip(times[left:right - 1], times[left + 1:right])):
            continue
        if any(not row.get("feedback_valid") or row.get("state") != "policy"
               or row.get("held_axes") != [] for row in window):
            continue
        yield center, window


def isolated_motion(window, axis):
    speeds = [row["velocity"][axis] for row in window]
    speed = median(speeds)
    if abs(speed) < 0.06:
        return None
    if any(abs(sample - speed) > min(0.02, 0.2 * abs(speed)) for sample in speeds):
        return None
    first, last = window[0], window[-1]
    measured = (last["position"][axis] - first["position"][axis]) / (last["time"] - first["time"])
    if abs(measured - speed) > max(0.015, 0.15 * abs(speed)):
        return None
    for other in range(AXES):
        if other == axis:
            continue
        if any(abs(row["velocity"][other]) > 0.025 for row in window):
            return None
        positions = [row["position"][other] for row in window]
        if max(positions) - min(positions) > 0.008:
            return None
    return speed


def estimate(logs):
    buckets = [defaultdict(lambda: ([], [])) for _ in range(AXES)]
    for rows in logs:
        for center, window in steady_windows(rows):
            for axis, by_condition in enumerate(buckets):
                speed = isolated_motion(window, axis)
                if speed is None:
                    continue
                pose = tuple(round(angle / POSE_BIN_RAD) for angle in center["position"])
                speed_bin = round(abs(speed) / SPEED_BIN_RAD_S)
                direction = int(speed < 0.0)
                by_condition[speed_bin, pose][direction].append(center["torque"][axis])

    results = {}
    for axis, by_condition in enumerate(buckets, 1):
        matched = defaultdict(list)
        for (speed_bin, _), (positive, negative) in by_condition.items():
            if positive and negative:
                matched[speed_bin].append((median(positive) - median(negative)) / 2.0)
        points = []
        for speed_bin, values in sorted(matched.items()):
            friction = median(values)
            mad = median(abs(value - friction) for value in values)
            if len(values) < MIN_MATCHED_POSES or friction <= 0 or mad > friction / 2:
                continue
            points.append({
                "speed_rad_s": round(speed_bin * SPEED_BIN_RAD_S, 3),
                "friction_nm": round(friction, 4),
                "mad_nm": round(mad, 4),
                "matched_pose_bins": len(values),
            })
        results[f"J{axis}"] = {
            "status": "candidate" if points else "insufficient_data",
            "speed_bins": points,
            "matched_pose_bins_by_speed_rad_s": {
                f"{speed_bin * SPEED_BIN_RAD_S:.2f}": len(values)
                for speed_bin, values in sorted(matched.items())
            },
        }
    return results


def main():
    parser = argparse.ArgumentParser(
        description="Estimate signed moving-friction magnitude from unloaded, single-axis, bidirectional sweeps."
    )
    parser.add_argument("logs", type=Path, nargs="+", help="Native control JSONL files")
    parser.add_argument("--output", type=Path, help="Write the calibration report as JSON")
    args = parser.parse_args()
    try:
        report = {
            "inputs": [str(path) for path in args.logs],
            "method": "half forward/reverse drive-torque difference at matched pose and speed",
            "pose_bin_rad": POSE_BIN_RAD,
            "speed_bin_width_rad_s": SPEED_BIN_RAD_S,
            "min_matched_pose_bins": MIN_MATCHED_POSES,
            "joints": estimate(list(read_log(path)) for path in args.logs),
        }
        output = json.dumps(report, indent=2, allow_nan=False) + "\n"
        if args.output:
            args.output.write_text(output, encoding="utf-8")
        else:
            print(output, end="")
    except (OSError, ValueError) as error:
        parser.exit(2, f"{error}\n")


if __name__ == "__main__":
    main()
