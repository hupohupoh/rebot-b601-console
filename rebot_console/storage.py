"""Durable raw recordings, independent of control and LeRobot dependencies."""
from __future__ import annotations

import copy
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import threading
import uuid


def _now():
    return datetime.now(timezone.utc).isoformat()


def finite_number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'{name} 必须是有限数值')
    return float(value)


def validate_frame(frame):
    """Validate canonical values without mutating the caller's snapshot."""
    result = copy.deepcopy(frame)
    for key in ('state', 'action'):
        values = result.get(key)
        if not isinstance(values, (list, tuple)) or len(values) != 7:
            raise ValueError(f'{key} 必须有 7 个数值')
        result[key] = [finite_number(v, key) for v in values]
    result['timestamp'] = finite_number(result.get('timestamp'), 'timestamp')
    if result['timestamp'] < 0:
        raise ValueError('timestamp 不可为负')
    result['gripper_target'] = finite_number(result.get('gripper_target'), 'gripper_target')
    if not 0 <= result['gripper_target'] <= 1:
        raise ValueError('夹爪请求必须在 0 到 1 之间')
    if type(result.get('feedback_valid')) is not bool:
        raise ValueError('feedback_valid 必须是布尔值')
    if not isinstance(result.get('mode'), str) or not result['mode']:
        raise ValueError('mode 不能为空')
    timestamps = result.get('camera_timestamps')
    if not isinstance(timestamps, dict):
        raise ValueError('缺少相机时间戳')
    for name, timestamp in timestamps.items():
        finite_number(timestamp, f'camera_timestamps.{name}')
    if 'source_timestamp' in result:
        finite_number(result['source_timestamp'], 'source_timestamp')
    # Disallow NaN in extra provenance fields as well.
    json.dumps(result, allow_nan=False)
    return result


DEFAULT_UNITS = 'six_model_rad_gripper_0_closed_1_open'


def camera_names(provenance):
    names = provenance.get('camera_names', ['front','wrist'])
    if not isinstance(names,(list,tuple)) or not names or any(name not in ('front','wrist') for name in names) or len(set(names)) != len(names):
        raise ValueError('相机配置必须是非空且不重复的 front/wrist 列表')
    return sorted(names)


class EpisodeStore:
    def __init__(self, root):
        self.root = Path(root).resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self._lock = threading.RLock()
        self._last = {}
        # A new store represents service restart. Unclosed episodes are never approved.
        for directory in self.root.iterdir():
            if directory.is_dir() and (directory/'meta.json').is_file():
                meta = self._read_meta(directory)
                if meta.get('status') == 'recording':
                    frames = self.read_frames(directory.name)
                    meta.update(status='interrupted', review_status='pending', success=None,
                                frame_count=len(frames),
                                duration=frames[-1]['timestamp'] if frames else 0,
                                interruption_reason='服务中断，录制未正常结束')
                    self._write_meta(directory, meta)

    def episode_path(self, identity):
        if not isinstance(identity, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,127}', identity):
            raise ValueError('无效的演示 ID')
        target = (self.root/identity).resolve()
        if target.parent != self.root:
            raise ValueError('演示路径越界')
        return target

    def _read_meta(self, directory):
        with (directory/'meta.json').open(encoding='utf-8') as file:
            return json.load(file)

    def _write_meta(self, directory, meta):
        temporary = directory/'meta.json.tmp'
        with temporary.open('w', encoding='utf-8') as file:
            json.dump(meta, file, ensure_ascii=False, allow_nan=False, indent=2)
            file.flush()
            os.fsync(file.fileno())
        os.replace(temporary, directory/'meta.json')

    def start(self, task, provenance):
        if not isinstance(task, str) or not task.strip():
            raise ValueError('请填写任务描述')
        if type(provenance.get('simulation')) is not bool:
            raise ValueError('必须明确 simulation 来源')
        kind = provenance.get('collection_kind', 'teaching')
        if kind not in ('teaching', 'replay'):
            raise ValueError('collection_kind 必须为 teaching 或 replay')
        source = provenance.get('source_demo_id')
        if kind == 'replay' and not source:
            raise ValueError('回放记录必须有 source_demo_id')
        if source:
            self.episode_path(source)
        fps = finite_number(provenance.get('fps', 20), 'fps')
        if fps <= 0 or int(fps) != fps:
            raise ValueError('fps 必须是正整数')
        names = camera_names(provenance)
        units = provenance.get('units',DEFAULT_UNITS)
        if not isinstance(units,str) or not units.strip():
            raise ValueError('units 必须为非空单位说明')
        identity = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S')+'_'+uuid.uuid4().hex[:12]
        with self._lock:
            directory = self.episode_path(identity)
            directory.mkdir()
            (directory/'frames.jsonl').touch()
            meta = dict(id=identity, task=task.strip(), simulation=provenance['simulation'],
                        source_demo_id=source or identity, collection_kind=kind, fps=int(fps),
                        camera_names=names, units=units,
                        status='recording', success=None, review_status='pending', note='',
                        frame_count=0, created_at=_now(), finished_at=None)
            self._write_meta(directory, meta)
            self._last[identity] = (None, 0)
        return identity

    def get(self, identity):
        with self._lock:
            return self._read_meta(self.episode_path(identity))

    def read_frames(self, identity):
        with self._lock:
            with (self.episode_path(identity)/'frames.jsonl').open(encoding='utf-8') as file:
                return [json.loads(line) for line in file if line.strip()]

    def append(self, identity, frame, images):
        frame = validate_frame(frame)
        if not isinstance(images, dict) or set(images)-{'front','wrist'}:
            raise ValueError('只支持 front 和 wrist 相机图像')
        validated_images = {}
        for name, data in images.items():
            if not isinstance(data, bytes):
                raise ValueError('相机图像必须是 PNG/JPEG 字节')
            extension = 'png' if data.startswith(b'\x89PNG\r\n\x1a\n') else 'jpg' if data.startswith(b'\xff\xd8\xff') else None
            if extension is None:
                raise ValueError('相机图像必须是 PNG/JPEG')
            validated_images[name] = (data, extension)
        with self._lock:
            if identity not in self._last:
                meta = self.get(identity)
                if meta['status'] != 'recording':
                    raise ValueError('演示已停止，不能继续写入')
                raise ValueError('演示已停止，不能继续写入')
            last, count = self._last[identity]
            if last is not None and frame['timestamp'] <= last:
                raise ValueError('帧时间戳必须严格递增')
            directory = self.episode_path(identity)
            frame['images'] = {}
            for name, (data, extension) in validated_images.items():
                relative = f'frames/{name}/{count:06d}.{extension}'
                path = directory/relative
                if not path.parent.is_dir():
                    path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(data)
                frame['images'][name] = relative
            with (directory/'frames.jsonl').open('a',encoding='utf-8') as file:
                file.write(json.dumps(frame, ensure_ascii=False, allow_nan=False)+'\n')
                file.flush()
            self._last[identity] = (frame['timestamp'], count+1)

    def _fsync_frames(self, directory):
        frames_path = directory/'frames.jsonl'
        if frames_path.is_file():
            with frames_path.open('r+', encoding='utf-8') as file:
                file.flush()
                os.fsync(file.fileno())

    def mark_keyframe(self, identity, **extra):
        with self._lock:
            directory = self.episode_path(identity)
            meta = self.get(identity)
            if meta["status"] != "recording":
                raise ValueError("录制已结束")
            timestamp, count = self._last[identity]
            if not count:
                raise ValueError("正在等待第一帧")
            marker = {"frame_index": count - 1, "timestamp": timestamp, **extra}
            markers = meta.setdefault("keyframes", [])
            if not markers or markers[-1] != marker:
                markers.append(marker)
                self._write_meta(directory, meta)
            return marker

    def finish(self, identity, success=None):
        if success is not None and type(success) is not bool:
            raise ValueError('success 必须是布尔值或 null')
        with self._lock:
            directory = self.episode_path(identity)
            meta = self.get(identity)
            if meta['status'] != 'recording':
                raise ValueError('演示不在录制中')
            self._fsync_frames(directory)
            frames = self.read_frames(identity)
            meta.update(status='finished', frame_count=len(frames), finished_at=_now(), success=success,
                        duration=frames[-1]['timestamp'] if frames else 0)
            # Finishing never replaces human review, even when caller knows success.
            self._write_meta(directory, meta)
            self._last.pop(identity, None)
            return meta

    def mark_interrupted(self, identity, reason='录制中断'):
        with self._lock:
            directory = self.episode_path(identity)
            meta = self.get(identity)
            self._fsync_frames(directory)
            frames = self.read_frames(identity)
            meta.update(status='interrupted', success=None, review_status='pending',
                        frame_count=len(frames),
                        duration=frames[-1]['timestamp'] if frames else 0,
                        interruption_reason=str(reason))
            self._write_meta(directory, meta)
            self._last.pop(identity, None)
            return meta

    def review(self, identity, success, note=''):
        if type(success) is not bool:
            raise ValueError('审查结果必须是布尔值')
        with self._lock:
            meta = self.get(identity)
            if meta['status'] not in ('finished', 'interrupted'):
                raise ValueError('录制尚未结束，不能审查')
            if meta.get('frame_count', 0) < 1:
                raise ValueError('该演示没有已保存帧，无法审查')
            meta.update(success=success, review_status='approved' if success else 'rejected',
                        note=str(note), reviewed_at=_now())
            self._write_meta(self.episode_path(identity), meta)
            return meta

    def count(self):
        with self._lock:
            return sum(1 for path in self.root.iterdir() if path.is_dir() and (path/'meta.json').is_file())

    def list(self):
        with self._lock:
            metas = [self.get(path.name) for path in self.root.iterdir()
                     if path.is_dir() and (path/'meta.json').is_file()]
            return sorted(metas, key=lambda meta:(meta['created_at'],meta['id']), reverse=True)
