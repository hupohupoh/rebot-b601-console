"""Quality gates and a lazy adapter to the installed LeRobot v3 writer."""
from __future__ import annotations

import copy
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import uuid
from .storage import validate_frame, camera_names, DEFAULT_UNITS

JOINT_NAMES = ['joint_1','joint_2','joint_3','joint_4','joint_5','joint_6','gripper']


def _image_path(store, identity, relative):
    if not isinstance(relative, str):
        raise ValueError('图像路径缺失')
    directory = store.episode_path(identity)
    path = (directory/relative).resolve()
    if directory not in path.parents:
        raise ValueError('图像路径越界')
    return path


def validate_episode(store, identity):
    errors, warnings = [], []
    try:
        meta, frames = store.get(identity), store.read_frames(identity)
    except (OSError, ValueError, KeyError) as error:
        return dict(valid=False, errors=[f'无法读取演示：{error}'], warnings=[], frame_count=0)
    if meta.get('status') not in ('finished', 'interrupted'):
        errors.append('录制尚未结束；正在录制的数据不可导出')
    elif meta.get('status') == 'interrupted':
        warnings.append('本条演示曾在采集中断；仅在人工审查确认可用后导出')
    if meta.get('success') is not True or meta.get('review_status') != 'approved':
        errors.append('必须人工审查并标记成功后才可导出')
    if meta.get('collection_kind') not in ('teaching','replay'):
        errors.append('采集类型无效')
    if type(meta.get('simulation')) is not bool:
        errors.append('缺少明确的模拟/实机来源标记')
    if meta.get('collection_kind') == 'replay':
        source = meta.get('source_demo_id')
        try:
            original = store.get(source)
            if original.get('simulation') is not meta.get('simulation'):
                errors.append('回放记录与原演示的模拟/实机来源不一致')
        except (OSError, ValueError):
            errors.append('回放记录缺少可核验的原演示')
    if meta.get('simulation'):
        warnings.append('模拟数据只可用于独立的 simulation 数据集')
    fps = meta.get('fps')
    if isinstance(fps,bool) or not isinstance(fps,(float,int)) or fps <= 0:
        errors.append('录制帧率无效')
        fps = 20
    period = 1/fps
    minimum = 2 if meta.get('collection_kind') == 'teaching' else 1
    if len(frames) < minimum:
        errors.append(f'有效录制至少需要 {minimum} 帧')
    if meta.get('frame_count') != len(frames):
        errors.append('帧数与完成记录不一致，可能存在中断或文件损坏')
    try:
        cameras = camera_names(meta)
    except ValueError as error:
        errors.append(str(error))
        cameras = []
    previous = None
    source_previous = None
    for index, frame in enumerate(frames):
        prefix = f'第 {index+1} 帧'
        try:
            validate_frame(frame)
        except (ValueError, TypeError) as error:
            errors.append(f'{prefix} 数据无效：{error}')
            continue
        timestamp = frame['timestamp']
        if previous is not None and abs(timestamp-previous-period) > period*.1 + 1e-8:
            errors.append(f'{prefix} 时间间隔异常，要求固定 {fps:g} FPS；不自动重采样')
        previous = timestamp
        if 'source_timestamp' in frame:
            source = frame['source_timestamp']
            if source_previous is not None and not period*.1 <= source-source_previous <= period*2.0:
                errors.append(f'{prefix} 实际采集时间存在缺帧或过密采样')
            source_previous = source
        if frame['feedback_valid'] is not True:
            errors.append(f'{prefix} 关节反馈无效')
        if set(frame.get('images',{})) != set(cameras) or set(frame['camera_timestamps']) != set(cameras):
            errors.append(f'{prefix} 相机集合与录制配置不一致')
        if 'joint_timestamp' in frame:
            sync_ref, sync_limit = frame['joint_timestamp'], period*2.0 + 1e-8
        elif 'source_timestamp' in frame:
            sync_ref, sync_limit = frame['source_timestamp'], period*2.0 + 1e-8
        else:
            sync_ref, sync_limit = timestamp, period + 1e-8
        cam_times = []
        for camera in cameras:
            camera_time = frame['camera_timestamps'].get(camera)
            if camera_time is None or abs(camera_time-sync_ref) > sync_limit:
                errors.append(f'{prefix} {camera} 相机时间不同步或时间戳缺失')
            else:
                cam_times.append(camera_time)
            try:
                path = _image_path(store, identity, frame.get('images',{}).get(camera))
                with path.open('rb') as image:
                    signature = image.read(8)
                if not (signature == b'\x89PNG\r\n\x1a\n' or signature.startswith(b'\xff\xd8\xff')):
                    errors.append(f'{prefix} {camera} 图像格式损坏')
            except (OSError, ValueError):
                errors.append(f'{prefix} {camera} 图像缺失或路径无效')
        if len(cam_times) == len(cameras) and len(cam_times) > 1 and max(cam_times) - min(cam_times) > period*2.0 + 1e-8:
            errors.append(f'{prefix} 双路相机时间戳偏差过大')
    return dict(valid=not errors, errors=errors, warnings=warnings, frame_count=len(frames))


def labeled_frames(meta, frames):
    """Human teaching predicts the next arm position and current gripper request."""
    result = copy.deepcopy(frames if meta['collection_kind'] == 'replay' else frames[:-1])
    if meta['collection_kind'] == 'teaching':
        for index, frame in enumerate(result):
            frame['action'] = list(frames[index+1]['state'][:6])+[frame['gripper_target']]
    return result


def _lineage(store, identity):
    seen = set()
    while identity not in seen:
        seen.add(identity)
        meta = store.get(identity)
        source = meta.get('source_demo_id') or identity
        if source == identity:
            return identity
        try:
            store.get(source)
        except FileNotFoundError:
            return source
        identity = source
    raise ValueError('演示来源存在循环')


def plan_split(store, ids, val_fraction=.2):
    if isinstance(val_fraction,bool) or not isinstance(val_fraction,(float,int)) or not 0 <= val_fraction < 1:
        raise ValueError('验证集比例必须在 0 到 1 之间')
    groups = {}
    for identity in sorted(set(ids)):
        groups.setdefault(_lineage(store,identity),[]).append(identity)
    ordered = sorted(groups,key=lambda source:hashlib.sha256(source.encode()).hexdigest())
    count = 0 if not val_fraction or len(ordered) < 2 else min(len(ordered)-1,max(1,round(len(ordered)*val_fraction)))
    validation_sources = set(ordered[:count])
    return {name:sorted(identity for source, values in groups.items()
                        if (source in validation_sources) == (name == 'validation') for identity in values)
            for name in ('train','validation')}


def _write_lerobot(store, ids, output, repo_id, split):
    try:
        import numpy as np
        from PIL import Image
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
    except ImportError as error:
        raise RuntimeError('缺少 LeRobot 导出依赖；请使用 Nano 现有 rebot_lerobot/.venv 的 Python 运行。未生成伪数据集。') from error
    metas = [store.get(identity) for identity in ids]
    fps = metas[0]['fps']
    cameras = camera_names(metas[0])
    shapes = {}
    # Decode every image before creating a dataset, including dimensions across episodes.
    for identity, meta in zip(ids,metas):
        for frame in labeled_frames(meta,store.read_frames(identity)):
            for camera in cameras:
                path = _image_path(store,identity,frame['images'][camera])
                try:
                    with Image.open(path) as image:
                        image.load()
                        shape = (image.height,image.width,3)
                except Exception as error:
                    raise ValueError(f'图像无法解码：{identity}/{frame["images"][camera]}') from error
                if camera in shapes and shapes[camera] != shape:
                    raise ValueError(f'{camera} 图像尺寸变化，不能导出到同一数据集')
                shapes[camera] = shape
    features = {
        'observation.state':dict(dtype='float32',shape=(7,),names=JOINT_NAMES),
        'action':dict(dtype='float32',shape=(7,),names=JOINT_NAMES),
        **{f'observation.images.{camera}':dict(dtype='video',shape=shapes[camera],names=['height','width','channels']) for camera in cameras},
    }
    dataset = None
    count = 0
    try:
        dataset = LeRobotDataset.create(repo_id=repo_id,root=output,fps=fps,features=features,
                                       robot_type='rebot_b601_dm_simulation' if metas[0]['simulation'] else 'rebot_b601_dm',use_videos=True,
                                       image_writer_threads=2)
        for identity, meta in zip(ids,metas):
            for frame in labeled_frames(meta,store.read_frames(identity)):
                data = {'observation.state':np.asarray(frame['state'],dtype=np.float32),
                        'action':np.asarray(frame['action'],dtype=np.float32), 'task':meta['task']}
                for camera in cameras:
                    with Image.open(_image_path(store,identity,frame['images'][camera])) as image:
                        data[f'observation.images.{camera}'] = np.asarray(image.convert('RGB'),dtype=np.uint8)
                dataset.add_frame(data)
                count += 1
            dataset.save_episode()
        dataset.finalize()
    except Exception:
        if dataset is not None:
            dataset.finalize()
        raise
    return dict(episodes=len(ids),frames=count)


def export_dataset(store, ids, output_root, repo_id, split='train', allow_simulation=False):
    ids = list(dict.fromkeys(ids))
    if not ids:
        raise ValueError('请选择至少一条演示')
    if split == 'val':
        split = 'validation'
    if split not in ('train','validation','test'):
        raise ValueError('split 必须为 train、validation 或 test')
    if not isinstance(repo_id,str) or not re.fullmatch(r'[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+',repo_id):
        raise ValueError('repo_id 必须为 owner/dataset')
    reports = {identity:validate_episode(store,identity) for identity in ids}
    problems = [f'{identity}: {"；".join(report["errors"])}' for identity, report in reports.items() if not report['valid']]
    if problems:
        raise ValueError('导出质量检查未通过：'+'；'.join(problems))
    metas = [store.get(identity) for identity in ids]
    simulations = {meta['simulation'] for meta in metas}
    if len(simulations) > 1:
        raise ValueError('不可混合模拟和实机数据')
    simulation = simulations.pop()
    if simulation and not allow_simulation:
        raise ValueError('模拟数据导出需要明确 allow_simulation=True，且只写入 simulation 目录')
    if len({meta['fps'] for meta in metas}) != 1:
        raise ValueError('同一数据集要求相同 FPS')
    cameras = camera_names(metas[0])
    if any(camera_names(meta) != cameras for meta in metas):
        raise ValueError('同一数据集要求相同相机配置')
    units = metas[0].get('units',DEFAULT_UNITS)
    if any(meta.get('units',DEFAULT_UNITS) != units for meta in metas):
        raise ValueError('同一数据集要求相同单位约定')
    lineages = sorted({_lineage(store,identity) for identity in ids})
    output_root = Path(output_root).resolve()
    base = output_root/('simulation' if simulation else 'real')/repo_id.replace('/','__')
    for manifest in base.glob('*/**/rebot_provenance.json'):
        previous = json.loads(manifest.read_text(encoding='utf-8'))
        if previous['split'] != split and set(previous['source_demo_ids']) & set(lineages):
            raise ValueError('同源演示已导出到其他 split，禁止 train/validation/test 数据泄漏')
    batch = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S')+'_'+uuid.uuid4().hex[:8]
    output = base/split/batch
    result = _write_lerobot(store,ids,output,repo_id,split)
    provenance = dict(simulation=simulation,split=split,repo_id=repo_id,episode_ids=ids,
                      source_demo_ids=lineages,created_at=datetime.now(timezone.utc).isoformat(),
                      fps=metas[0]['fps'],camera_names=cameras,units=units,collection_kinds=[meta['collection_kind'] for meta in metas],
                      action_labeling='teaching: next arm state + current gripper request, final frame dropped; replay: effective controller action')
    (output/'rebot_provenance.json').write_text(json.dumps(provenance,ensure_ascii=False,indent=2),encoding='utf-8')
    # Keep provenance in the v3 metadata directory without inventing schema fields.
    info_path = output/'meta'/'info.json'
    if info_path.is_file():
        info = json.loads(info_path.read_text(encoding='utf-8'))
        info['splits'] = {split:f'0:{len(ids)}'}
        (output/'meta'/'rebot_provenance.json').write_text(json.dumps(provenance,ensure_ascii=False,indent=2),encoding='utf-8')
        info_path.write_text(json.dumps(info,ensure_ascii=False,indent=2),encoding='utf-8')
    return dict(result,path=str(output),output_dir=str(output),repo_id=repo_id,split=split,
                simulation=simulation,episode_ids=ids,warnings=[warning for report in reports.values() for warning in report['warnings']])
