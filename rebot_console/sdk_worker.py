"""Isolated SDK/CAN owner. Stdlib imports only until an explicit connect.

Canonical coordinates: q_model = sign * (q_motor - zero). MIT commands
invert that map and gravity torque uses its transpose (the same signs).
This is a teaching controller, not a physical emergency-stop system.
"""
from __future__ import annotations

import argparse
import bisect
import copy
import json
import math
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time

SDK_COMMIT = '3524ebc5316985d6d74fe30269ae771fea715507'


def number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'{label}: 必须是有限数值')
    return float(value)


def vector(value, size, label):
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ValueError(f'{label}: 需要 {size} 维数值')
    return [number(v, label) for v in value]


def validate_config(config):
    """Validate immutable on-disk calibration and control limits, fail closed."""
    cfg = copy.deepcopy(config)
    for key in ('zero', 'sign', 'torque_limits', 'max_joint_velocity',
                'teach_kp', 'teach_kd', 'hold_kp', 'hold_kd'):
        cfg[key] = vector(cfg.get(key), 6, key)
    if any(v not in (-1, 1) for v in cfg['sign']):
        raise ValueError('sign 必须为 +1 或 -1')
    limits = cfg.get('joint_limits')
    if not isinstance(limits, list) or len(limits) != 6:
        raise ValueError('joint_limits 需要六组限制')
    cfg['joint_limits'] = [vector(p, 2, 'joint_limits') for p in limits]
    if any(lo >= hi for lo, hi in cfg['joint_limits']):
        raise ValueError('joint_limits 下限必须小于上限')
    for key in ('torque_limits', 'max_joint_velocity'):
        if any(v <= 0 for v in cfg[key]):
            raise ValueError(f'{key} 必须大于零')
    for key in ('teach_kp', 'teach_kd', 'hold_kp', 'hold_kd'):
        if any(v < 0 for v in cfg[key]):
            raise ValueError(f'{key} 不能为负数')
    for key in ('gripper_closed', 'gripper_open', 'gripper_kp', 'gripper_kd',
                'gripper_torque_limit', 'gripper_rate', 'transition_seconds',
                'control_hz', 'feedback_timeout', 'watchdog_seconds',
                'replay_start_tolerance'):
        cfg[key] = number(cfg.get(key), key)
    if cfg['gripper_closed'] == cfg['gripper_open']:
        raise ValueError('夹爪两个端点不能相等')
    for key in ('gripper_torque_limit', 'gripper_rate', 'transition_seconds',
                'control_hz', 'feedback_timeout', 'watchdog_seconds',
                'replay_start_tolerance'):
        if cfg[key] <= 0:
            raise ValueError(f'{key} 必须大于零')
    if cfg['gripper_kp'] < 0 or cfg['gripper_kd'] < 0:
        raise ValueError('夹爪增益不能为负数')
    if not 10 <= cfg['control_hz'] <= 500:
        raise ValueError('control_hz 需要在 10 到 500 之间')
    if not 0.02 <= cfg['feedback_timeout'] <= 0.5:
        raise ValueError('feedback_timeout 需要在 0.02 到 0.5 秒之间')
    if cfg['watchdog_seconds'] > 2.5:
        raise ValueError('watchdog_seconds 不能超过 2.5 秒')
    stamp = cfg.get('feedback_timestamp', {})
    if (not isinstance(stamp, dict) or not isinstance(stamp.get('field'), str)
            or not stamp['field'] or stamp.get('unit') not in
            ('seconds', 'milliseconds', 'microseconds', 'nanoseconds')
            or stamp.get('clock') not in ('monotonic', 'wall')):
        raise ValueError('feedback_timestamp 需要明确字段、单位和时钟来源')
    return cfg


def load_sdk(config):
    """Load the reviewed checkout without mutating the SDK global YAML."""
    if not (3, 10) <= sys.version_info[:2] < (3, 12):
        raise ValueError('SDK 需要独立 Python 3.10 或 3.11 环境')
    root = Path(config['sdk_root']).resolve(strict=True)
    actual = subprocess.check_output(['git', '-C', str(root), 'rev-parse', 'HEAD'],
                                     text=True, timeout=5).strip()
    if actual != SDK_COMMIT:
        raise ValueError('SDK checkout 与已审核版本不符')
    if subprocess.check_output(['git', '-C', str(root), 'status', '--porcelain',
                                '--untracked-files=no'], text=True, timeout=5).strip():
        raise ValueError('SDK 已跟踪文件被修改，需要恢复已审核版本')
    hw = Path(config['hardware_yaml']).resolve(strict=True)
    urdf = Path(config['urdf_path']).resolve(strict=True)
    sys.path.insert(0, str(root))
    from reBotArm_control_py.actuator import RebotArm
    from reBotArm_control_py.dynamics import load_dynamics_model, compute_generalized_gravity
    import numpy as np
    model = load_dynamics_model(str(urdf))
    data = model.createData()
    if model.nq < 6 or model.nv < 6:
        raise ValueError('动力学模型缺少六个机械臂关节')
    # Explicit URDF avoids accidentally loading the SDK's default RS hardware.
    def gravity(q):
        padded = np.zeros(model.nq)
        padded[:6] = q
        return compute_generalized_gravity(model=model, q=padded, data=data)[:6].tolist()
    return RebotArm(str(hw)), gravity


class SDKWorker:
    def __init__(self, config, robot=None, gravity=None, clock=time.monotonic,
                 wall_clock=time.time):
        self.config = validate_config(config)
        self.robot, self.gravity = robot, gravity
        self.clock, self.wall_clock = clock, wall_clock
        self.lock = threading.RLock()
        self.connected = self.powered = self.feedback_valid = False
        self.state, self.error = 'disconnected', None
        self.joints = [0.0] * 7
        self.raw = [0.0] * 6
        self.velocities = [0.0] * 6
        self.raw_gripper = self.gripper_velocity = 0.0
        self.gripper_target = 0.0
        self.gripper_effective = 0.0
        self.hold_target = [0.0] * 6
        self.command_target = [0.0] * 6
        self.last_tau = [0.0] * 6
        self.last_heartbeat = clock()
        self.transition_start = clock()
        self.replay = None
        self.replay_done = False
        self.control_hz = 0.0
        self.previous_tick = None
        self.sample_timestamp = None
        self.feedback_timestamp = None

    def snapshot(self):
        with self.lock:
            return dict(joints=list(self.joints),
                        feedback_valid=self.feedback_valid and self.state != 'fault',
                        gravity_drag_ready=bool(self.powered and self.feedback_valid and self.state == 'teaching'
                                                and self.sample_timestamp - self.transition_start >= self.config['transition_seconds']),
                        sample_timestamp=self.sample_timestamp,
                        feedback_timestamp=self.feedback_timestamp,
                        feedback_timestamp_clock=self.config['feedback_timestamp']['clock'],
                        action=(list(self.command_target) + [self.gripper_effective]
                                if self.powered else list(self.joints)),
                        requested_action=(list(self.joints[:6]) if self.state == 'teaching'
                                          else list(self.hold_target)) + [self.gripper_target],
                        gripper_target=self.gripper_target, powered=self.powered,
                        connected=self.connected, replay_done=self.replay_done,
                        state=self.state, error=self.error, control_hz=self.control_hz)

    def _joint_check(self, q):
        q = vector(list(q), 6, 'joint positions')
        if any(not lo <= v <= hi for v, (lo, hi) in zip(q, self.config['joint_limits'])):
            raise ValueError('关节位置超出已校准范围')
        return q

    def _read_feedback(self):
        self.feedback_valid = False
        robot, cfg = self.robot, self.config
        # SDK reads request CAN feedback; its zero fallback is never trusted.
        robot.arm.get_positions()
        robot.gripper.get_positions()
        names = list(robot.arm.joint_names) + list(robot.gripper.joint_names)
        if robot.arm.num_joints != 6 or robot.gripper.num_joints != 1 or len(set(names)) != 7:
            raise ValueError('硬件配置必须包含六个臂关节和一个夹爪')
        stamp = cfg['feedback_timestamp']
        if stamp.get('verified') is not True:
            raise ValueError('MotorBridge 反馈时间戳字段/单位/时钟尚未验证')
        now = self.clock() if stamp['clock'] == 'monotonic' else self.wall_clock()
        divisor = dict(seconds=1, milliseconds=1000, microseconds=1e6, nanoseconds=1e9)[stamp['unit']]
        states, feedback_times = [], []
        for name in names:
            st = robot._motor_map[name].get_state()
            if st is None or not hasattr(st, stamp['field']):
                raise ValueError(f'{name}: 缺少可验证的反馈时间戳')
            feedback_time = number(getattr(st, stamp['field']), 'feedback timestamp') / divisor
            age = now - feedback_time
            if age < -0.01 or age > cfg['feedback_timeout']:
                raise ValueError(f'{name}: 反馈过期或时钟来源错误')
            # Damiao status nibble: 0 disabled, 1 enabled; protection faults
            # use higher codes. This adapter is specifically for B601-DM.
            if getattr(st, 'status_code', None) not in (0, 1):
                raise ValueError(f'{name}: 电机错误状态 {st.status_code}')
            number(st.pos, 'feedback position')
            number(st.vel, 'feedback velocity')
            states.append(st)
            feedback_times.append(feedback_time)
        raw = [float(st.pos) for st in states[:6]]
        q = self._joint_check([s * (p - z) for s, p, z in zip(cfg['sign'], raw, cfg['zero'])])
        grip = (states[6].pos - cfg['gripper_closed']) / (cfg['gripper_open'] - cfg['gripper_closed'])
        if not -0.02 <= grip <= 1.02:
            raise ValueError('夹爪反馈超出已校准端点')
        self.raw, self.joints = raw, q + [min(1.0, max(0.0, grip))]
        self.velocities = [float(st.vel) for st in states[:6]]
        self.raw_gripper, self.gripper_velocity = float(states[6].pos), float(states[6].vel)
        # Host sample assembly time supports parent-side cache rejection. It
        # does not establish motor freshness: that comes only from the seven
        # separately validated MotorBridge timestamps above.
        self.sample_timestamp = self.clock()
        self.feedback_timestamp = min(feedback_times)
        self.feedback_valid = True

    def poll(self):
        with self.lock:
            if self.connected and not self.powered:
                try:
                    self._read_feedback()
                    self.error = None
                except Exception as exc:
                    self.error = str(exc)

    def _torque(self):
        tau = vector(list(self.gravity(self.joints[:6])), 6, 'gravity')
        tau = [s * t for s, t in zip(self.config['sign'], tau)]
        if any(abs(t) > cap for t, cap in zip(tau, self.config['torque_limits'])):
            raise ValueError('模型重力力矩超过已确认力矩限制，禁止使能')
        return tau

    def _enable(self):
        cfg = self.config
        if cfg.get('hardware_verified') is not True or cfg.get('calibration_confirmed') is not True:
            raise ValueError('实机和零位/方向/限位校准尚未确认')
        self._read_feedback()
        self.last_tau = self._torque()
        if self.powered:
            return
        if self.robot.arm.mode_mit() is not True or self.robot.gripper.mode_mit() is not True:
            raise ValueError('MIT 模式切换失败，禁止使能')
        self._read_feedback()  # Mode setup can take >1 s; require fresh pose again.
        self.last_tau = self._torque()
        self.hold_target = self.joints[:6]
        self.command_target = self.joints[:6]
        self.gripper_target = self.gripper_effective = self.joints[6]
        self.state = 'hold'
        try:
            # Unlike SDK group enable(), individual calls propagate failures.
            for name in self.robot.arm.joint_names + self.robot.gripper.joint_names:
                # A transport exception can follow an accepted enable frame.
                # Conservatively keep a holding loop for uncertain power.
                self.powered = True
                self.robot._motor_map[name].enable()
        finally:
            if self.powered:
                self.robot.start_control_loop(self._loop, rate=cfg['control_hz'])

    def _hold(self, read=True):
        if read:
            self._read_feedback()
        self.hold_target = self.joints[:6]
        self.command_target = self.joints[:6]
        self.gripper_target = self.joints[6]
        self.gripper_effective = self.joints[6]
        self.replay = None
        self.state = 'hold'

    def _replay_start(self, frames, speed):
        speed = number(speed, 'speed')
        if not 0 < speed <= 1:
            raise ValueError('回放速度需要在 0 到 1 之间')
        if not isinstance(frames, list) or len(frames) < 2 or len(frames) > 500000:
            raise ValueError('回放需要至少两帧且不超过 500000 帧')
        parsed = []
        for frame in frames:
            timestamp = number(frame['timestamp'], 'timestamp')
            if timestamp < 0 or (parsed and timestamp <= parsed[-1][0]):
                raise ValueError('回放时间戳必须非负并严格递增')
            action = vector(frame['action'], 7, 'action')
            state = vector(frame['state'], 7, 'state')
            self._joint_check(action[:6])
            self._joint_check(state[:6])
            if not 0 <= action[6] <= 1 or not 0 <= state[6] <= 1:
                raise ValueError('夹爪值必须在 0 到 1 之间')
            if parsed:
                dt = (timestamp - parsed[-1][0]) / speed
                rates = self.config['max_joint_velocity'] + [self.config['gripper_rate']]
                if any(abs(a-b) / dt > limit for a,b,limit in zip(action, parsed[-1][1], rates)):
                    raise ValueError('轨迹速度超过已确认限制')
            parsed.append((timestamp, action))
        self._read_feedback()
        tolerance = self.config['replay_start_tolerance']
        if any(abs(a-b) > tolerance for a,b in zip(parsed[0][1], self.joints)):
            raise ValueError('当前姿态离轨迹起点过远，请手动对齐后重试')
        self._enable()
        base = parsed[0][0]
        self.replay = [(t-base, q) for t,q in parsed]
        self.replay_start, self.replay_speed = self.clock(), speed
        self.replay_done = False
        self.hold_target = self.joints[:6]
        self.state = 'replaying'

    def command(self, request):
        action = request.get('action')
        try:
            if action == 'disarm':
                if request.get('supported') is not True:
                    raise ValueError('断力矩前必须明确确认机械臂已得到支撑')
                with self.lock:
                    if not self.connected or not self.powered or self.state not in ('hold', 'fault'):
                        raise ValueError('请先停止并保持，再失能')
                # Joining an SDK loop under self.lock can deadlock its callback.
                if self.robot is not None:
                    self.robot.stop_control_loop()
                with self.lock:
                    for motor in self.robot._motor_map.values():
                        motor.disable()
                    self.powered = False
                    self.state = 'idle'
                    self.replay = None
            else:
                with self.lock:
                    if action == 'connect':
                        if not self.connected:
                            if self.robot is None:
                                self.robot, self.gravity = load_sdk(self.config)
                            self.robot.connect()
                            self.connected, self.state = True, 'idle'
                            self.poll()
                            self.gripper_target = self.gripper_effective = self.joints[6]
                    elif action in ('disconnect', 'shutdown'):
                        if self.powered:
                            raise ValueError('电机仍使能；先停止并支撑机械臂，再明确断力矩')
                        if self.connected:
                            self.robot.disconnect()
                        self.connected, self.feedback_valid = False, False
                        self.state = 'disconnected'
                    elif action == 'heartbeat':
                        self.last_heartbeat = self.clock()
                    else:
                        if not self.connected:
                            raise ValueError('请先连接硬件')
                        if action == 'enable':
                            if self.powered or self.state != 'idle':
                                raise ValueError('当前状态不能使能')
                            self._enable()
                        elif action == 'teach':
                            self._enable()
                            self._hold()
                            self.state = 'teaching'
                            self.transition_start = self.clock()
                        elif action == 'policy_start':
                            if not self.powered or self.state != 'hold':
                                raise ValueError('请先使能机械臂并进入保持')
                            self._hold()
                            if request.get('target') is not None:
                                target = vector(request.get('target'), 7, 'target')
                                self._joint_check(target[:6])
                                if not 0 <= target[6] <= 1:
                                    raise ValueError('夹爪值必须在 0 到 1 之间')
                                self.hold_target = target[:6]
                                self.gripper_target = target[6]
                            self.state = 'policy'
                        elif action == 'policy_target':
                            if not self.powered or self.state != 'policy':
                                raise ValueError('当前未处于策略执行状态')
                            if not self.feedback_valid:
                                raise ValueError('反馈无效，禁止更新策略目标')
                            target = vector(request.get('target'), 7, 'target')
                            self._joint_check(target[:6])
                            if not 0 <= target[6] <= 1:
                                raise ValueError('夹爪值必须在 0 到 1 之间')
                            self.hold_target = target[:6]
                            self.gripper_target = target[6]
                        elif action in ('hold', 'stop', 'policy_hold'):
                            if self.powered:
                                try:
                                    self._hold()
                                except Exception:
                                    self._hold(read=False)
                                    raise
                        elif action == 'gripper':
                            value = number(request.get('value'), 'gripper')
                            if not 0 <= value <= 1:
                                raise ValueError('夹爪值必须在 0 到 1 之间')
                            if not self.powered or self.state not in ('hold', 'teaching'):
                                raise ValueError('需要进入保持或示教状态后操作夹爪')
                            if not self.feedback_valid:
                                raise ValueError('反馈无效，禁止改变夹爪目标')
                            self.gripper_target = value
                        elif action == 'replay_start':
                            self._replay_start(request.get('frames'), request.get('speed', 1))
                        else:
                            raise ValueError(f'未知 SDK 操作: {action}')
                    if action not in ('connect', 'heartbeat'):
                        self.error = None
                    if action not in ('disconnect', 'shutdown'):
                        self.last_heartbeat = self.clock()
            return dict(id=request.get('id'), ok=True, snapshot=self.snapshot())
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
            return dict(id=request.get('id'), ok=False, error=str(exc), snapshot=self.snapshot())

    def _loop(self, robot, dt):
        """The only motion sender, called by the SDK's one control thread."""
        del robot
        with self.lock:
            now = self.clock()
            if self.previous_tick is not None and now > self.previous_tick:
                self.control_hz = 1 / (now - self.previous_tick)
            self.previous_tick = now
            try:
                self._read_feedback()
                self.last_tau = self._torque()
                if now - self.last_heartbeat > self.config['watchdog_seconds']:
                    if self.state in ('teaching', 'replaying', 'policy'):
                        self._hold(read=False)
                    self.error = 'parent heartbeat 超时，已切换保持；不是实体急停'
                if self.state == 'replaying':
                    elapsed = (now - self.replay_start) * self.replay_speed
                    times = [p[0] for p in self.replay]
                    index = min(len(times)-1, bisect.bisect_right(times, elapsed))
                    if index == len(times)-1 and elapsed + 1e-9 >= times[-1]:
                        target = self.replay[-1][1]
                    else:
                        left, right = self.replay[max(0,index-1)], self.replay[index]
                        ratio = max(0, min(1, (elapsed-left[0]) / max(right[0]-left[0], 1e-9)))
                        target = [a + ratio*(b-a) for a,b in zip(left[1],right[1])]
                    self.hold_target = target[:6]
                    self.gripper_target = target[6]
                    # Limit each emitted step, including a tolerated start
                    # offset and missed scheduler ticks. dt is SDK's period.
                    period = min(max(float(dt), 0), 0.1)
                    self.hold_target = [old + max(-v*period, min(v*period, new-old))
                                        for old,new,v in zip(self.command_target,self.hold_target,self.config['max_joint_velocity'])]
                    if elapsed + 1e-9 >= times[-1] and all(abs(a-b)<1e-9 for a,b in zip(self.hold_target,self.replay[-1][1][:6])):
                        self.state = 'hold'
                        self.replay_done = True
                if self.state == 'policy':
                    period = min(max(float(dt), 0), 0.1)
                    target = [old + max(-v*period, min(v*period, new-old))
                              for old,new,v in zip(self.command_target,self.hold_target,self.config['max_joint_velocity'])]
                    kp, kd = self.config['hold_kp'], self.config['hold_kd']
                elif self.state == 'teaching':
                    ratio = min(1, max(0, (now-self.transition_start) / self.config['transition_seconds']))
                    blend = ratio*ratio*(3-2*ratio)
                    target = [a+blend*(b-a) for a,b in zip(self.hold_target,self.joints[:6])]
                    kp = [a+blend*(b-a) for a,b in zip(self.config['hold_kp'],self.config['teach_kp'])]
                    kd = [a+blend*(b-a) for a,b in zip(self.config['hold_kd'],self.config['teach_kd'])]
                else:
                    target, kp, kd = self.hold_target, self.config['hold_kp'], self.config['hold_kd']
                self._joint_check(target)
                self.command_target = list(target)
            except Exception as exc:
                # Keep the last verified pose and gravity feedforward. Never
                # infer a zero pose from absent feedback or auto-disable.
                self.feedback_valid = False
                self.state, self.error, self.replay = 'fault', str(exc), None
                self.hold_target = self.joints[:6]
                self.gripper_target = self.gripper_effective = self.joints[6]
                target, kp, kd = self.hold_target, self.config['hold_kp'], self.config['hold_kd']
            raw_target = [q*s+z for q,s,z in zip(target,self.config['sign'],self.config['zero'])]
            # Budget measured PD + gravity under each configured torque cap.
            # Hardware current/torque limits still require separate acceptance.
            scaled_kp, scaled_kd = [], []
            for p,d,want,actual,vel,tau,cap in zip(kp,kd,raw_target,self.raw,self.velocities,self.last_tau,self.config['torque_limits']):
                demand = p*abs(want-actual) + d*abs(vel)
                factor = min(1, max(0, cap-abs(tau)) / max(demand, 1e-12))
                scaled_kp.append(p*factor)
                scaled_kd.append(d*factor)
            step = self.config['gripper_rate'] * min(max(float(dt), 0), 0.1)
            diff = self.gripper_target-self.gripper_effective
            self.gripper_effective += max(-step, min(step, diff))
            grip_raw = self.config['gripper_closed'] + self.gripper_effective * (self.config['gripper_open']-self.config['gripper_closed'])
            gkp, gkd = self.config['gripper_kp'], self.config['gripper_kd']
            demand = gkp*abs(grip_raw-self.raw_gripper)+gkd*abs(self.gripper_velocity)
            factor = min(1, self.config['gripper_torque_limit']/max(demand,1e-12))
            try:
                # JointGroup.send_mit() silently suppresses CallError in the
                # pinned SDK. The same single SDK callback sends through its
                # registered MotorBridge handles so errors remain observable.
                for name,p,kp,kd,tau in zip(self.robot.arm.joint_names,raw_target,scaled_kp,scaled_kd,self.last_tau):
                    self.robot._motor_map[name].send_mit(p, 0.0, kp, kd, tau)
                name = self.robot.gripper.joint_names[0]
                self.robot._motor_map[name].send_mit(grip_raw, 0.0, gkp*factor, gkd*factor, 0.0)
            except Exception as exc:
                self.feedback_valid = False
                self.state, self.error, self.replay = 'fault', f'控制发送失败: {exc}', None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    args = parser.parse_args(argv)
    # SDK prints to stdout; keep JSONL isolated from all dependency logs.
    protocol_output, sys.stdout = sys.stdout, sys.stderr
    writer_lock = threading.Lock()
    def emit(value):
        with writer_lock:
            try:
                protocol_output.write(json.dumps(value, allow_nan=False, ensure_ascii=False) + '\n')
                protocol_output.flush()
            except (BrokenPipeError, OSError):
                pass  # Parent loss must not terminate an enabled holding loop.
    try:
        config = json.loads(Path(args.config).read_text(encoding='utf-8'))
        worker = SDKWorker(config)
    except Exception as exc:
        emit(dict(event='snapshot', snapshot=dict(state='fault', powered=False,
                  feedback_valid=False, joints=[0]*7, gripper_target=0,
                  control_hz=0, error=str(exc))))
        return 2
    inbox = queue.Queue()
    def reader():
        for line in sys.stdin:
            inbox.put(line)
        inbox.put(None)
    threading.Thread(target=reader, name='parent-jsonl', daemon=True).start()
    orphan = False
    while True:
        try:
            line = inbox.get(timeout=0.02)
            if line is None:
                orphan = True
                if not worker.powered:
                    worker.command(dict(action='shutdown'))
                    return 0
                with worker.lock:
                    worker._hold(read=False)
                    worker.last_heartbeat = -math.inf
            else:
                try:
                    request = json.loads(line)
                    if not isinstance(request, dict):
                        raise ValueError('JSON 命令需要对象')
                    reply = worker.command(request)
                except Exception as exc:
                    reply = dict(id=None, ok=False, error=str(exc))
                emit(reply)
                if reply.get('ok') and request['action'] == 'shutdown':
                    return 0
        except queue.Empty:
            pass
        worker.poll()
        emit(dict(event='snapshot', snapshot=worker.snapshot()))
        if orphan and not worker.powered:
            return 0


if __name__ == '__main__':
    raise SystemExit(main())
