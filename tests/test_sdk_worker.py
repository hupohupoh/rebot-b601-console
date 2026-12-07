"""Hardware-free contract tests; no SDK import and no CAN access."""
import copy
import math
from types import SimpleNamespace
import unittest

try:
    from rebot_console.sdk_worker import SDKWorker, validate_config
except ImportError:
    SDKWorker = None
    validate_config = None


def configuration():
    return dict(calibration_confirmed=True, hardware_verified=True,
                zero=[0.1] * 6, sign=[-1, 1, 1, 1, 1, 1],
                joint_limits=[[-2, 2]] * 6, torque_limits=[5] * 6,
                max_joint_velocity=[0.5] * 6,
                gripper_closed=0.0, gripper_open=1.0, gripper_kp=2,
                gripper_kd=0.1, gripper_torque_limit=1, gripper_rate=0.5,
                teach_kp=[1] * 6, teach_kd=[0.1] * 6,
                hold_kp=[10] * 6, hold_kd=[0.5] * 6,
                transition_seconds=0.5, control_hz=100,
                feedback_timeout=0.2, watchdog_seconds=2,
                replay_start_tolerance=0.1,
                feedback_timestamp=dict(field='timestamp', unit='seconds',
                                        clock='monotonic', verified=True))


class FakeMotor:
    def __init__(self, now, pos):
        self.state = SimpleNamespace(timestamp=now, pos=pos, vel=0, status_code=0)
        self.enabled = 0
        self.disabled = 0
        self.sent = []
        self.fail_send = False

    def get_state(self):
        return self.state

    def enable(self):
        self.enabled += 1

    def disable(self):
        self.disabled += 1

    def send_mit(self, pos, vel, kp, kd, tau):
        if self.fail_send:
            raise RuntimeError('CAN send failed')
        self.sent.append(dict(pos=pos, vel=vel, kp=kp, kd=kd, tau=tau))


class FakeGroup:
    def __init__(self, robot, names):
        self.robot, self.joint_names = robot, names
        self.num_joints = len(names)
        self.modes = 0

    @property
    def sent(self):
        motors = [self.robot._motor_map[n] for n in self.joint_names]
        return [{key: [m.sent[i][key] for m in motors]
                 for key in ('pos', 'vel', 'kp', 'kd', 'tau')}
                for i in range(min(len(m.sent) for m in motors))]

    def get_positions(self):
        return [self.robot._motor_map[n].state.pos for n in self.joint_names]

    def get_velocities(self):
        return [self.robot._motor_map[n].state.vel for n in self.joint_names]

    def mode_mit(self):
        self.modes += 1
        return True

    def send_mit(self, pos, **kwargs):
        raise AssertionError('SDK group send silently suppresses CallError; use strict motor handles')


class FakeRobot:
    def __init__(self, now):
        names = ['joint' + str(i) for i in range(6)] + ['gripper']
        self._motor_map = {n: FakeMotor(now, 0.1 if i < 6 else 0.3)
                           for i, n in enumerate(names)}
        self.arm = FakeGroup(self, names[:6])
        self.gripper = FakeGroup(self, names[6:])
        self.connects = 0
        self.disconnects = 0
        self.starts = 0
        self.stops = 0
        self.callback = None

    def connect(self):
        self.connects += 1

    def start_control_loop(self, callback, rate):
        self.starts += 1
        self.callback = callback

    def stop_control_loop(self):
        self.stops += 1

    def disconnect(self):
        self.disconnects += 1


class WorkerTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(SDKWorker, 'SDK worker implementation is required')
        self.now = 100.0
        self.config = configuration()
        self.robot = FakeRobot(self.now)
        self.gravity_inputs = []
        def gravity(q):
            self.gravity_inputs.append(list(q))
            return [1] * 6
        self.worker = SDKWorker(self.config, self.robot, gravity,
                                clock=lambda: self.now)

    def command(self, action, **payload):
        return self.worker.command(dict(id=1, action=action, **payload))

    def tick(self, elapsed=0.01, fresh=True):
        self.now += elapsed
        if fresh:
            for motor in self.robot._motor_map.values():
                motor.state.timestamp = self.now
        self.robot.callback(self.robot, elapsed)

    def teach(self):
        self.assertTrue(self.command('connect')['ok'])
        result = self.command('teach')
        self.assertTrue(result['ok'], result)

    def test_connect_never_enables_or_sends_motion(self):
        self.assertTrue(self.command('connect')['ok'])
        self.assertEqual(sum(m.enabled for m in self.robot._motor_map.values()), 0)
        self.assertEqual(self.robot.starts, 0)
        self.assertEqual(self.robot.arm.sent, [])
        self.assertFalse(self.worker.snapshot()['powered'])
        self.assertTrue(self.worker.snapshot()['connected'])

    def test_sample_time_is_assembly_time_and_feedback_time_is_separate(self):
        self.now += 0.1
        self.command('connect')
        snap = self.worker.snapshot()
        self.assertIn('sample_timestamp', snap)
        self.assertAlmostEqual(snap['sample_timestamp'], 100.1)
        self.assertAlmostEqual(snap['feedback_timestamp'], 100.0)
        self.assertEqual(snap['feedback_timestamp_clock'], 'monotonic')
        self.now += 0.01
        self.assertEqual(self.worker.snapshot()['sample_timestamp'], snap['sample_timestamp'])

    def test_mapping_once_and_motor_torque_sign(self):
        self.robot._motor_map['joint0'].state.pos = -0.4
        self.command('connect')
        self.assertAlmostEqual(self.worker.snapshot()['joints'][0], 0.5)
        self.command('teach')
        self.tick(0.6)
        sent = self.robot.arm.sent[-1]
        self.assertAlmostEqual(sent['pos'][0], -0.4)
        self.assertEqual(self.gravity_inputs[-1][0], 0.5)
        self.assertEqual(sent['tau'][0], -1)

    def test_unverified_calibration_blocks_enable(self):
        self.worker.config['calibration_confirmed'] = False
        self.command('connect')
        self.assertFalse(self.command('teach')['ok'])
        self.assertEqual(sum(m.enabled for m in self.robot._motor_map.values()), 0)

    def test_missing_timestamp_or_stale_feedback_blocks_enable(self):
        self.command('connect')
        del self.robot._motor_map['joint0'].state.timestamp
        self.assertFalse(self.command('teach')['ok'])
        self.assertFalse(self.worker.snapshot()['feedback_valid'])
        self.assertEqual(self.robot.starts, 0)

    def test_nonfinite_and_out_of_range_rejected(self):
        self.teach()
        for value in (float('nan'), float('inf'), -0.1, 1.1, True):
            self.assertFalse(self.command('gripper', value=value)['ok'])
        frames = [dict(timestamp=0, state=[0]*7, action=[3]*6+[0.3])]
        self.assertFalse(self.command('replay_start', frames=frames, speed=1)['ok'])

    def test_stop_holds_current_position_and_keeps_single_sender(self):
        self.teach()
        self.robot._motor_map['joint1'].state.pos = 0.4
        self.command('stop')
        self.tick()
        self.assertEqual(self.worker.snapshot()['state'], 'hold')
        self.assertTrue(self.worker.snapshot()['powered'])
        self.assertEqual(self.robot.arm.sent[-1]['pos'][1], 0.4)
        self.assertEqual(self.robot.starts, 1)
        self.assertEqual(self.robot.stops, 0)
        self.assertEqual(self.robot.disconnects, 0)

    def test_gripper_command_targets_requested_position_with_slew_limit(self):
        self.teach()
        self.command('gripper', value=1)
        self.tick(0.1)
        self.assertAlmostEqual(self.robot.gripper.sent[-1]['pos'][0], 0.35)
        self.assertEqual(self.worker.snapshot()['gripper_target'], 1)
        self.assertEqual(self.robot.starts, 1)

    def test_snapshot_action_is_effective_target_for_recording(self):
        self.teach()
        self.command('gripper', value=1)
        self.tick(0.1)
        snap = self.worker.snapshot()
        self.assertIn('action', snap, 'recording needs the effective controller target')
        self.assertAlmostEqual(snap['action'][6], 0.35)
        self.assertEqual(snap['requested_action'][6], 1)
        self.assertEqual(snap['action'][:6], self.worker.command_target)

    def test_watchdog_moves_to_hold_without_disable(self):
        self.teach()
        self.tick(2.1)
        snap = self.worker.snapshot()
        self.assertEqual(snap['state'], 'hold')
        self.assertTrue(snap['powered'])
        self.assertIn('heartbeat', snap['error'])

    def test_watchdog_does_not_follow_drift_after_entering_hold(self):
        self.teach()
        self.tick(2.1)
        self.robot._motor_map['joint1'].state.pos = 0.4
        self.tick()
        self.assertAlmostEqual(self.robot.arm.sent[-1]['pos'][1], 0.1)

    def test_disconnect_refuses_until_explicit_supported_disarm(self):
        self.teach()
        self.assertFalse(self.command('disconnect')['ok'])
        self.assertFalse(self.command('disarm', supported=False)['ok'])
        self.assertEqual(self.robot.disconnects, 0)
        self.assertTrue(self.command('hold')['ok'])
        self.assertTrue(self.command('disarm', supported=True)['ok'])
        self.assertEqual(sum(m.disabled for m in self.robot._motor_map.values()), 7)
        self.assertTrue(self.command('disconnect')['ok'])

    def test_motor_send_failure_is_exposed_without_automatic_disable(self):
        self.teach()
        self.robot._motor_map['joint0'].fail_send = True
        self.tick()
        self.assertEqual(self.worker.snapshot()['state'], 'fault')
        self.assertIn('CAN send failed', self.worker.snapshot()['error'])
        self.assertFalse(self.worker.snapshot()['feedback_valid'])
        self.assertTrue(self.worker.snapshot()['powered'])
        self.assertEqual(sum(m.disabled for m in self.robot._motor_map.values()), 0)

    def test_dm_enabled_status_is_accepted(self):
        self.teach()
        for m in self.robot._motor_map.values():
            m.state.status_code = 1
        self.tick()
        self.assertTrue(self.worker.snapshot()['feedback_valid'])
        self.assertEqual(self.worker.snapshot()['state'], 'teaching')

    def test_replay_initial_tolerance_does_not_allow_velocity_jump(self):
        self.teach()
        frames = [dict(timestamp=0, state=[0]*6+[0.3], action=[0.09]*6+[0.3]),
                  dict(timestamp=1, state=[0]*6+[0.3], action=[0.2]*6+[0.3])]
        self.assertTrue(self.command('replay_start', frames=frames, speed=1)['ok'])
        self.tick(0.01)
        self.assertLessEqual(abs(self.robot.arm.sent[-1]['pos'][1]-0.1), 0.005001)

    def test_stale_runtime_feedback_holds_last_valid_target(self):
        self.teach()
        self.tick()
        self.tick(0.3, fresh=False)
        snap = self.worker.snapshot()
        self.assertEqual(snap['state'], 'fault')
        self.assertFalse(snap['feedback_valid'])
        self.assertTrue(snap['powered'])
        self.assertEqual(len(self.robot.arm.sent), 2)

    def test_replay_interpolates_and_finishes_in_hold(self):
        self.teach()
        self.command('hold')
        frames = [dict(timestamp=0, state=[0]*6+[0.3], action=[0]*6+[0.3]),
                  dict(timestamp=1, state=[0.2]*6+[0.5], action=[0.2]*6+[0.5])]
        result = self.command('replay_start', frames=frames, speed=0.5)
        self.assertTrue(result['ok'], result)
        for _ in range(10):
            self.tick(0.1)
        self.assertAlmostEqual(self.robot.arm.sent[-1]['pos'][1], 0.2)
        snap = self.worker.snapshot()
        self.assertAlmostEqual(snap['action'][1], 0.1)
        self.assertAlmostEqual(snap['action'][1], self.robot.arm.sent[-1]['pos'][1]-0.1)
        self.assertNotEqual(snap['action'][1], snap['joints'][1])
        self.command('heartbeat')
        for _ in range(10):
            self.tick(0.1)
        self.assertEqual(self.worker.snapshot()['state'], 'hold')

    def test_replay_jump_and_excess_speed_rejected(self):
        self.teach()
        frames = [dict(timestamp=0, state=[1]*6+[0.3], action=[1]*6+[0.3])]
        self.assertFalse(self.command('replay_start', frames=frames, speed=1)['ok'])
        frames[0]['action'] = [0]*6+[0.3]
        self.assertFalse(self.command('replay_start', frames=frames, speed=1.1)['ok'])

    def test_config_rejects_bad_mapping_and_limits(self):
        for key, value in [('sign', [0]*6), ('zero', [math.nan]*6),
                           ('joint_limits', [[1, -1]]*6),
                           ('torque_limits', [0]*6)]:
            cfg = copy.deepcopy(self.config)
            cfg[key] = value
            with self.assertRaises(ValueError, msg=key):
                validate_config(cfg)


if __name__ == '__main__':
    unittest.main()
