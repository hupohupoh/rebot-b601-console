import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from rebot_console.storage import EpisodeStore
from rebot_console.exporter import validate_episode, plan_split, export_dataset, labeled_frames
from tests.test_storage import PNG, frame

class ExportTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.store = EpisodeStore(Path(self.temp.name)/'raw')

    def episode(self, simulation=False, kind='teaching', source=None, times=(0.,.05,.1), review=True, cameras=None):
        provenance = {'simulation':simulation, 'collection_kind':kind}
        if cameras is not None: provenance['camera_names'] = cameras
        if source: provenance['source_demo_id'] = source
        identity = self.store.start('抓起方块', provenance)
        for i,t in enumerate(times):
            self.store.append(identity, frame(t, state=[i*.1]*7, action=[.7]*7, gripper_target=.2+i*.1,
                                  camera_timestamps={name:t for name in (cameras or ['front','wrist'])}),
                              {name:PNG for name in (cameras or ['front','wrist'])})
        self.store.finish(identity)
        if review: self.store.review(identity, True)
        return identity

    def test_future_arm_and_current_gripper_labels_drop_last(self):
        identity = self.episode()
        frames = labeled_frames(self.store.get(identity),self.store.read_frames(identity))
        self.assertEqual(len(frames), 2)
        self.assertEqual(frames[0]['action'], [.1]*6+[.2])
        self.assertEqual(frames[1]['action'][:6], [.2]*6)
        self.assertAlmostEqual(frames[1]['action'][6], .3)
        replay = self.episode(kind='replay',source=identity)
        self.assertEqual(labeled_frames(self.store.get(replay),self.store.read_frames(replay))[0]['action'], [.7]*7)

    def test_checks_review_success_and_recording_state(self):
        identity = self.episode(review=False)
        self.assertFalse(validate_episode(self.store,identity)['valid'])
        self.store.review(identity,False)
        self.assertFalse(validate_episode(self.store,identity)['valid'])
        self.store.review(identity,True)
        self.assertTrue(validate_episode(self.store,identity)['valid'])
        pending = self.store.start('正在记录',{'simulation':False})
        self.assertFalse(validate_episode(self.store,pending)['valid'])

    def test_reviewed_interrupted_episode_validates_with_warning_and_exports(self):
        identity = self.store.start('中断可采纳', {'simulation': False, 'fps': 20})
        for i, t in enumerate((0., .05, .1)):
            self.store.append(
                identity,
                frame(t, state=[i * .1] * 7, action=[.7] * 7, gripper_target=.2 + i * .1,
                      camera_timestamps={'front': t, 'wrist': t}),
                {'front': PNG, 'wrist': PNG},
            )
        self.store.mark_interrupted(identity, 'front 相机与关节时序相差超过一帧')
        self.assertFalse(validate_episode(self.store, identity)['valid'])
        self.store.review(identity, True, '有效素材')
        report = validate_episode(self.store, identity)
        self.assertTrue(report['valid'], report)
        self.assertTrue(any('中断' in w for w in report['warnings']))
        root = Path(self.temp.name) / 'exports_interrupted'
        def fake_export(store, ids, output, repo_id, split):
            output.mkdir(parents=True)
            return {'episodes': len(ids), 'frames': 2}
        with patch('rebot_console.exporter._write_lerobot', side_effect=fake_export):
            result = export_dataset(self.store, [identity], root, 'local/test')
        self.assertEqual(result['episodes'], 1)
        self.assertTrue(any('中断' in w for w in result['warnings']))

    def test_rejects_gaps_stale_camera_and_missing_image(self):
        gap = self.episode(times=(0.,.05,.2))
        self.assertIn('时间', ' '.join(validate_episode(self.store,gap)['errors']))
        identity = self.episode()
        path = self.store.episode_path(identity)/'frames.jsonl'
        frames = self.store.read_frames(identity)
        frames[1]['camera_timestamps']['wrist'] = -.2
        path.write_text(''.join(json.dumps(f)+'\n' for f in frames),encoding='utf-8')
        self.assertIn('相机', ' '.join(validate_episode(self.store,identity)['errors']))
        (self.store.episode_path(identity)/frames[0]['images']['front']).unlink()
        self.assertIn('图像', ' '.join(validate_episode(self.store,identity)['errors']))

    def test_split_never_leaks_lineage_and_is_order_independent(self):
        a = self.episode()
        b = self.episode(kind='replay',source=a)
        c = self.episode()
        result = plan_split(self.store,[a,b,c],.5)
        self.assertEqual(result,plan_split(self.store,[c,b,a],.5))
        self.assertEqual(a in result['train'], b in result['train'])
        self.assertEqual(set(result['train']+result['validation']), {a,b,c})

    def test_mock_export_requires_explicit_gate_and_simulation_directory(self):
        identity = self.episode(simulation=True)
        root = Path(self.temp.name)/'exports'
        with self.assertRaisesRegex(ValueError,'模拟'):
            export_dataset(self.store,[identity],root,'local/test')
        self.assertFalse(root.exists())
        captured = {}
        def fake_export(store, ids, output, repo_id, split):
            captured['output'] = output
            output.mkdir(parents=True)
            return {'episodes':len(ids),'frames':2}
        with patch('rebot_console.exporter._write_lerobot', side_effect=fake_export):
            result = export_dataset(self.store,[identity],root,'local/test',allow_simulation=True)
        self.assertIn('simulation', Path(result['path']).parts)
        provenance = json.loads((Path(result['path'])/'rebot_provenance.json').read_text(encoding='utf-8'))
        self.assertTrue(provenance['simulation'])
        self.assertTrue(result['simulation'])

    def test_actual_capture_gaps_invalid_feedback_and_path_escape_fail(self):
        identity = self.episode()
        frames = self.store.read_frames(identity)
        for i, snapshot in enumerate(frames):
            snapshot['source_timestamp'] = (0., .05, .25)[i]
        frames[1]['feedback_valid'] = False
        frames[0]['images']['front'] = '../outside.png'
        path = self.store.episode_path(identity)/'frames.jsonl'
        path.write_text(''.join(json.dumps(f)+'\n' for f in frames),encoding='utf-8')
        errors = ' '.join(validate_episode(self.store,identity)['errors'])
        self.assertIn('实际采集时间',errors)
        self.assertIn('反馈',errors)
        self.assertIn('图像',errors)

    def test_minor_loop_jitter_within_two_periods_validates(self):
        # Simulate 20 FPS (period=0.05s) with realistic USB/OS micro-jitter within [0.1*T, 2.0*T].
        identity = self.episode(times=(0.0, 0.05, 0.10))
        frames = self.store.read_frames(identity)
        frames[0]['source_timestamp'] = 0.0
        frames[1]['source_timestamp'] = 0.085  # 1.7 * T
        frames[2]['source_timestamp'] = 0.100  # 0.3 * T
        path = self.store.episode_path(identity) / 'frames.jsonl'
        path.write_text(''.join(json.dumps(f) + '\n' for f in frames), encoding='utf-8')
        report = validate_episode(self.store, identity)
        self.assertTrue(report['valid'], report['errors'])

    def test_separate_export_calls_cannot_leak_lineage(self):
        identity = self.episode()
        replay = self.episode(kind='replay',source=identity)
        root = Path(self.temp.name)/'exports'
        def fake_export(store, ids, output, repo_id, split):
            output.mkdir(parents=True)
            return {'episodes':len(ids),'frames':2}
        with patch('rebot_console.exporter._write_lerobot',side_effect=fake_export):
            export_dataset(self.store,[identity],root,'local/test',split='train')
            with self.assertRaisesRegex(ValueError,'泄漏'):
                export_dataset(self.store,[replay],root,'local/test',split='validation')

    def test_replay_cannot_disguise_simulation_source_as_real(self):
        original = self.episode(simulation=True)
        replay = self.episode(kind='replay',source=original,simulation=False)
        self.assertFalse(validate_episode(self.store,replay)['valid'])

    def test_single_camera_validates_and_export_manifest_preserves_schema(self):
        identity = self.episode(cameras=['front'])
        self.assertTrue(validate_episode(self.store,identity)['valid'])
        def fake_export(store, ids, output, repo_id, split):
            output.mkdir(parents=True)
            return {'episodes':len(ids),'frames':2}
        with patch('rebot_console.exporter._write_lerobot',side_effect=fake_export):
            summary = export_dataset(self.store,[identity],Path(self.temp.name)/'single','local/front')
        provenance = json.loads((Path(summary['path'])/'rebot_provenance.json').read_text(encoding='utf-8'))
        self.assertEqual(provenance['camera_names'],['front'])
        self.assertEqual(provenance['units'],self.store.get(identity)['units'])

    def test_inconsistent_episode_and_frame_camera_schemas_reject(self):
        front = self.episode(cameras=['front'])
        dual = self.episode()
        with self.assertRaisesRegex(ValueError,'相机'):
            export_dataset(self.store,[front,dual],Path(self.temp.name)/'mixed','local/mixed')
        frames = self.store.read_frames(front)
        frames[1]['images']['wrist'] = frames[1]['images']['front']
        path = self.store.episode_path(front)/'frames.jsonl'
        path.write_text(''.join(json.dumps(f)+'\n' for f in frames),encoding='utf-8')
        self.assertFalse(validate_episode(self.store,front)['valid'])

    def test_mixed_real_and_simulation_dataset_is_rejected(self):
        with self.assertRaisesRegex(ValueError,'混合'):
            export_dataset(self.store,[self.episode(),self.episode(simulation=True)],Path(self.temp.name)/'out','local/test',allow_simulation=True)

if __name__ == '__main__': unittest.main()
