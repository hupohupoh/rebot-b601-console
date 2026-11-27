import base64
import json
from pathlib import Path
import tempfile
import unittest
from rebot_console.storage import EpisodeStore

PNG = base64.b64decode('iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+aF6cAAAAASUVORK5CYII=')

def frame(t=0., **changes):
    value = dict(timestamp=t, state=[0.] * 7, action=[0.] * 7, gripper_target=.4,
                 feedback_valid=True, mode='teaching', camera_timestamps={'front':t,'wrist':t})
    value.update(changes)
    return value

class StoreTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.store = EpisodeStore(self.temp.name)
        self.id = self.store.start('抓起方块', {'simulation':True})

    def test_record_finish_review_and_images_are_durable(self):
        self.store.append(self.id, frame(), {'front':PNG,'wrist':PNG})
        self.store.append(self.id, frame(.05), {'front':PNG,'wrist':PNG})
        meta = self.store.finish(self.id)
        self.assertEqual(meta['frame_count'], 2)
        self.assertEqual(meta['status'], 'finished')
        self.assertIsNone(meta['success'])
        self.assertEqual(meta['review_status'], 'pending')
        meta = self.store.review(self.id, True, '可训练')
        self.assertEqual(meta['review_status'], 'approved')
        self.assertEqual(meta['note'], '可训练')
        reopened = EpisodeStore(self.temp.name)
        self.assertTrue(reopened.get(self.id)['success'])
        recorded = reopened.read_frames(self.id)
        self.assertEqual((Path(self.temp.name)/self.id/recorded[0]['images']['front']).read_bytes(), PNG)
        self.assertEqual(len(list((Path(self.temp.name)/self.id).glob('*.tmp'))), 0)
        with self.assertRaises(ValueError):
            self.store.append(self.id, frame(.1), {})

    def test_rejects_invalid_vectors_and_feedback(self):
        for changes in ({'state':[0]*6}, {'action':[0]*6+[float('nan')]},
                        {'state':[0]*6+[float('inf')]}, {'feedback_valid':'true'},
                        {'timestamp':-1}, {'gripper_target':1.1}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.store.append(self.id, frame(**changes), {'front':PNG,'wrist':PNG})
        self.assertEqual(self.store.read_frames(self.id), [])

    def test_monotonic_timestamps_and_safe_ids(self):
        self.store.append(self.id, frame(), {})
        with self.assertRaises(ValueError):
            self.store.append(self.id, frame(), {})
        for value in ('../other', '/tmp/x', 'x/y', '..', 'x\\y'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.store.get(value)

    def test_recordings_survive_restart_as_interrupted(self):
        self.store.append(self.id, frame(), {})
        reopened = EpisodeStore(self.temp.name)
        meta = reopened.get(self.id)
        self.assertEqual(meta['status'], 'interrupted')
        self.assertEqual(meta['frame_count'], 1)
        reviewed = reopened.review(self.id, True, '可用中断片段')
        self.assertTrue(reviewed['success'])
        empty_id = reopened.start('无帧中断', {'simulation': True})
        reopened.mark_interrupted(empty_id, '无有效帧')
        with self.assertRaises(ValueError):
            reopened.review(empty_id, True)
        active_id = reopened.start('录制中', {'simulation': True})
        reopened.append(active_id, frame(), {})
        with self.assertRaises(ValueError):
            reopened.review(active_id, True)

    def test_camera_configuration_and_units_are_preserved(self):
        identity = self.store.start('单相机', {'simulation':False,'camera_names':['front'],
                                            'units':'six_model_rad_gripper_0_closed_1_open'})
        meta = self.store.get(identity)
        self.assertEqual(meta['camera_names'],['front'])
        self.assertEqual(meta['units'],'six_model_rad_gripper_0_closed_1_open')
        for names in ([],['front','front'],['other'],'front'):
            with self.subTest(names=names), self.assertRaises(ValueError):
                self.store.start('无效相机',{'simulation':False,'camera_names':names})

    def test_replay_inherits_lineage_and_list_newest_first(self):
        self.store.finish(self.id)
        replay = self.store.start('回放', {'simulation':True,'collection_kind':'replay','source_demo_id':self.id})
        self.assertEqual(self.store.get(replay)['source_demo_id'], self.id)
        self.assertEqual(self.store.list()[0]['id'], replay)
        with self.assertRaises(ValueError):
            self.store.start('坏来源', {'simulation':False,'collection_kind':'replay'})

if __name__ == '__main__': unittest.main()
