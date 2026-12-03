"""Isolated synthetic camera input through the actual recorder, writer and commits; no hardware publishers."""
import json
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

import numpy as np

rec = None
if os.getenv('ROS_DOMAIN_ID') == '211':
    try:
        import record_lerobot_official as rec
    except ImportError:
        pass


@unittest.skipIf(rec is None, 'requires isolated domain 211 with ROS and LeRobot')
class FillStorageTest(unittest.TestCase):
    def test_regular_sync_and_dagger_background_save_and_discard(self):
        from collector.sensors.shm_camera import ShmFrame, PIXEL_FORMAT_MJPEG
        import av
        import pyarrow.parquet as pq
        rec.rclpy.init()
        try:
            for dagger in (False, True):
                with self.subTest(dagger=dagger), tempfile.TemporaryDirectory() as directory:
                    root = Path(directory)/'dataset'
                    opts = ['--output-dir', str(root), '--camera','hand_left','--camera','hand_right',
                            '--min-cameras','2','--fps','30','--vcodec','h264','--encoder-threads','1',
                            '--jpeg-decoder','opencv','--allow-jpeg-frame-fill','--image-writer-threads','1']
                    opts += (['--dagger','--action-mode','joint','--with-head','--with-upper-waist']
                             if dagger else ['--no-background-save'])
                    node = rec.OfficialLeRobotRecorder(rec.parse_args(opts))
                    def seed(t, i, bad=None, offset=0):
                        ts = t/1e9
                        v = np.full(node.schema.size,i,np.float32)
                        for stamp in (ts-.004,ts+.004):
                            node.state_buffer.append(rec.StateSample(v,v,stamp,stamp))
                        if dagger:
                            ns = t-2_000_000
                            label = dict(timestamp_ns=ns,authority_epoch=1,authority_timestamp_ns=ns,
                                         trial_id='synth',control_source=int(i>0),is_intervention=int(i>0),
                                         intervention_id=int(i>0))
                            packet = dict(timestamp_ns=ns,authority_epoch=1,origin_authority_epoch=1,command_valid=True,dagger=label)
                            node.dagger.ingest(packet); node.dagger.ingest(packet,gripper=True)
                            groups = {g.name:[float(i)]*g.size for g in node.schema.groups if g.command_target_key}
                            node.action_body_buffer.append(rec.TimedSample(groups,ns/1e9,ns/1e9))
                            node.action_gripper_buffer.append(rec.TimedSample((i,i),ns/1e9,ns/1e9))
                        node.start_image_capture()
                        rows=[]
                        for name in node.args.cameras:
                            raw = rec.cv2.imencode('.jpg',np.full((64,64,3),70+30*i,np.uint8))[1].tobytes()
                            if name==bad: raw=b'broken'
                            stamp=t+(offset if name=='hand_right' else 0)
                            f=ShmFrame(stamp,64,64,3,PIXEL_FORMAT_MJPEG,len(raw),raw)
                            rows.append((name,rec.CAMERA_SPECS[name],f,stamp/1e9))
                        with patch.object(node,'_read_legacy_shm_frames',return_value=rows):
                            node._poll_shm_images()
                        with patch.object(rec.time,'time',return_value=ts+.065):
                            node._record_tick()
                    try:
                        seed(time.time_ns(),0)
                        node.create_dataset()
                        def start():
                            self.assertTrue(node.start_episode('fixture'))
                            if dagger: node.dagger.ready=True  # Synthetic commands only, no control stack.
                            return time.time_ns()+20_000_000
                        t=start()
                        seed(t,0); seed(t+33_333_333,1,'hand_right'); seed(t+66_666_666,2)
                        self.assertFalse(node.episode_invalid,node.episode_invalid_reason)
                        self.assertEqual(node.current_episode_frames,3)
                        self.assertTrue(node.save_current_episode('synthetic-save'))
                        node._poll_background_saves(wait=True)
                        info=json.loads((root/'meta/info.json').read_text())
                        self.assertEqual((info['total_episodes'],info['total_frames']),(1,3))
                        path=root/'annotations/jpeg_repairs/episode_000000.json'
                        manifest=json.loads(path.read_text())
                        repair=manifest['repairs'][0]
                        self.assertEqual((repair['frame_index'],repair['source_frame_index']),(1,0))
                        self.assertEqual(repair['source_minus_anchor_ms'],-33.333333)
                        data=pq.read_table(next((root/'data').rglob('*.parquet'))).to_pydict()
                        self.assertEqual(data['frame_index'],[0,1,2])
                        self.assertEqual([a[0] for a in data['action']],[0,1,2])
                        if dagger:
                            self.assertEqual(data['dagger.control_source'],[0,1,1])
                            self.assertEqual([m[0] for m in data['dagger.action_train_mask']],[0,1,1])
                        for camera in ('hand_left','hand_right'):
                            with av.open(str(next((root/'videos'/('observation.images.'+camera)).rglob('*.mp4')))) as vid:
                                means=[f.to_ndarray(format='rgb24').mean() for f in vid.decode(video=0)]
                            self.assertEqual(len(means),3)
                            if camera=='hand_right': self.assertLess(abs(means[1]-means[0]),3)
                            else: self.assertGreater(means[1]-means[0],20)
                            self.assertGreater(means[2]-means[0],45)
                        t=start()
                        seed(t,0); seed(t+33_333_333,1,'hand_right'); seed(t+66_666_666,2,'hand_right')
                        self.assertTrue(node.episode_invalid)
                        self.assertTrue(node.discard_current_episode('discard-invalid'))
                        t=start(); seed(t,0); seed(t+33_333_333,1,'hand_left')
                        self.assertTrue(node.episode_invalid)
                        node.discard_current_episode('reference-must-not-be-filled')
                        self.assertEqual(list(path.parent.glob('*.json')),[path])
                        self.assertEqual(json.loads(path.read_text()),manifest)
                    finally:
                        node.finish(); node.destroy_node()
        finally:
            rec.rclpy.shutdown()
