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
        from collector.sensors.shm_camera import ShmFrame, PIXEL_FORMAT_MJPEG, PIXEL_FORMAT_DEPTH16
        import av
        import pyarrow.parquet as pq
        rec.rclpy.init()
        try:
            for dagger in (False, True):
                with self.subTest(dagger=dagger), tempfile.TemporaryDirectory() as directory:
                    root = Path(directory)/'dataset'
                    opts = ['--output-dir', str(root), '--camera','hand_left','--camera','hand_right',
                            '--camera','rgbd_head_color','--with-depth','--min-cameras','4',
                            '--fps','30','--vcodec','h264','--encoder-threads','1',
                            '--jpeg-decoder','nvjpeg' if os.getenv('COLLECTOR_TEST_NVJPEG')=='1' else 'opencv',
                            '--allow-jpeg-frame-fill','--image-writer-threads','1']
                    opts += (['--dagger','--action-mode','joint','--with-head','--with-upper-waist']
                             if dagger else ['--no-background-save'])
                    node = rec.OfficialLeRobotRecorder(rec.parse_args(opts))
                    def seed(t, i, bad=None, offset=0, missing=None, takeover=False):
                        ts = t/1e9
                        v = np.full(node.schema.size,i,np.float32)
                        for stamp in (ts-.004,ts+.004):
                            node.state_buffer.append(rec.StateSample(v,v,stamp,stamp))
                        if dagger:
                            ns = t-2_000_000
                            epoch=2 if takeover else 1
                            label = dict(timestamp_ns=ns,authority_epoch=epoch,
                                         authority_timestamp_ns=ns if takeover else (node.dagger.started_ns or ns),
                                         trial_id='synth',control_source=int(takeover),is_intervention=int(takeover),
                                         intervention_id=int(takeover))
                            packet = dict(timestamp_ns=ns,authority_epoch=epoch,origin_authority_epoch=epoch,command_valid=True,dagger=label)
                            node.dagger.ingest(packet); node.dagger.ingest(packet,gripper=True)
                            groups = {g.name:[float(i)]*g.size for g in node.schema.groups if g.command_target_key}
                            node.action_body_buffer.append(rec.TimedSample(groups,ns/1e9,ns/1e9))
                            node.action_gripper_buffer.append(rec.TimedSample((i,i),ns/1e9,ns/1e9))
                        node.start_image_capture()
                        rows=[]
                        for name in node.args.cameras:
                            if name==missing: continue
                            depth=name in node.args.depth_cameras
                            raw = (np.full((64,64),1000+300*i,np.uint16).tobytes() if depth else
                                   rec.cv2.imencode('.jpg',np.full((64,64,3),70+30*i,np.uint8))[1].tobytes())
                            if name in ((bad,) if isinstance(bad,str) else bad or ()):
                                # Both outer markers are intact. The selected decoder must reject the header.
                                raw=bytes.fromhex('ffd8ffe000104a46494600') + bytes(16) + bytes.fromhex('ffd9')
                            stamp=t+(offset if name=='hand_right' else 0)
                            f=ShmFrame(stamp,64,64,1 if depth else 3,PIXEL_FORMAT_DEPTH16 if depth else PIXEL_FORMAT_MJPEG,len(raw),raw)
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
                            # Previous fixtures run faster than their synthetic clock.
                            # Move the new episode past any buffered future publications.
                            newest=max((s.source_ns or 0 for s in node.latest_images.values()),default=0)
                            return max(time.time_ns(),newest)+20_000_000
                        t=start()
                        seed(t,0); seed(t+33_333_333,1,('hand_right','rgbd_head_color')); seed(t+66_666_666,2,takeover=True)
                        self.assertFalse(node.episode_invalid,node.episode_invalid_reason)
                        self.assertEqual(node.current_episode_frames,3)
                        self.assertTrue(node.save_current_episode('synthetic-save'))
                        node._poll_background_saves(wait=True)
                        info=json.loads((root/'meta/info.json').read_text())
                        self.assertEqual((info['total_episodes'],info['total_frames']),(1,3))
                        path=root/'annotations/jpeg_repairs/episode_000000.json'
                        manifest=json.loads(path.read_text())
                        repair=manifest['repairs'][0]
                        self.assertEqual({r['camera'] for r in manifest['repairs']},
                                         {'hand_right','rgbd_head_color','rgbd_head_depth'})
                        self.assertTrue(all(r['source_stamp_ns']==t for r in manifest['repairs']))
                        self.assertEqual((repair['frame_index'],repair['source_frame_index']),(1,0))
                        self.assertEqual(repair['source_minus_anchor_ms'],-33.333333)
                        data=pq.read_table(next((root/'data').rglob('*.parquet'))).to_pydict()
                        self.assertEqual(data['frame_index'],[0,1,2])
                        self.assertEqual([a[0] for a in data['action']],[0,1,2])
                        if dagger:
                            self.assertEqual(data['dagger.control_source'],[0,0,1])
                            self.assertEqual([m[0] for m in data['dagger.action_train_mask']],[0,0,1])
                        for camera in node.args.cameras:
                            with av.open(str(next((root/'videos'/('observation.images.'+camera)).rglob('*.mp4')))) as vid:
                                fmt='gray16le' if camera in node.args.depth_cameras else 'rgb24'
                                means=[f.to_ndarray(format=fmt).mean() for f in vid.decode(video=0)]
                            self.assertEqual(len(means),3)
                            if camera!='hand_left': self.assertLess(abs(means[1]-means[0]),3)
                            else: self.assertGreater(means[1]-means[0],20)
                            self.assertGreater(means[2]-means[0],45)
                        t=start()
                        seed(t,0); seed(t+33_333_333,1,offset=33_341_885); seed(t+66_666_666,2,missing='hand_right')
                        self.assertEqual(node.current_episode_frames,3)
                        self.assertEqual(len(node.jpeg_fill.records),1)
                        skew=node.jpeg_fill.records[0]
                        self.assertEqual((skew['reason'],skew['source_stamp_ns'],skew['candidate_stamp_ns']),
                                         ('unsynchronized_camera',t,t+33_333_333+33_341_885))
                        self.assertTrue(node.discard_current_episode('peer-skew'))
                        t=start()
                        seed(t,0); seed(t+33_333_333,1,missing='hand_left'); seed(t+68_055_868,2)
                        with patch.object(rec.time,'time',return_value=(t+68_055_868)/1e9+.067):
                            node._record_tick()
                        self.assertEqual(node.current_episode_frames,3)
                        repair=node.jpeg_fill.records[0]
                        self.assertEqual((repair['anchor_stamp_ns'],repair['source_stamp_ns'],repair['reason']),
                                         (t+33_333_333,t,'reference_gap'))
                        self.assertEqual([a[0] for a in node.dataset.writer.episode_buffer['action']],[0,1,2])
                        self.assertTrue(node.discard_current_episode('discard-gap-test'))
                        t=start(); seed(t,0)
                        for i in range(1,5):
                            seed(t+round(i*1e9/30),i,'hand_left')
                        self.assertFalse(node.is_recording)
                        self.assertFalse(node.episode_invalid)
                        self.assertEqual(node.current_episode_frames,4,(node.episode_invalid_reason,node.jpeg_fill.truncation))
                        self.assertTrue(node.save_current_episode('save-prefix'))
                        node._poll_background_saves(wait=True)
                        m=json.loads((path.parent/'episode_000001.json').read_text())
                        self.assertEqual(m['cameras']['hand_left'],dict(filled=3,max_consecutive=3))
                        self.assertEqual(m['truncation']['frame_index'],4)
                        if dagger:
                            t=start(); seed(t,0); seed(t+33_333_333,1,'hand_right',takeover=True)
                            self.assertFalse(node.is_recording)
                            self.assertEqual(node.current_episode_frames,1)
                            self.assertTrue(node.discard_current_episode('never-cross-authority'))
                        self.assertEqual(json.loads(path.read_text()),manifest)
                    finally:
                        node.finish(); node.destroy_node()
        finally:
            rec.rclpy.shutdown()
