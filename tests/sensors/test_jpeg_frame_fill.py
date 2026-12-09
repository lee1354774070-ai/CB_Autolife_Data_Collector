from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import json
import unittest
from unittest.mock import Mock

import cv2
import numpy as np

from collector.sensors.jpeg_decoding import decode_camera_jpegs, is_bad_jpeg_error, isolate_bad_jpegs
from collector.sensors.jpeg_frame_fill import CameraGap, JpegFrameFill, RGBD, write_fill_manifest
from collector.sensors.shm_camera import PIXEL_FORMAT_MJPEG, ShmFrame


T = 1_795_000_000_000_000_000


def sample(offset=0, bad=False):
    ns = T + offset
    return NS(source_ns=ns, stamp_sec=ns/1e9, received_sec=ns/1e9,
              bad_jpeg_id=71 if bad else None, image_hwc=None if bad else object(), native_size=(640,480))


class FillTest(unittest.TestCase):
    def setUp(self):
        self.fill = JpegFrameFill(30)

    def plan(self, target, rows, buffers=None, *, i=1, virtual=False, authority=None):
        buffers = buffers or {n: [s] if s else [] for n,s in rows.items()}
        return self.fill.plan(rows, buffers, T+target, 'left', virtual, i, T-200_000_000,
                              (T+target)/1e9+.05, .03, .25, authority)

    def test_unlimited_incidents_bounded_runs_and_exact_manifest(self):
        for i in range(20):
            at = round(i*1e9/30)
            plan = self.plan(at, {'left':sample(at),'right':sample(at, i%4 != 0)}, i=i)
            self.fill.commit(plan, T+at, False, i)
        self.assertEqual(self.fill.summary(), {'left':dict(filled=0,max_consecutive=0),
                                               'right':dict(filled=15,max_consecutive=3)})
        self.assertEqual(self.fill.records[-1]['source_frame_index'],16)
        self.assertEqual(self.fill.records[-1]['source_minus_anchor_ms'],-100.)
        with self.assertRaises(CameraGap):
            self.plan(round(20*1e9/30),{'left':sample(round(20*1e9/30)), 'right':None}, i=20)
        with TemporaryDirectory() as d:
            write_fill_manifest(d,7,20,self.fill.audit())
            p=Path(d)/'annotations/jpeg_repairs/episode_000007.json'
            self.assertEqual(json.loads(p.read_text())['repairs'], self.fill.records)
            with self.assertRaises(FileExistsError):
                write_fill_manifest(d,7,20,self.fill.audit())
        self.fill.reset()
        self.assertIsNone(self.fill.audit())
        with self.assertRaises(CameraGap):
            self.plan(0, {'left':sample(),'right':None})

    def test_nearest_causal_real_source_and_row_wide_span(self):
        left, past, future = sample(), sample(-33_000_000), sample(33_341_885)
        plan = self.plan(0, {'left':left,'right':future}, {'left':[left],'right':[sample(-40_000_000),past,future]})
        self.assertIs(plan.images['right'],past)
        self.assertIsNone(plan.repairs['right']['source_frame_index'])  # A real FIFO exposure, not a written row.
        for fps, bound in [(15,100_000_000),(30,100_000_000),(60,50_000_000)]:
            self.fill = JpegFrameFill(fps)
            for extra in (0,1):
                right = sample(-bound-extra)
                if extra:
                    with self.assertRaises(CameraGap):
                        self.plan(0, {'left':left,'right':right})
                else:
                    self.assertIs(self.plan(0, {'left':left,'right':right}).images['right'],right)
        self.fill = JpegFrameFill(30)
        old, other = sample(-90_000_000), sample(20_000_000)
        with self.assertRaises(CameraGap):
            self.plan(0, {'left':left, 'right':old, 'head':other})
        plan=self.plan(0, {'left':left, 'right':old,'head':other},
            {'left':[left], 'right':[old], 'head':[sample(-5_000_000),other]})
        self.assertEqual(plan.repairs['head']['reason'],'row_time_span')

    def test_no_untrusted_prestart_future_stale_or_cross_authority_fills(self):
        for s in (sample(1), sample(-210_000_000), sample(-1,True)):
            with self.assertRaises(CameraGap):
                self.plan(0, {'left':sample(),'r':None},{'left':[], 'r':[s]})
        for attr,val in [('source_ns',None),('received_sec',(T-1_000_000_000)/1e9),('native_size',(32,32))]:
            old=sample(-10); setattr(old,attr,val)
            with self.assertRaises(CameraGap):
                self.plan(0, {'left':sample(), 'r':sample(0,True)}, {'left':[], 'r':[old]})
        with self.assertRaises(CameraGap):
            self.plan(0,{'left':sample(),'r':sample(-40_000_000)},authority=lambda *_:False)
        untimed=sample(); untimed.source_ns=None
        with self.assertRaises(CameraGap):
            self.plan(0,{'left':sample(),'r':sample(-40_000_000),'extra':untimed})

    def test_rgbd_requires_one_real_publication_and_never_borrows_across_channels(self):
        c,d=RGBD
        rows={'left':sample(),c:sample(0,True),d:sample()}
        color,depth=sample(-20_000_000),sample(-20_000_000)
        bufs={'left':[rows['left']],c:[color,rows[c]],d:[depth,sample(-5_000_000),rows[d]]}
        plan=self.plan(0,rows,bufs)
        self.assertIs(plan.images[c],color); self.assertIs(plan.images[d],depth)
        self.assertEqual(set(plan.repairs),{c,d})
        bufs[d]=[rows[d]]
        with self.assertRaises(CameraGap): self.plan(0,rows,bufs)

    def test_reference_grid_367_jitter_and_real_time_watermark(self):
        self.fill.clock_origin=T
        f=sample(68_055_868)
        self.assertEqual(self.fill.missing_slot(f,False,T/1e9,.06,.45),T+33_333_333)
        self.fill.clock_slots=1
        self.assertIsNone(self.fill.missing_slot(f,False,T/1e9,.06,.45))
        self.assertIsNone(self.fill.missing_slot(None,True,T/1e9+1,.06,.45))
        self.assertIsNone(self.fill.missing_slot(None,False,T/1e9+.07,.06,.45))
        self.assertEqual(self.fill.missing_slot(None,False,T/1e9+.2,.06,.45),T+66_666_667)

    def test_identify_multiple_corrupt_exposures_but_not_a_broken_backend(self):
        blob=cv2.imencode('.jpg',np.full((32,32,3),40,np.uint8))[1].tobytes()
        jpeg=ShmFrame(T,32,32,3,PIXEL_FORMAT_MJPEG,len(blob),blob)
        rows=[(n,None,replace(jpeg,data=b'broken') if n!='good' else jpeg,0) for n in ('left','right','good')]
        with self.assertRaises(ValueError) as failed:
            decode_camera_jpegs(rows,{},None)
        decoded,bad=isolate_bad_jpegs(rows,{},None,failed.exception)
        self.assertEqual(set(decoded),{id(jpeg)})
        self.assertEqual(bad,{id(r[2]) for r in rows[:2]})
        self.assertEqual(isolate_bad_jpegs(rows[:2],{},None,failed.exception)[1],bad)
        self.assertIsNone(isolate_bad_jpegs(rows,{},None,RuntimeError('CUDA OOM')))
        backend=Mock()
        backend.decode.side_effect=RuntimeError('Failed to decode jpeg stream: 3')
        self.assertIsNone(isolate_bad_jpegs(rows,{},backend,failed.exception))
        header_error=RuntimeError('Error while decoding JPEG images: Failed to get image info: 10')
        self.assertFalse(is_bad_jpeg_error(header_error, blob))
        self.assertTrue(is_bad_jpeg_error(header_error, b'broken'))
        self.assertFalse(is_bad_jpeg_error(RuntimeError('CUDA out of memory'), b'broken'))
