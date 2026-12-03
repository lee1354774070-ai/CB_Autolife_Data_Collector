from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import json
import unittest
from unittest.mock import Mock

import cv2
import numpy as np

from collector.sensors.jpeg_decoding import decode_camera_jpegs, isolate_bad_jpeg
from collector.sensors.jpeg_frame_fill import JpegFrameFill, write_fill_manifest
from collector.sensors.shm_camera import PIXEL_FORMAT_MJPEG, ShmFrame


class FillTest(unittest.TestCase):
    def setUp(self):
        self.t = 1_795_000_000_000_000_000
        def sample(offset, fault=None):
            ns = self.t + offset
            return NS(source_ns=ns, stamp_sec=ns/1e9, received_sec=ns/1e9, bad_jpeg_id=fault,
                      image_hwc=None if fault else object(), native_size=(640,480))
        self.source, self.anchor, self.bad = sample(-33_000_000), sample(0), sample(1_000_000, 71)
        self.fill = JpegFrameFill()
        self.fill.previous['right'] = (12, self.source)
        self.fill.fault_id = 71
        blob = cv2.imencode('.jpg', np.full((32,32,3), 40, np.uint8))[1].tobytes()
        self.jpeg = ShmFrame(self.t,32,32,3,PIXEL_FORMAT_MJPEG,len(blob),blob)

    def resolve(self):
        return self.fill.resolve('right','left',self.anchor,self.bad,13,self.anchor.stamp_sec-1,
                                 self.anchor.stamp_sec+.05,.15)

    def test_signed_delta_and_transactional_manifest(self):
        actual, record = self.resolve()
        self.assertIs(actual, self.source)
        self.assertEqual((record['source_minus_anchor_ms'],record['bad_minus_anchor_ms']),(-33.,1.))
        with TemporaryDirectory() as d:
            write_fill_manifest(d,7,14,None)
            self.assertFalse(list(Path(d).iterdir()))
            write_fill_manifest(d,7,14,record)
            path = Path(d)/'annotations/jpeg_repairs/episode_000007.json'
            self.assertEqual(json.loads(path.read_text())['repairs'],[record])
            with self.assertRaises(FileExistsError):
                write_fill_manifest(d,7,14,record)

    def test_no_future_stale_cross_boundary_or_untrusted_source(self):
        for delta in (-40_000_001, 1):
            self.source.source_ns = self.t + delta
            with self.assertRaises(ValueError):
                self.resolve()
        self.source.source_ns = self.t-40_000_000
        self.assertEqual(self.resolve()[1]['source_minus_anchor_ms'], -40.)
        for field, wrong in [('source_ns',None),('received_sec',self.anchor.stamp_sec-1),
                             ('stamp_sec',self.anchor.stamp_sec-2),('native_size',(320,240)),('bad_jpeg_id',72)]:
            with self.subTest(field=field):
                old = getattr(self.source,field); setattr(self.source,field,wrong)
                with self.assertRaises(ValueError): self.resolve()
                setattr(self.source,field,old)
        self.fill.record = self.resolve()[1]
        with self.assertRaises(ValueError): self.resolve()
        self.fill.reset()
        with self.assertRaises(ValueError): self.resolve()

    def test_isolates_one_peer_without_losing_good_batch_members(self):
        rows = [('left',None,self.jpeg,0),('right',None,replace(self.jpeg,data=b'broken'),0)]
        with self.assertRaises(ValueError) as failure:
            decode_camera_jpegs(rows,{},None)
        isolate = lambda batch, decoder=None: isolate_bad_jpeg(batch,{},decoder,failure.exception,
                                                               lambda name, f: name=='right')
        decoded,bad = isolate(rows)
        self.assertIs(bad,rows[1][2]); self.assertEqual(list(decoded),[id(self.jpeg)])
        self.assertIs(isolate(rows[1:])[1],bad)
        self.assertIsNone(isolate([('left',None,bad,0)]))
        self.assertIsNone(isolate(rows[1:]*2))
        self.assertIsNone(isolate(rows[:1]))
        self.assertIsNone(isolate_bad_jpeg(rows,{},None,RuntimeError('CUDA OOM'),lambda *a: True))
        backend = Mock()
        backend.decode.side_effect = RuntimeError('Error while decoding JPEG images: Failed to decode jpeg stream: 3')
        self.assertIsNone(isolate(rows[1:],backend))  # Good control packet failed too.
