"""Failure diagnostics must preserve missing-camera and ROS-source handling."""
import ast
from collections import deque
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

SOURCE = Path(__file__).resolve().parents[2] / 'record_lerobot_official.py'
tree = ast.parse(SOURCE.read_text())
names = {'_capture_diagnostics', '_sdk_catchup_ready', '_defer_sdk_head', '_consume_image_sample'}
methods = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name in names]


class RecorderTimingTest(unittest.TestCase):
    def setUp(self):
        self.read = Mock(return_value=(1234,))
        self.clock = Mock(monotonic=Mock(return_value=20.))
        self.scope = {'read_shm_metadata': self.read, 'time': self.clock, 'ImageSample': object,
                      'CAMERA_SPECS': {'hand_left': SimpleNamespace(meta_path='left')}}
        exec(compile(ast.Module(body=methods, type_ignores=[]), str(SOURCE), 'exec'), self.scope)
        self.node = SimpleNamespace(args=SimpleNamespace(image_source='shm'),
            active_cameras=['hand_left'], last_shm_timestamps={'left': 1200},
            _last_shm_poll_sec=9.5, _last_shm_poll_gap_ms=400,
            _last_record_tick_ms=2., _recent_gc_pause={'duration_ms': 300., 'wall_time': 9.9})

    def diagnose(self):
        return self.scope['_capture_diagnostics'](self.node, 10.)

    def test_distinguishes_producer_progress_from_callback_stall(self):
        result = self.diagnose()
        self.assertEqual(result['last_shm_poll_age_ms'], 500.)
        self.assertEqual(result['cameras']['hand_left'], {'last_copied_ns': 1200, 'producer_ns': 1234})
        self.assertEqual(result['recent_gc_pause']['duration_ms'], 300.)

    def test_missing_metadata_does_not_mask_original_recording_error(self):
        self.read.return_value = None
        self.assertIsNone(self.diagnose()['cameras']['hand_left']['producer_ns'])
        self.read.side_effect = OSError('camera missing')
        self.assertIn('camera missing', self.diagnose()['cameras']['hand_left']['diagnostic_error'])

    def test_ros_images_do_not_read_shm(self):
        self.node.args.image_source = 'ros'
        self.assertNotIn('cameras', self.diagnose())
        self.read.assert_not_called()

    def sdk(self):
        n = self.node
        n.args = SimpleNamespace(image_source='alshm', fps=30, image_poll_fps=120,
            max_sync_delta_sec=.030, max_state_interpolation_gap_sec=.05, max_image_age_sec=.15)
        n.alshm_reader = Mock()
        n.sync_reference_camera = 'hand_left'
        n.image_buffers = {c: deque() for c in ('hand_left', 'rgbd_head_color')}
        n._camera_choices = {c: deque(maxlen=8) for c in n.image_buffers}
        n._pending_sdk_head = n._last_catchup_anchor = n.last_reference_stamp_sec = None
        n._wait_for_reference = Mock()
        n._catchup_attempts = n.current_episode_frames = 0
        return n

    @staticmethod
    def frame(stamp, read=None):
        return SimpleNamespace(stamp_sec=stamp, received_sec=stamp if read is None else read)

    def test_retry_is_nonblocking_and_deadline_never_restarts(self):
        n = self.sdk()
        head, anchor = 'rgbd_head_color', self.frame(10)
        n.image_buffers[head].append(self.frame(9.9645))
        defer = self.scope['_defer_sdk_head']
        self.assertTrue(defer(n, head, anchor, 10.06))
        self.assertAlmostEqual(n._pending_sdk_head[1], 20 + 2/120)
        self.clock.monotonic.return_value = 20.012
        self.assertTrue(defer(n, head, anchor, 10.072))
        self.clock.monotonic.return_value = 20.017
        self.assertFalse(defer(n, head, anchor, 10.077))
        n._wait_for_reference.assert_called_once()
        self.assertEqual(len(n.image_buffers[head]), 1)

    def test_passed_window_stale_reference_and_non_sdk_never_deferred(self):
        n = self.sdk()
        head, anchor = 'rgbd_head_color', self.frame(10)
        defer = self.scope['_defer_sdk_head']
        for peer in (10.0355, 10.015):
            n.image_buffers[head] = deque([self.frame(peer)])
            self.assertFalse(defer(n, head, anchor, 10.06))
        n.image_buffers[head] = deque([self.frame(9.96)])
        self.assertFalse(defer(n, head, anchor, 10.151))
        self.assertFalse(defer(n, 'hand_right', anchor, 10.06))
        n.alshm_reader = None
        self.assertFalse(defer(n, head, anchor, 10.06))
        n._wait_for_reference.assert_not_called()

    def test_catchup_requires_two_distinct_ready_anchors_and_preserves_fifo(self):
        n = self.sdk()
        q = n.image_buffers['hand_left']
        q.extend((self.frame(10), self.frame(10), self.frame(10.033)))
        ready = self.scope['_sdk_catchup_ready']
        self.assertFalse(ready(n, 10.078))
        self.assertTrue(ready(n, 10.088))
        self.assertFalse(ready(n, 10.089))
        self.assertEqual(len(q), 3)
        n.last_reference_stamp_sec = 10
        self.assertFalse(ready(n, 10.12))
        q.append(self.frame(10.065))
        self.assertTrue(ready(n, 10.12))
        self.assertEqual(n._catchup_attempts, 2)

    def test_selected_source_has_a_trace_even_when_sdk_diagnostic_fails(self):
        n = self.sdk()
        q = n.image_buffers['hand_left']
        samples = [self.frame(i) for i in (9.96, 9.99, 10.02)]
        q.extend(samples)
        self.scope['_consume_image_sample'](n, 'hand_left', samples[1])
        n.alshm_reader.diagnostics.side_effect = ValueError('unavailable')
        result = self.diagnose()
        self.assertIn('unavailable', result['sdk_diagnostic_error'])
        fifo = result['image_fifos']['hand_left']
        self.assertEqual(fifo['choices'], [dict(frame_index=0, selected_sec=9.99, earlier_consumed=1)])
        self.assertEqual(fifo['recent_stamps_sec'], [10.02])


if __name__ == '__main__':
    unittest.main()
