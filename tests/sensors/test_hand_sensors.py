import unittest
from collections import deque
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from collector.sensors.hand_sensors import HandSensorCapture, decode_packet, open_sensor, tactile_points


class NumericFrame:
    def __init__(self, **fields):
        self.values = fields
        self.fields = {
            (0, key): SimpleNamespace(validity=b'\x01' * len(array))
            for key, array in fields.items()
        }

    def numpy(self, sensor_id, name):
        return self.values[name]


class HandSensorsTest(unittest.TestCase):
    @patch('collector.sensors.hand_sensors.time.sleep')
    def test_only_transient_busy_is_retried_at_startup(self, sleep):
        class Busy(RuntimeError):
            pass
        reader = Mock()
        reader.open.side_effect = [Busy(), 'handle']
        self.assertEqual(open_sensor(reader, 'sensor', Busy), 'handle')
        sleep.assert_called_once_with(.005)
        reader.reset_mock()
        reader.open.side_effect = Busy()
        with self.assertRaises(Busy):
            open_sensor(reader, 'sensor', Busy)
        self.assertEqual(reader.open.call_count, 4)
        reader.reset_mock()
        reader.open.side_effect = FileNotFoundError()
        with self.assertRaises(FileNotFoundError):
            open_sensor(reader, 'sensor', Busy)
        reader.open.assert_called_once()

    def test_busy_poll_keeps_original_timestamp_but_hard_error_clears_history(self):
        class Busy(RuntimeError):
            pass
        key = 'observation.force.right'
        t = 1_795_000_000.
        packet = NumericFrame(force=np.zeros((1,3)), torque=np.zeros((1,3)),
                              host_receipt_epoch_s=np.array([t]))
        reader = Mock()
        reader.read.side_effect = [SimpleNamespace(frame=packet, status='ok'), Busy(), OSError('lost')]
        capture = HandSensorCapture.__new__(HandSensorCapture)
        capture.streams = {key: ('force', 'right', reader)}
        capture.samples, capture.errors = {key: deque(maxlen=2)}, {}
        capture.lost, capture.shm_error, capture.would_block, capture.lock = (), RuntimeError, Busy, Lock()
        capture.poll()
        capture.poll()
        self.assertEqual([s.stamp_sec for s in capture.samples[key]], [t])
        with self.assertRaisesRegex(ValueError, 'no fresh sample'):
            capture.match(t, t + .2, .03, .15)
        capture.poll()
        self.assertFalse(capture.samples[key])
        self.assertEqual(capture.errors[key], 'lost')

    def test_wrench_order_and_stale_frame_rejection(self):
        stamp = 1_795_000_000.0
        packet = NumericFrame(
            force=np.array([[1, 2, 3]]), torque=np.array([[4, 5, 6]]),
            host_receipt_epoch_s=np.array([stamp]),
        )
        sample = decode_packet(packet, "force", "left")
        stream = "observation.force.left"
        capture = HandSensorCapture.__new__(HandSensorCapture)
        capture.samples = {stream: deque((sample,))}
        capture.errors = {}
        capture.lock = Lock()
        frame, offsets = capture.match(stamp + 0.01, stamp + 0.03, 0.03, 0.15)
        np.testing.assert_array_equal(frame[stream], [1, 2, 3, 4, 5, 6])
        self.assertAlmostEqual(offsets[stream], -10.0, places=2)
        packet.values['host_receipt_epoch_s'][0] = stamp + 5
        self.assertEqual(sample.stamps[0], stamp)
        self.assertTrue(capture.problems(stamp + 1, 0.15))
        with self.assertRaisesRegex(ValueError, "no fresh sample"):
            capture.match(stamp + 1, stamp + 1.05, 0.03, 0.15)
        packet.fields[(0, "torque")].validity = b"\0"
        with self.assertRaisesRegex(ValueError, "invalid torque"):
            decode_packet(packet, "force", "left")

    def test_latest_poll_keeps_only_distinct_publications(self):
        t = 1_795_000_000.0
        packet = NumericFrame(force=np.zeros((1,3)), torque=np.zeros((1,3)),
                              host_receipt_epoch_s=np.array([t]))
        result = SimpleNamespace(frame=packet, status="ok")
        capture = HandSensorCapture.__new__(HandSensorCapture)
        key = 'observation.force.right'
        capture.streams = {key: ('force', 'right', SimpleNamespace(read=lambda **kw: result))}
        capture.samples = {key: deque(maxlen=2)}
        capture.errors, capture.lost, capture.shm_error, capture.lock = {}, (), RuntimeError, Lock()
        capture.poll()
        packet.values['host_receipt_epoch_s'][0] += .01
        for _ in range(5):
            capture.poll()
        self.assertEqual([s.stamp_sec for s in capture.samples[key]], [t, t + .01])
        self.assertIn(key, capture.problems(t + 2, .15)[0])
        self.assertIn('1.990 s old', capture.problems(t + 2, .15)[0])

    def test_tactile_sorts_and_preserves_all_points_and_status(self):
        stamp = 1_795_000_000.0
        pairs = list(reversed(tactile_points("right")))
        samples = np.arange(8)[::-1]
        packet = NumericFrame(
            logical_sensor_id=np.array([pair[0] for pair in pairs]),
            point_index=np.array([pair[1] for pair in pairs]),
            contact_force_xyz=samples[:, None] + np.array([[0, 10, 20]]),
            normal_force=samples + 30,
            tangential_force=samples + 40,
            tangential_direction=samples + 50,
            status=samples + 1,
            host_receipt_epoch_s=stamp + samples / 1000,
        )
        sample = decode_packet(packet, "tactile", "right")
        capture = HandSensorCapture.__new__(HandSensorCapture)
        capture.lock = Lock()
        capture.samples = {"observation.tactile.right": deque([sample])}
        self.assertIsNone(capture.latest_touch("left"))
        touch = capture.latest_touch("right")
        np.testing.assert_array_equal(touch.normal_n, np.arange(8) + 30)
        np.testing.assert_array_equal(touch.status, sample.status)
        np.testing.assert_array_equal(touch.stamp_s, sample.stamps)
        result = sample.values.reshape(8, 6)
        np.testing.assert_array_equal(result, np.arange(8)[:, None] + np.arange(6)[None, :] * 10)
        np.testing.assert_array_equal(sample.status, np.arange(1, 9))
        self.assertEqual(sample.stamps[0], stamp)
        self.assertGreater(sample.stamps[-1], stamp)
        key = "observation.tactile.right"
        capture.samples[key].clear()
        capture.events = Mock()
        result = SimpleNamespace(status="ok", frame=packet)
        capture.streams = {key: ("tactile", "right", SimpleNamespace(read=lambda **kw: result))}
        capture.errors, capture.lost, capture.shm_error = {}, (), RuntimeError
        capture.poll()
        capture.poll()
        capture.events.observe.assert_called_once()
        side, measured = capture.events.observe.call_args.args
        self.assertEqual(side, "right")
        np.testing.assert_array_equal(measured.stamp_s, sample.stamps)
        with self.assertRaisesRegex(ValueError, "Agile left"):
            decode_packet(packet, "tactile", "left")
