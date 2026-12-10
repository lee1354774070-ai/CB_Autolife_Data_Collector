"""Native pose-reset contract exercised with fake telemetry and a fake publisher."""
import fcntl
import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock

from collector.teleoperation.factory_reset import FactoryPoseReset, GROUPS, PoseWatch, load_reference


HASH = 'a' * 64
GOAL = {name: [1.] * size for name, size in GROUPS.items()}


def status(at, position=0., mode=1):
    return dict(timestamp=at, state=mode, robot_model_sha256=HASH, joint_coordinate_space='sdk_api',
                self_collide=0, sync_approaching=False, joints_pos={k: [position] * n for k, n in GROUPS.items()},
                protection=dict(protected=False, state='NORMAL', heartbeat_lost_mask=0, heartbeat_expected_mask=31, heartbeat_ready_mask=31),
                motor_enable_state=dict(enabled=True, requested_enabled=True, pending=False, error=''))


class FactoryResetTests(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.path = Path(d.name)
        self.pose = self.path / 'reference.json'
        self.reference = dict(robot_suffix='0_367', robot_model_sha256=HASH,
                              joint_coordinate_space='sdk_api', joints_pos=GOAL)
        self.pose.write_text(json.dumps(self.reference))
        r = self.r = FactoryPoseReset.__new__(FactoryPoseReset)
        r.watch = PoseWatch(*load_reference(self.pose, '0_367'))
        r.motion_lock = self.path / 'motion'
        r.released = lambda: True
        r._owners_match = lambda: True
        r.handle = None
        r.monitoring = r.after_send = r.lost = False
        r.cancel = threading.Event()
        r.condition = threading.Condition()
        r.publisher, r.message = Mock(), object()

    def test_rejects_wrong_robot_hash_shape_units_and_nonfinite_reference(self):
        for change in ({'robot_suffix': '0_345'}, {'robot_model_sha256': ''}, {'joint_coordinate_space': 'rad'},
                       {'joints_pos': dict(GOAL, neck=[float('nan')] * 3)}):
            self.pose.write_text(json.dumps(dict(self.reference, **change)))
            with self.assertRaises(ValueError):
                load_reference(self.pose, '0_367')

    def test_bad_status_invalidates_previously_good_samples(self):
        w = self.r.watch
        for key, bad in [('state', 9), ('joints_pos', {}), ('self_collide', 1), ('protection', {}),
                         ('motor_enable_state', {}), ('timestamp', -10), ('robot_model_sha256', 'b' * 64),
                         ('sync_approaching', True)]:
            for i in range(13):
                now = i/20
                w.feed(json.dumps(status(now, mode=0)), now, now)
            self.assertTrue(w.settled(.6, at_goal=True))
            w.feed(json.dumps(dict(status(.65), **{key: bad})), .65, .65)
            self.assertFalse(w.settled(.65, at_goal=True))
            self.assertTrue(w.error)

    def run_with_feedback(self, *, missing=False, not_owner=False, base_speed=0.):
        result, errors = [], []
        r = self.r
        if not_owner:
            r._owners_match = lambda: False
        def worker():
            try:
                result.append(r())
            except Exception as exc:
                errors.append(exc)
        t = threading.Thread(target=worker)
        t.start()
        deadline = time.monotonic()+3.
        while t.is_alive() and time.monotonic()<deadline:
            sent = r.publisher.publish.called
            packet = status(time.time(), 1. if sent else 12., 0 if sent else 1)
            if missing and sent:
                packet['motor_enable_state']['enabled'] = False
            stamp = time.time_ns()
            fields = SimpleNamespace(sec=stamp//1_000_000_000, nanosec=stamp%1_000_000_000)
            vel = SimpleNamespace(linear=SimpleNamespace(x=base_speed, y=0.), angular=SimpleNamespace(z=0.))
            r._odometry(SimpleNamespace(header=SimpleNamespace(stamp=fields), twist=SimpleNamespace(twist=vel)))
            r._receive(Mock(data=json.dumps(packet)))
            time.sleep(.025)
        r.cancel.set()
        t.join(1)
        self.assertFalse(t.is_alive())
        return result, errors

    def test_single_request_waits_for_stationary_measured_goal_in_async(self):
        result, errors = self.run_with_feedback()
        self.assertEqual(errors, [])
        self.assertEqual(result, [{'success': True}])
        self.r.publisher.publish.assert_called_once_with(self.r.message)
        self.assertIsNone(self.r.handle)

    def test_moving_base_blocks_reset_without_publication(self):
        result, errors = self.run_with_feedback(base_speed=.2)
        self.assertEqual(errors, [])
        self.assertTrue(result[0]['not_sent'])
        self.r.publisher.publish.assert_not_called()

    def test_uncertain_result_latches_motion_lock_and_never_retries(self):
        result, errors = self.run_with_feedback(missing=True)
        self.assertFalse(result)
        self.assertIn('unverified', str(errors[0]))
        self.addCleanup(self.r.handle.close)
        with self.assertRaisesRegex(RuntimeError, 'unresolved'):
            self.r()
        self.r.publisher.publish.assert_called_once()
        with self.r.motion_lock.open('a+') as h, self.assertRaises(BlockingIOError):
            fcntl.flock(h, fcntl.LOCK_EX | fcntl.LOCK_NB)

    def test_busy_recorder_bad_owner_and_grip_loss_never_send(self):
        with self.r.motion_lock.open('a+') as h:
            fcntl.flock(h, fcntl.LOCK_EX)
            self.assertTrue(self.r()['not_sent'])
        self.r.released = lambda: False
        self.assertTrue(self.r()['not_sent'])
        self.r.released = lambda: True
        result, errors = self.run_with_feedback(not_owner=True)
        self.assertEqual(errors, [])
        self.assertTrue(result[0]['not_sent'])
        self.r.publisher.publish.assert_not_called()
        self.assertIsNone(self.r.handle)
