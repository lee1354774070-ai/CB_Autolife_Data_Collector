"""Deployment input detection: no robot, motion commands, recorder or hand gestures."""
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import unittest

from scripts import check_teleop as probe


def status(v=0, grip=0):
    packet = {}
    for hand in ('left', 'right'):
        packet[f'{hand}_arm_joint_state'] = {'position': [v] * 7}
        packet[f'{hand}_arm_target_joint_state'] = [v] * 7
        packet[f'{hand}_gripper_state'] = {'position': [grip]}
    return packet


NEUTRAL = json.dumps({k: {'b': [{'p': False}] * 6} for k in ('l', 'r')})


class EvidenceTests(unittest.TestCase):
    def test_silence_malformed_one_sample_staleness_and_missing_targets(self):
        e = probe.Evidence()
        s = e.streams
        self.assertEqual(s['state'].status(0), 'NO SAMPLES')
        for payload in ('{}', 'not json', json.dumps(status(float('nan')))):
            e.state(payload, 0)
        self.assertEqual(s['state'].status(0), 'NO VALID SAMPLES')
        sample = status()
        del sample['left_arm_target_joint_state']
        e.state(json.dumps(sample), 0.1)
        self.assertEqual(s['state'].status(0.1), 'INSUFFICIENT SAMPLES')
        e.state(json.dumps(sample), 0.3)
        self.assertEqual(s['state'].status(0.3), 'OBSERVED')
        self.assertEqual(s['targets'].status(0.3), 'NO VALID SAMPLES')
        self.assertEqual(s['state'].status(3), 'STALE')

    def test_gripper_measurements_and_neutral_buttons_are_not_proof_of_human_control(self):
        e = probe.Evidence()
        for t in (0, .2):
            e.state(json.dumps(status(grip=t)), t)
            e.buttons('factory_buttons', NEUTRAL, t)
            e.buttons('v4_buttons', '{"leftController":null}', t)
        out = e.report(dict.fromkeys(e.streams, '/fixture'), .3)
        self.assertEqual(out.count('largest arm range=0 '), 2)
        self.assertIn('factory_buttons: OBSERVED', out)
        self.assertIn('v4_buttons: NO VALID SAMPLES', out)
        self.assertIn('Physical teleoperation, operator identity and DAgger takeover: NOT VERIFIED', out)

    @unittest.skipUnless(os.environ.get('COLLECTOR_TEST_TELEOP_ROS') == '1', 'opt-in loopback DDS domain 218')
    def test_live_ros_discovery_silent_then_neutral_fixture_inputs(self):
        import rclpy
        from rclpy.context import Context
        from std_msgs.msg import String
        self.assertEqual(os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE'), 'LOCALHOST')
        env = dict(os.environ, ROS_DOMAIN_ID='218', ROS_LOCALHOST_ONLY='1')
        cli = [sys.executable, '-B', str(Path(probe.__file__)), '--robot-id', '989991', '--domain', '218']
        silent = subprocess.run(cli + ['--seconds', '1'], env=env, capture_output=True, text=True, timeout=10, check=True)
        self.assertIn('state: NO SAMPLES', silent.stdout)
        ctx = Context()
        rclpy.init(context=ctx, domain_id=218)
        self.addCleanup(ctx.try_shutdown)
        node = rclpy.create_node('collector_test_neutral_fixture', context=ctx)
        try:
            a = node.create_publisher(String, '/topic_arm_whole_body_and_gripper_current_joints_status_218_989991', 1)
            b = node.create_publisher(String, '/control_topic_218_989991', 1)
            with subprocess.Popen(cli + ['--seconds', '3'], env=env, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, text=True) as child:
                end = time.monotonic() + 12
                while child.poll() is None and time.monotonic() < end:
                    a.publish(String(data=json.dumps(status())))
                    b.publish(String(data=NEUTRAL))
                    time.sleep(.04)
                if child.poll() is None:
                    child.kill()
                    self.fail('Bounded teleop check did not return')
                out = child.communicate()[0]
            self.assertEqual(child.returncode, 0, out)
            for stream in ('state', 'targets', 'factory_buttons'):
                self.assertIn(stream + ': OBSERVED', out)
            self.assertIn('v4_buttons: NO SAMPLES', out)
        finally:
            node.destroy_node()
