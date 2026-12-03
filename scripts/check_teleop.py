"""Observe Collector-compatible teleoperation inputs; never start a controller or recorder."""
import argparse
import json
import os
from pathlib import Path
import sys
import time

if __package__ in (None, '') and '__file__' in globals():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np

from collector.schema.robot_schema import BASE_GROUPS, LEFT_ARM, RIGHT_ARM, RobotSchema
from vr_collector_control import decode_controls


ARM_DIM = LEFT_ARM.size + RIGHT_ARM.size  # Gripper action comes from measurements, not a target.
FRESH_SEC = 1.0


class Stream:
    def __init__(self):
        self.seen = self.valid = 0
        self.first = self.last = None

    def accept(self, now):
        self.valid += 1
        if self.first is None:
            self.first = now
        self.last = now

    def status(self, now):
        if not self.valid:
            return 'NO VALID SAMPLES' if self.seen else 'NO SAMPLES'
        if now - self.last > FRESH_SEC:
            return 'STALE'
        if self.last - self.first < 0.05:
            return 'INSUFFICIENT SAMPLES'
        return 'OBSERVED'


class Evidence:
    def __init__(self):
        self.schema = RobotSchema(BASE_GROUPS)
        self.streams = {k: Stream() for k in ('state', 'targets', 'factory_buttons', 'v4_buttons')}
        self.ranges = {}

    def state(self, payload, now):
        self.streams['state'].seen += 1
        self.streams['targets'].seen += 1
        try:
            obj = json.loads(payload)
            state = self.schema.parse_state(obj)
            if state is None or not np.isfinite(state).all():
                return
            for name, values in (('state', state), ('targets', self.schema.parse_status_target(obj))):
                if values is None or not np.isfinite(values).all():
                    continue
                self.streams[name].accept(now)
                arms = values[:ARM_DIM]
                if name not in self.ranges:
                    self.ranges[name] = (arms.copy(), arms.copy())
                else:
                    lo, hi = self.ranges[name]
                    np.minimum(lo, arms, out=lo)
                    np.maximum(hi, arms, out=hi)
        except (ValueError, TypeError, OverflowError, RecursionError):
            return

    def buttons(self, name, payload, now):
        stream = self.streams[name]
        stream.seen += 1
        try:
            decode_controls(payload)  # Decode wire fields only. Do not instantiate the gesture/command handler.
        except (ValueError, KeyError, IndexError, TypeError, AttributeError, RecursionError):
            return
        stream.accept(now)

    def report(self, topics, now):
        lines = []
        for name, stream in self.streams.items():
            span = ''
            if name in self.ranges:
                lo, hi = self.ranges[name]
                span = f', largest arm range={float((hi.astype(float) - lo).max()):.5g} (reported units)'
            lines.append(f'  {name}: {stream.status(now)}; {stream.valid}/{stream.seen} valid{span}; {topics[name]}')
        live = {k for k, stream in self.streams.items() if stream.status(now) == 'OBSERVED'}
        lines.append('  Regular recording inputs: ' + ('OBSERVED (base state and status_target).' if
                     {'state', 'targets'} <= live else 'NOT VERIFIED.'))
        lines.append('  Factory VR button stream: ' + ('OBSERVED.' if 'factory_buttons' in live else 'NOT VERIFIED.'))
        lines.append('  Physical teleoperation, operator identity and DAgger takeover: NOT VERIFIED by passive observation.')
        return '\n'.join(lines)


def observe(robot_id, domain, seconds):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    suffix = f'{domain}_{robot_id}'
    status = f'/topic_arm_whole_body_and_gripper_current_joints_status_{suffix}'
    topics = dict(state=status, targets=status, factory_buttons=os.getenv('VR_INPUT_TOPIC') or f'/control_topic_{suffix}',
                  v4_buttons='/openarmx_teleop_vr_306_v4/vr_input')
    evidence = Evidence()
    rclpy.init(args=['--ros-args', '--disable-rosout-logs', '--disable-external-lib-logs'], domain_id=domain)
    node = None
    try:
        node = rclpy.create_node('collector_teleop_probe_' + str(os.getpid()),
                                 start_parameter_services=False, enable_rosout=False)
        # Match the recorder's reliable state input and the VR reader's best-effort buttons.
        node.create_subscription(String, status, lambda m: evidence.state(m.data, time.monotonic()), 1)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for name in ('factory_buttons', 'v4_buttons'):
            node.create_subscription(String, topics[name],
                                     lambda m, n=name: evidence.buttons(n, m.data, time.monotonic()), qos)
        deadline = time.monotonic() + seconds
        while rclpy.ok() and (remaining := deadline - time.monotonic()) > 0:
            rclpy.spin_once(node, timeout_sec=min(0.1, remaining))
        return evidence.report(topics, time.monotonic())
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--robot-id', type=int, required=True)
    p.add_argument('--domain', type=int, required=True)
    p.add_argument('--seconds', type=int, default=5)
    args = p.parse_args()
    if not (1 <= args.robot_id <= 999999999 and 0 <= args.domain <= 232 and 1 <= args.seconds <= 30):
        p.error('Invalid robot ID, ROS domain, or duration (1-30 seconds).')
    print(f'Teleop input check: robot {args.robot_id}, ROS domain {args.domain}, {args.seconds}s. '
          'Leave the robot stationary; no operator input is required.', flush=True)
    print(observe(args.robot_id, args.domain, args.seconds))
