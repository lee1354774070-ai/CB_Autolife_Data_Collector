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

# A workstation can stream this check to an older installed checkout. Keep its
# JSON observation available even when that checkout predates the CS3 reader.
try:
    from collector.teleoperation.factory_v3 import FactoryGestures, SnapshotStream
except ModuleNotFoundError as exc:
    if exc.name != 'collector.teleoperation.factory_v3':
        raise
    SnapshotStream = None


ARM_DIM = LEFT_ARM.size + RIGHT_ARM.size  # Gripper action comes from measurements, not a target.
FRESH_SEC = 1.0


class Stream:
    def __init__(self):
        self.seen = self.valid = 0
        self.first = self.last = None
        self.last_rejection = ''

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
        self.v3 = SnapshotStream() if SnapshotStream is not None else None
        self.tracked_hands = [0, 0]
        if self.v3 is not None:
            self.streams['factory_v3_buttons'] = Stream()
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

    def buttons(self, name, payload, now, *, now_us=None):
        stream = self.streams[name]
        stream.seen += 1
        try:
            if name == 'factory_v3_buttons':
                sample = self.v3.read(payload, now, now_us=now_us, require_both=False)
                if sample is None:
                    return
                frame, _ = sample
                tracked = frame.tracked
                for i, active in enumerate(tracked):
                    self.tracked_hands[i] += int(active)
                if not frame.buttons_live:
                    stream.last_rejection = 'ASYNC pose-only heartbeat; no face buttons forwarded'
                    return
                if not all(tracked):
                    stream.last_rejection = 'Both controllers must be tracked for episode commands'
                    return
            else:
                decode_controls(payload)
        except (ValueError, KeyError, IndexError, TypeError, AttributeError, RecursionError) as exc:
            stream.last_rejection = str(exc)
            return
        stream.accept(now)

    def report(self, topics, now):
        lines = []
        for name, stream in self.streams.items():
            if name not in topics:
                continue
            span = ''
            if name in self.ranges:
                lo, hi = self.ranges[name]
                span = f', largest arm range={float((hi.astype(float) - lo).max()):.5g} (reported units)'
            reason = f'; last rejection: {stream.last_rejection}' if stream.last_rejection and not stream.valid else ''
            lines.append(f'  {name}: {stream.status(now)}; {stream.valid}/{stream.seen} valid{span}; {topics[name]}{reason}')
        live = {k for k, stream in self.streams.items() if stream.status(now) == 'OBSERVED'}
        lines.append('  Regular recording inputs: ' + ('OBSERVED (base state and status_target).' if
                     {'state', 'targets'} <= live else 'NOT VERIFIED.'))
        lines.append('  Factory VR button stream: ' + ('OBSERVED.' if {'factory_buttons', 'factory_v3_buttons'} & live else 'NOT VERIFIED.'))
        if 'factory_v3_buttons' in topics and self.streams['factory_v3_buttons'].seen:
            lines.append(f'  V3 tracked samples: left={self.tracked_hands[0]}, right={self.tracked_hands[1]}. '
                         'Tracking alone does not verify physical right A/B presses.')
        lines.append('  Physical teleoperation, operator identity and DAgger takeover: NOT VERIFIED by passive observation.')
        return '\n'.join(lines)


def button_preview():
    from vr_collector_control import ButtonGestures, ButtonInputs
    legacy, factory = ButtonGestures(), FactoryGestures()
    state = 'idle'

    def emit(command):
        nonlocal state
        if command:
            print(f'[observe only] Gesture: {command}; nothing sent.', flush=True)
            if command in ('start', 'save', 'discard'):
                state = 'recording' if command == 'start' else 'paused'

    def invalidate():
        legacy.reset()
        factory.reset()

    return ButtonInputs(lambda grips, faces, now: emit(legacy.update(all(grips), faces, now)),
                        invalidate, lambda s: print(f'[observe only] Source: {s}', flush=True),
                        accept_v3=lambda frame, now: emit(factory.update(frame, state)),
                        trace=lambda text: print('[observe only] ' + text, flush=True))


def observe(robot_id, domain, seconds, *, show_buttons=False):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import ByteMultiArray, String

    suffix = f'{domain}_{robot_id}'
    status = f'/topic_arm_whole_body_and_gripper_current_joints_status_{suffix}'
    evidence = Evidence()
    explicit = os.getenv('VR_INPUT_TOPIC')
    auto = not explicit or explicit == 'auto'
    topics = dict(state=status, targets=status, v4_buttons='/openarmx_teleop_vr_306_v4/vr_input')
    if auto or not explicit.rsplit('/', 1)[-1].startswith('control_v3_snapshot_'):
        topics['factory_buttons'] = f'/control_topic_{suffix}' if auto else explicit
    if evidence.v3 is not None and (auto or 'factory_buttons' not in topics):
        topics['factory_v3_buttons'] = f'/control_v3_snapshot_{suffix}' if auto else explicit
    preview = button_preview() if show_buttons else None
    rclpy.init(args=['--ros-args', '--disable-rosout-logs', '--disable-external-lib-logs'], domain_id=domain)
    node = None
    try:
        node = rclpy.create_node('collector_teleop_probe_' + str(os.getpid()),
                                 start_parameter_services=False, enable_rosout=False)
        # Match the recorder's reliable state input and the VR reader's best-effort buttons.
        node.create_subscription(String, status, lambda m: evidence.state(m.data, time.monotonic()), 1)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        def receive(name, payload):
            now = time.monotonic()
            evidence.buttons(name, payload, now)
            if preview is not None and name != 'v4_buttons':
                preview.feed('v3' if name == 'factory_v3_buttons' else 'json', payload, now)

        for name in ('factory_buttons', 'factory_v3_buttons', 'v4_buttons'):
            if name in topics:
                node.create_subscription(ByteMultiArray if name == 'factory_v3_buttons' else String,
                                         topics[name], lambda m, k=name: receive(k, m.data), qos)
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
    p.add_argument('--show-buttons', action='store_true',
                   help='Preview factory gestures in a simulated session; no command, motion or recording.')
    args = p.parse_args()
    maximum = 300 if args.show_buttons else 30
    if not (1 <= args.robot_id <= 999999999 and 0 <= args.domain <= 232 and 1 <= args.seconds <= maximum):
        p.error(f'Invalid robot ID, ROS domain, or duration (1-{maximum} seconds).')
    if args.show_buttons and SnapshotStream is None:
        p.error('Install the Collector release with V3 button support before previewing gestures.')
    print(f'Teleop input check: robot {args.robot_id}, ROS domain {args.domain}, {args.seconds}s. '
          'Leave the robot stationary; no operator input is required.', flush=True)
    print(observe(args.robot_id, args.domain, args.seconds, show_buttons=args.show_buttons))
