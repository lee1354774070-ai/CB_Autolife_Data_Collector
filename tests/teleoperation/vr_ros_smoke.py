#!/usr/bin/env python3
"""Opt-in ROS transport smoke test with a fake recorder and private topic names.

Run with a ROS-enabled Python. No camera is opened, no joint/action command is
published, no existing dataset is touched, and TTS goes to a test-only topic.
This validates ROS -> gestures -> FIFO -> receipt -> TTS, not physical buttons
or LeRobot persistence. It is deliberately outside automatic unittest discovery.
"""

import json
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from std_msgs.msg import ByteMultiArray, String
from std_srvs.srv import SetBool, Trigger


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--subtasks', action='store_true', help='Test short-B marks, final autosave and long-B early save.')
    parser.add_argument('--subtask-b-rearm-sec', type=float, default=2.0, help='Subtask B anti-repeat interval used by the helper.')
    protocol = parser.add_mutually_exclusive_group()
    protocol.add_argument('--v4-input', action='store_true', help='Use actual V4 numeric face-button packets.')
    protocol.add_argument('--v3-input', action='store_true', help='Test factory V3 single-hold gestures on loopback.')
    args = parser.parse_args()
    if args.v3_input:
        if os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or os.getenv('ROS_DOMAIN_ID') != '218':
            parser.error('CS3 fixture requires loopback-only ROS domain 218')
        sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
        from test_factory_v3 import wire
    rclpy.init()
    node = rclpy.create_node('collector_vr_transport_test')
    prefix = f'/collector_test_{os.getpid()}'
    input_topic = '/control_v3_snapshot_218_989991' if args.v3_input else prefix + '/input'
    publisher = node.create_publisher(ByteMultiArray if args.v3_input else String, input_topic, 10)
    speech = []
    node.create_subscription(String, prefix + '/tts', lambda msg: speech.append(json.loads(msg.data)), 10)
    received = []
    feedback = []
    reset_calls = []
    reset_started = None
    controller_enabled = False
    controller_pub = node.create_publisher(String, prefix + '/controller/status', 10)
    node.create_subscription(String, prefix + '/feedback',
                             lambda msg: feedback.append(json.loads(msg.data)['event']), 10)

    def enable(request, response):
        nonlocal controller_enabled, reset_started
        reset_calls.append(('enable', request.data))
        controller_enabled = request.data
        if not request.data:
            reset_started = None
        response.success = True
        return response

    def reset(request, response):
        nonlocal reset_started, controller_enabled
        reset_calls.append(('reset', None))
        controller_enabled = True
        reset_started = time.monotonic()
        response.success = True
        return response

    node.create_service(SetBool, prefix + '/controller/set_hardware_enabled', enable)
    node.create_service(Trigger, prefix + '/controller/full_body_reset', reset)
    helper = None
    fd = None
    try:
        with tempfile.TemporaryDirectory(prefix='collector_vr_smoke_') as directory:
            root = Path(directory)
            (root / '.official_recording_pids').write_text(f'recorder {os.getpid()} fake\n')
            fifo = root / '.official_recording_control'
            os.mkfifo(fifo)
            fd = os.open(fifo, os.O_RDWR | os.O_NONBLOCK)
            script = Path(__file__).resolve().parents[2] / 'vr_collector_control.py'
            topic_args = ['--robot-suffix', '218_989991'] if args.v3_input else ['--topic', input_topic]
            helper = subprocess.Popen([sys.executable, '-u', str(script), '--base-dir', str(root),
                                       *topic_args, '--tts-topic', prefix + '/tts',
                                       '--start-delay', '0.2', '--command-timeout', '5',
                                       '--motion-lock-file', str(root / 'motion.lock'),
                                       '--reset-prefix', prefix + '/controller', '--feedback-topic', prefix + '/feedback']
                                      + (['--subtask-mode', '--a-long-press-sec', '1',
                                          '--subtask-b-rearm-sec', str(args.subtask_b_rearm_sec)] if args.subtasks else []),
                                      env=dict(os.environ, HOME=str(root)))
            confirmed = sequence = 0

            def packet(faces=(), grips=True):
                nonlocal sequence
                if args.v3_input:
                    sequence += 1
                    word = {'l': 2 if grips else 0, 'r': 2 if grips else 0}
                    for hand, index in faces:
                        if hand == 'r':
                            word[hand] |= {4: 0x0008, 5: 0x0010}[index]
                    raw = wire(sequence, stamp=time.time_ns()//1000, pressed=(word['l'], word['r']),
                               grips=(float(grips),)*2, count=15)
                    return ByteMultiArray(data=[bytes((v,)) for v in raw])
                if args.v4_input:
                    data = {'leftController': {'gripActive': grips, 'xButton': 0, 'yButton': 0},
                            'rightController': {'gripActive': grips, 'aButton': 0, 'bButton': 0}}
                    for hand, index in faces:
                        name = 'leftController' if hand == 'l' else 'rightController'
                        field = ('xButton', 'yButton') if hand == 'l' else ('aButton', 'bButton')
                        data[name][field[index - 4]] = 1
                    return String(data=json.dumps(data))
                data = {h: {'b': [{'p': False} for _ in range(6)]} for h in ('l', 'r')}
                for hand in data:
                    data[hand]['b'][1]['p'] = grips
                for hand, index in faces:
                    data[hand]['b'][index]['p'] = True
                return String(data=json.dumps(data))

            def pump(seconds, faces=(), grips=True):
                nonlocal confirmed
                deadline = time.monotonic() + seconds
                while time.monotonic() < deadline:
                    if helper.poll() is not None:
                        raise RuntimeError(f'VR helper exited unexpectedly: {helper.returncode}')
                    publisher.publish(packet(faces, grips))
                    pending = reset_started is not None and time.monotonic() - reset_started < .3
                    controller_pub.publish(String(data=json.dumps({
                        'hardware_enabled': controller_enabled,
                        'hardware_enable_pending': pending,
                        'hardware_ready': controller_enabled and not pending,
                        'state': 'ARMED' if controller_enabled else 'DISARMED'})))
                    rclpy.spin_once(node, timeout_sec=.02)
                    try:
                        data = os.read(fd, 4096).decode()
                    except BlockingIOError:
                        data = ''
                    for line in data.splitlines():
                        parts = line.split()
                        command = parts[0]
                        received.append(command)
                        if command == 'quit':
                            continue
                        event = command
                        if command == 'start':
                            confirmed = 0
                        elif command == 'mark_subtask':
                            confirmed += 1
                            if confirmed == 3:
                                event = 'save'
                        status = dict(event=event, success=True, request_id=parts[1],
                                      wall_time=time.time(), frames=60, episode_index=0,
                                      total_saved_episodes=int(event == 'save'), session_saved_episodes=int(event == 'save'),
                                      subtasks=dict(enabled=args.subtasks, confirmed=confirmed, total=3,
                                                    complete=confirmed == 3, next_subtask='next' if confirmed < 3 else None))
                        temporary = root / 'status.tmp'
                        temporary.write_text(json.dumps(status))
                        temporary.replace(root / '.official_recording_status.json')
                    time.sleep(.02)

            def tap(hand, index):
                pump(.15)
                pump(.15, [(hand, index)])
                pump(.55)

            deadline = time.monotonic() + 10
            while node.count_subscribers(input_topic) == 0 and time.monotonic() < deadline:
                pump(.1)
            assert node.count_subscribers(input_topic), 'VR input subscription not discovered'
            pump(1)
            assert received == [], 'Neutral input sent a recorder command'
            tap('r', 4)  # start
            if args.subtasks:
                tap('r', 5)
                tap('r', 5)  # retry after ACK must not skip a stage
                assert received == ['start', 'mark_subtask'], received
                pump(args.subtask_b_rearm_sec + .2)  # live neutral packets rearm B; no Grip release needed
                tap('r', 5)
                pump(args.subtask_b_rearm_sec + .2)
                tap('r', 5)  # final mark -> save receipt
                tap('r', 4)  # start again, without waiting for the B guard
                pump(args.subtask_b_rearm_sec + .2)
                pump(1.2, [('r', 5)])
                pump(.6)  # long-B early save
            else:
                tap('r', 5)  # save
            tap('r', 4)  # start
            if args.v3_input:
                pump(2.2, [('r', 4)])
                assert received[-1] == 'start'  # No action before the genuine release.
                pump(.6)
            else:
                tap('l', 5)  # legacy discard
            expected = (['start', 'mark_subtask', 'mark_subtask', 'mark_subtask', 'start', 'save', 'start', 'discard']
                        if args.subtasks else ['start', 'save', 'start', 'discard'])
            assert received == expected, received
            assert not reset_calls, 'B/Y unexpectedly requested motion'
            if args.v3_input:
                pump(.3, grips=False)
                pump(2.2, [('r', 5)], grips=False)
                pump(.5, grips=False)  # No site reference: never invoke a V4 reset.
            else:
                tap('l', 4)
            assert received == expected, received
            assert not reset_calls, 'reset requested before Grip release'
            pump(1.5, grips=False)
            if args.v3_input:
                assert not reset_calls and 'resetting' not in feedback and 'error' in feedback
            else:
                assert reset_calls == [('enable', False), ('reset', None), ('enable', False)], reset_calls
                assert 'resetting' in feedback and 'reset' in feedback, feedback
            assert all(name in feedback for name in ('start', 'saving', 'save', 'discard')), feedback
            if args.subtasks:
                assert 'mark' in feedback, feedback
            spoken = [item.get('text', '') for item in speech]
            assert any(('已保存' if args.subtasks else '保存成功') in item for item in spoken), spoken
            if args.subtasks:
                assert spoken.count('下一步') == 2, spoken
                assert '已保存，标注未完成' in spoken, spoken
            assert any('已丢弃' in item for item in spoken), spoken
            assert ('复位完成' in spoken) != args.v3_input, spoken
            print('ROS_VR_SMOKE_PASS: gestures and receipts; '
                  f'feedback={feedback}; hardware_calls=0', flush=True)
    finally:
        if helper is not None and helper.poll() is None:
            helper.send_signal(signal.SIGINT)
            try:
                helper.wait(timeout=5)
            except subprocess.TimeoutExpired:
                helper.kill()
                helper.wait()
                raise RuntimeError('VR helper did not exit promptly')
        if fd is not None:
            os.close(fd)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
