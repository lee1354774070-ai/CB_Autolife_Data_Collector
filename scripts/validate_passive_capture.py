#!/usr/bin/env python3
"""Opt-in real-input, no-motion collector check in a NEW non-training folder.

No launcher, VR controller, FIFO listener, control publisher or model is used.
The real recorder/writer and unchanged synchronization guards run on existing
SHM + status streams. Trials are discarded unless --save-validation is given;
even then only valid trials in a newly created NOT_TRAINING folder are saved.
Run only after the operator has stopped the ordinary collection session.
"""
import argparse
import json
from pathlib import Path
import sys
import tempfile
import threading
import time


def ensure_idle():
    # Honor a real session starting during validation without acquiring a
    # production lock or changing the state of the operator's session.
    names = {"record_lerobot_official.py", "start_lerobot_official_collect.sh", "vr_collector_control.py"}
    for proc in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            argv = proc.read_bytes().split(b"\0")[:7]
        except OSError:
            continue
        if any(arg.rsplit(b"/", 1)[-1].decode(errors="replace") in names or arg in (b"dagger.host", b"dagger.session", b"dagger.v4.node") or arg.endswith(b"/dagger/run.py")
               for arg in argv if b"\n" not in arg):
            raise RuntimeError("A production collector is running; yielding without issuing commands")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--collector-root', type=Path, required=True)
    parser.add_argument('--output-parent', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=20)
    parser.add_argument('--trials', type=int, default=3)
    parser.add_argument('--bounded-native-pools', action='store_true')
    parser.add_argument('--image-source', choices=('shm', 'alshm'), default='shm')
    parser.add_argument('--rgb-only', action='store_true')
    parser.add_argument('--with-force', action='store_true')
    parser.add_argument('--with-tactile', action='store_true')
    parser.add_argument('--with-eef-state', action='store_true')
    parser.add_argument('--with-eef-action', action='store_true')
    parser.add_argument('--allow-jpeg-frame-fill', action='store_true')
    parser.add_argument('--save-validation', action='store_true',
                        help='also exercise dataset finalization in the fresh validation folder')
    parser.add_argument('--tactile-event-threshold-n', type=float)
    opts = parser.parse_args()
    if not 1 <= opts.seconds <= 60 or not 1 <= opts.trials <= 5:
        parser.error('bounded validation requires seconds 1..60 and trials 1..5')
    ensure_idle()
    opts.output_parent.mkdir(parents=True, exist_ok=True)
    base = Path(tempfile.mkdtemp(prefix='NOT_TRAINING_', dir=opts.output_parent))
    (base / 'NOT_TRAINING.txt').write_text('Passive no-motion validation only. Do not train.\n')
    sys.path.insert(0, str(opts.collector_root.resolve()))
    import record_lerobot_official as mod
    mod.cv2.setNumThreads(1)
    if opts.bounded_native_pools:
        import torch
        import pyarrow as pa
        torch.set_num_threads(1)
        torch.set_num_interop_threads(1)
        pa.set_cpu_count(1)
        pa.set_io_thread_count(1)
    recorder_args = ['--output-dir', str(base / 'dataset'),
        '--repo-id', 'local/NOT_TRAINING_passive_validation',
        '--task-name', 'NOT_TRAINING passive no-motion validation',
        '--subtasks-json', '["test phase one", "test phase two"]',
        '--with-head', '--with-upper-waist', '--standard-camera-resolution',
        '--robot-type', 'autolife_s3', '--image-source', opts.image_source, '--fps', '30',
        '--image-poll-fps', '120', '--min-cameras', '3' if opts.rgb_only else '4',
        '--sync-reference-camera', 'hand_left', '--action-mode', 'status_target',
        '--max-sync-delta-sec', '.03', '--max-image-age-sec', '.15',
        '--max-state-age-sec', '.15', '--max-state-interpolation-gap-sec', '.05',
        '--max-frame-interval-error-ratio', '.45', '--image-writer-threads', '4',
        '--image-writer-max-pending', '64', '--image-writer-max-mb', '256',
        '--max-episode-temp-gb', '8', '--episode-event-file', str(base / 'last_event.json')]
    for flag, enabled in (('--allow-jpeg-frame-fill', opts.allow_jpeg_frame_fill),
                          ('--with-depth', not opts.rgb_only), ('--with-force', opts.with_force),
                          ('--with-tactile', opts.with_tactile), ('--with-eef-state', opts.with_eef_state),
                          ('--with-eef-action', opts.with_eef_action)):
        if enabled:
            recorder_args.append(flag)
    if opts.tactile_event_threshold_n is not None:
        recorder_args.extend(('--tactile-event-threshold-n', str(opts.tactile_event_threshold_n)))
    args = mod.parse_args(recorder_args)
    assert not args.motion_lock_file and not args.control_fifo and not args.dagger
    stats = {}
    for name in ('_poll_shm_images', '_state_cb', '_record_tick'):
        original = getattr(mod.OfficialLeRobotRecorder, name)
        values = stats[name] = []
        def measured(self, *a, _fn=original, _values=values, **kw):
            start = time.monotonic()
            try:
                return _fn(self, *a, **kw)
            finally:
                _values.append((time.monotonic() - start) * 1000)
        setattr(mod.OfficialLeRobotRecorder, name, measured)
    mod.rclpy.init()
    node = mod.OfficialLeRobotRecorder(args)
    observer = mod.gc_pause_observer(node)
    mod.gc.callbacks.append(observer)
    executor = mod.SingleThreadedExecutor()
    executor.add_node(node)
    result = {'output': str(base), 'collector': str(opts.collector_root),
              'no_motion': True, 'saved_episodes': 0, 'trials': []}
    stopping, yielding = threading.Event(), threading.Event()
    def watch_sessions():
        while not stopping.wait(2):
            try:
                ensure_idle()
            except (OSError, RuntimeError):
                yielding.set()
                return
    monitor = threading.Thread(target=watch_sessions, name="validation-session-check", daemon=True)
    monitor.start()
    def spin(timeout):
        if yielding.is_set():
            raise RuntimeError("Validation yielded to a production session")
        executor.spin_once(timeout_sec=timeout)

    def spin_for(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            spin(.01)
    try:
        deadline = time.monotonic() + 15
        while not (node.state_buffer and node.all_requested_cameras_seen()
                   and node.requested_eef_ready() and not node.hand_sensor_problems()):
            if node.state_buffer:
                node.start_image_capture()
            if time.monotonic() >= deadline:
                raise RuntimeError(f'telemetry not ready: joints={bool(node.state_buffer)}, '
                                   f'cameras={node.all_requested_cameras_seen()}, eef={node.requested_eef_ready()}, '
                                   f'hand_sensors={node.hand_sensor_problems()}')
            spin(.02)
        node.create_dataset()
        for index in range(opts.trials):
            spin_for(1)
            if not node.start_episode('authorized-passive-validation'):
                raise RuntimeError('test episode start refused')
            start = time.monotonic()
            while time.monotonic() - start < opts.seconds and node.is_recording:
                spin(.01)
            trial = {'index': index, 'elapsed_sec': round(time.monotonic() - start, 3),
                     'frames': node.current_episode_frames,
                     'invalid': node.episode_invalid,
                     'reason': getattr(node, 'episode_invalid_reason', None)}
            result['trials'].append(trial)
            if node.jpeg_fill is not None:
                trial['camera_quality'] = node._camera_quality()
            trial['last_gc_pause'] = dict(getattr(node, '_recent_gc_pause', {}))
            print(json.dumps(trial), flush=True)
            if (opts.save_validation and not trial['invalid'] and not trial.get('camera_quality', {}).get('truncated')
                    and trial['frames'] and not yielding.is_set()):
                trial['saved'] = node.save_current_episode('authorized-validation-only')
            else:
                trial['discarded'] = node.discard_current_episode('passive-validation-discard')
    finally:
        mod.gc.callbacks.remove(observer)
        stopping.set()
        monitor.join(timeout=2)
        # Never let finish() commit a partial trial if the watchdog or a callback failed.
        if node.dataset is not None and (node.is_recording or node.has_pending_episode()):
            node.discard_current_episode('passive-validation-finally-never-save')
        node.finish()
        executor.remove_node(node)
        node.destroy_node()
        mod.rclpy.shutdown()
        for name, values in stats.items():
            values.sort()
            result[name] = {'count': len(values),
                'p99_ms': round(values[min(len(values)-1, int(len(values)*.99))], 3) if values else None,
                'max_ms': round(max(values), 3) if values else None}
        meta = base / 'dataset/meta/info.json'
        if meta.exists():
            result['saved_episodes'] = json.loads(meta.read_text())['total_episodes']
        (base / 'result.json').write_text(json.dumps(result, indent=2))
        print(json.dumps(result, indent=2), flush=True)
    expected_saves = opts.trials if opts.save_validation else 0
    action = 'saved' if opts.save_validation else 'discarded'
    if (result['saved_episodes'] != expected_saves or len(result['trials']) != opts.trials
            or any(t['invalid'] or not t['frames'] or not t.get(action) for t in result['trials'])):
        raise SystemExit(2)


if __name__ == '__main__':
    main()
