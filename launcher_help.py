#!/usr/bin/env python3
"""Launcher environment help, sharing recorder descriptions and defaults.

This module is deliberately standard-library only. Help never sources ROS,
imports LeRobot, creates output directories, or contacts a robot.
"""

from __future__ import annotations

import sys
from collector.recorder_config import build_parser


# Most environment names map directly to argparse options. Only spelling and
# launcher-specific defaults differ; keep those exceptions explicit.
RECORDER_ENV = '''
COLLECT_FPS IMAGE_SOURCE IMAGE_POLL_FPS JPEG_DECODER JPEG_DEVICE ALLOW_JPEG_FRAME_FILL WITH_HEAD WITH_UPPER_WAIST WITH_WAIST
WITH_DEPTH WITH_FORCE WITH_TACTILE TACTILE_EVENT_THRESHOLD_N GRIPPER_TACTILE_LIMIT_N WITH_EEF_STATE WITH_EEF_ACTION STATE_EEF_TOPIC ACTION_EEF_TOPIC
SUBTASKS_JSON ROBOT_TYPE SYNC_REFERENCE_CAMERA MAX_SYNC_DELTA_SEC
SYNC_IMAGE_BUFFER_SIZE SYNC_SIGNAL_BUFFER_SIZE MIN_CAMERAS MAX_IMAGE_AGE_SEC
MAX_STATE_AGE_SEC MAX_STATE_INTERPOLATION_GAP_SEC MAX_ACTION_HOLD_SEC
MAX_FRAME_INTERVAL_ERROR_RATIO MIN_FREE_DISK_GB MAX_EPISODE_TEMP_GB
MAX_EPISODE_SECONDS IMAGE_WRITER_MAX_PENDING IMAGE_WRITER_MAX_MB
BACKGROUND_SAVE IMAGE_WRITER_THREADS ACTION_MODE COLLECT_VCODEC DEPTH_VCODEC DEPTH_MIN
DEPTH_MAX DEPTH_SHIFT DEPTH_USE_LOG BATCH_ENCODING_SIZE ENCODER_QUEUE_MAXSIZE
ENCODER_THREADS VIDEO_CRF VIDEO_PRESET VIDEO_GOP VIDEO_FILES_SIZE_IN_MB
VIDEO_ACCELERATOR VIDEO_FFMPEG_BIN VIDEO_HW_DEVICE VIDEO_HW_QP VIDEO_ENCODING_TIMEOUT_SEC
DATA_FILES_SIZE_IN_MB STREAMING_ENCODING FALLBACK_ACTION_TO_STATE
CAMERA_WARMUP_SEC STATE_READY_TIMEOUT_SEC
DEPTH_ENCODER_THREADS
'''.split()
SPELLINGS = {'COLLECT_FPS': 'fps', 'COLLECT_VCODEC': 'vcodec',
             'STATE_READY_TIMEOUT_SEC': 'state-warmup-sec'}
DEFAULTS = {'CAMERA_WARMUP_SEC': 10, 'MIN_CAMERAS': 'all selected (3 RGB / 4 RGB+depth)',
            'SUBTASKS_JSON': '[]', 'SYNC_REFERENCE_CAMERA': 'hand_left when active',
            'IMAGE_SOURCE': 'site setting, otherwise automatic detection'}
NOTES = {
    'ROBOT_TYPE': 'The launcher uses the explicit value, then site.env, then the S3 recording default. Set autolife_s2 on an unconfigured S2. This fallback does not select a DAgger control profile.',
    'IMAGE_SOURCE': 'The launcher uses the explicit value, then site.env. Only when both are unset does it detect ALSHM from the head camera marker, otherwise falling back to shm.',
    'ACTION_MODE': 'keyboard/vr/subtask: status_target. dagger: joint. Add EEF with WITH_EEF_STATE/WITH_EEF_ACTION; the old eef action mode was removed.',
    'IMAGE_POLL_FPS': 'DAgger defaults to 60 Hz; other modes use 120 Hz.',
    'IMAGE_WRITER_THREADS': 'DAgger defaults to 2. Zero is synchronous and may stall capture.',
    'SUBTASKS_JSON': 'In subtask mode: short B marks; last mark saves; long B saves early. Terminal N marks and S saves.',
    'VIDEO_FILES_SIZE_IN_MB': 'Transactional saves create new episode files; this cannot merge episodes.',
    'DATA_FILES_SIZE_IN_MB': 'Transactional saves create new episode files; this cannot merge episodes.',
}

# Launcher/controller settings have no recorder CLI equivalent.
EXTRA = {
    'TASK_NAME': ('mango_pick', 'First positional argument: one directory name, not a path. Reuse it to resume the same dataset.'),
    'TASK_TEXT': ('second argument or task_name', 'Natural-language instruction per episode. Change this while keeping task_name to collect multiple tasks in one dataset.'),
    'OUTPUT_BASE_DIR': ('$HOME/collector_data', 'Local data parent by default; no NAS required. An explicit site path wins. Dataset and logs are siblings under task_name/.'),
    'COLLECTOR_MODE': ('keyboard (or inferred legacy VR_CONTROL/SUBTASKS_JSON)', 'keyboard|vr|subtask|dagger. keyboard/vr/subtask use factory teleoperation and status_target; dagger records joint output from the resident, model-independent V4 gateway. Recording never enables hardware.'),
    'VR_CONTROL': (0, 'Legacy VR button switch. Prefer COLLECTOR_MODE. Explicit contradictory mode settings are rejected.'),
    'VR_START_DELAY_SEC': (3, 'VR start countdown, seconds in [0,30]. B/Y cancels it; lost input cancels it.'),
    'VR_V3_HOLD_SEC': (2, 'Factory CS3 only: minimum hold in seconds [1,10]. With both Grips held, release long A to discard the pending episode. With both Grips released, release long B to request a posture reset after a confirmed save/discard.'),
    'VR_V3_RESET_REFERENCE': ('unset', 'Site-reviewed SDK posture JSON for this robot. Without it V3 pose reset does not publish. See the VR usage guide.'),
    'VR_A_LONG_PRESS_SEC': (1, 'Legacy variable name: B hold threshold in subtask mode, seconds in [0.2,10]. Release with GL+GR held to save early.'),
    'VR_SUBTASK_B_REARM_SEC': (2, 'Subtask B anti-repeat: continuous release seconds after recorder acknowledgement; finite and positive. Retries restart the interval; no queued marks. Does not change terminal N or ordinary VR/DAgger buttons.'),
    'VR_DEBUG_INPUT': (0, '0/1: raw Grip/face and command debug logs; default off. Collection receipts and errors always remain visible.'),
    'VR_SPEECH': (1, '0/1: use the existing robot TTS service. Does not change system volume.'),
    'VR_INPUT_TOPIC': ('auto', 'vr/subtask: use one factory input per run: /control_topic_<domain>_<robot> (JSON) or /control_v3_snapshot_<domain>_<robot> (CS3 v2). Set a topic to pin it. The reviewed V4 JSON input is /openarmx_teleop_vr_306_v4/vr_input.'),
    'VR_RESET_PREFIX': ('/openarmx_teleop_vr_306_v4', 'Guarded reset/status service prefix for compatible V4 only. Factory X reset is NOT integrated; use the factory reset control.'),
    'CONTROL_ACK_TIMEOUT_SEC': (300, 'Maximum wait for a recorder receipt, in seconds. A timeout is an UNKNOWN outcome: inspect logs, do not retry automatically. Normal shutdown waits for finalization and never kills an encoding job at this deadline.'),
    'CAMERA_DETECTION_TIMEOUT_SEC': ('45 with SHM auto/nvjpeg or video acceleration; otherwise 15', 'Launcher wait for camera/dataset initialization, seconds; includes GPU decode startup and encoding probes. Does not relax frame synchronization limits. Explicit values override the default.'),
    'START_HAND_PRODUCER': ('auto (0 if devices busy, otherwise 1)', '0 reuses factory JPEG SHM. 1 starts the fallback hand-camera producer; never compete with the vision service for devices.'),
    'CAMERA_ONLY': (0, '1 selects only head color and permits state-as-action fallback. Link diagnostics only, NOT training data.'),
    'ROBOT_PY': ('/home/ubuntu/miniconda3/envs/robot_env/bin/python', 'Interpreter for camera bridge/producer and VR helper; ROS/OpenCV required.'),
    'LEROBOT_PY': ('/home/ubuntu/miniconda3/envs/lerobot/bin/python', 'Recorder interpreter; ROS, LeRobot 0.6+, PyArrow and video codecs required.'),
    'ROBOT_ID': ('hostname numeric suffix, otherwise 283', 'Robot topic suffix. This selects a robot, not an S2/S3 model.'),
    'ROS_DOMAIN_ID': (0, 'DDS domain and topic suffix. Must match robot services.'),
    'RMW_IMPLEMENTATION': ('rmw_cyclonedds_cpp', 'ROS middleware; must be installed and compatible with the robot services.'),
    'COLLECT_CYCLONEDDS_URI': ('local loopback, multicast disabled', 'Optional collector-specific CycloneDDS XML/path. Takes precedence over CYCLONEDDS_URI, which otherwise overrides the local default.'),
    'CYCLONEDDS_URI': ('local collector default if unset', 'Inherited CycloneDDS XML/path, unless COLLECT_CYCLONEDDS_URI is set.'),
    'OMP_NUM_THREADS': (1, 'Math-library thread cap when unset; DAgger forces 1 to preserve control CPU capacity.'),
    'MKL_NUM_THREADS': (1, 'MKL thread cap; same policy as OMP_NUM_THREADS.'),
    'OPENBLAS_NUM_THREADS': (1, 'OpenBLAS thread cap; same policy as OMP_NUM_THREADS.'),
    'HG_DAGGER_RECORDER_CPUS': ('profile/available-CPU selection', 'DAgger recorder CPU affinity. Explicit lists must pass taskset; do not starve the controller.'),
    'DAGGER_GATEWAY_BIND': ('127.0.0.1', 'Publisher IP listener. Use local SSH forwarding or TLS on a trusted LAN.'),
    'DAGGER_GATEWAY_PORT': (8756, 'Authenticated JSON-lines publisher TCP port; not the VR port.'),
    'DAGGER_GATEWAY_TOKEN_FILE': ('~/.config/autolife_collector/publisher.token', 'Private token created by the resident gateway. Use a protected copy on authorized publisher hosts.'),
    'DAGGER_GATEWAY_CERT': ('unset', 'TLS certificate; required with DAGGER_GATEWAY_KEY for a non-loopback bind.'),
    'DAGGER_GATEWAY_KEY': ('unset', 'TLS private key matching DAGGER_GATEWAY_CERT.'),
    'DAGGER_ROBOT_PROFILE': ('from ROBOT_TYPE', 'Reviewed V4 calibration: s2_v2_2 or s3_v3_1. Independent of robot number.'),
    'DAGGER_ROBOT_DESCRIPTION_ROOT': ('required for S3', 'S3 SDK description directory containing reviewed urdfs/robot_v3_1.urdf and srdfs/robot_v3_1.srdf. S2 uses inspected V4 files.'),
    'DAGGER_DEPENDENCY_ROOT': ('bundled vendor/', 'Parent of inspected V4 sources; key files are hash-checked. Do not patch the colleague original.'),
    'DAGGER_WEB_PORT': (8447, 'Incremental VR HTTPS port. Changing ports does not authorize two controllers.'),
    'DAGGER_ROS_PY': ('/usr/bin/python3', 'ROS interpreter for local gateway and hand mapper.'),
    'DAGGER_VR_PY': ('/home/ubuntu/ros2_ws/venvs/openarmx_v4_placo/bin/python', 'Reviewed incremental controller interpreter, including Placo.'),
    'DAGGER_WEB_PY': ('/home/ubuntu/ros2_ws/venvs/hg_dagger_web/bin/python', 'HTTPS/WebXR interpreter.'),
}


def parameters():
    actions = build_parser()._option_string_actions
    result = dict(EXTRA)
    for name in RECORDER_ENV:
        option = '--' + SPELLINGS.get(name, name.lower().replace('_', '-'))
        action = actions[option]
        default = DEFAULTS.get(name, action.default)
        if isinstance(default, bool):
            default = int(default)
        description = action.help or ''
        if action.choices:
            description += ' Choices: ' + '|'.join(map(str, action.choices)) + '.'
        if name in NOTES:
            description += ' ' + NOTES[name]
        result[name] = (default, description)
    return result


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    values = parameters()
    requested = [arg.upper() for arg in argv if arg not in ('-h', '--help')]
    if len(requested) > 1 or any(name not in values for name in requested):
        raise SystemExit('Unknown help parameter; run start_lerobot_official_collect.sh --help')
    print('AutoLife Collector | environment parameters\n')
    print('Usage: NAME=value bash start_lerobot_official_collect.sh task_name [task_text]')
    print('Help:  bash start_lerobot_official_collect.sh NAME --help\n')
    for name in requested or values:
        default, description = values[name]
        print(f'{name} (default: {default if default is not None else "unset"})\n  {description}\n')
    if not requested:
        print('Keyboard: Enter=start, S=save, D=discard, N=subtask mark, F=seal batch, Q=drain saves and exit.')
        print('VR/subtask: both Grips + tap A=start, B=save/mark. CS3: hold A to discard; released Grips + hold B to reset with a reviewed reference. Legacy JSON: Y=discard.')


if __name__ == '__main__':
    main()
