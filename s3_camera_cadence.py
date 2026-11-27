"""Optional, per-host D435i color cadence lease. No changes on unconfigured hosts."""
from contextlib import ExitStack
import fcntl
import os
from pathlib import Path
import re
import subprocess


CONTROL = 'exposure_dynamic_framerate'


def output(*cmd):
    return subprocess.check_output(cmd, text=True, stderr=subprocess.STDOUT, timeout=3,
                                   env={**os.environ, 'LC_ALL': 'C'}).strip()


def validate(device):
    if device.parent != Path('/dev/v4l/by-path') or not device.name.endswith('-video-index0'):
        raise ValueError('Use the stable /dev/v4l/by-path color capture link, not /dev/videoN')
    props = dict(line.split('=', 1) for line in output('udevadm', 'info', '-q', 'property', '-n', str(device))
                 .splitlines() if '=' in line)
    if (props.get('ID_VENDOR_ID'), props.get('ID_MODEL_ID'), props.get('ID_USB_INTERFACE_NUM')) != (
            '8086', '0b3a', '03') or ':capture:' not in props.get('ID_V4L_CAPABILITIES', ''):
        raise ValueError('Cadence profile does not identify the D435i color capture interface')
    fmt = output('v4l2-ctl', '-d', str(device), '--get-fmt-video', '--get-parm')
    hz = re.search(r'Frames per second:\s*([\d.]+)', fmt)
    if not hz or not 59 <= float(hz[1]) <= 61 or "'YUYV'" not in fmt:
        raise ValueError('Expected the active 60 Hz YUYV color stream; leaving camera unchanged')


def read(device):
    value = output('v4l2-ctl', '-d', str(device), '--get-ctrl=' + CONTROL)
    if value not in (CONTROL + ': 0', CONTROL + ': 1'):
        raise ValueError('Unexpected V4L2 exposure control response: ' + value)
    return int(value[-1])


def set_value(device, value):
    output('v4l2-ctl', '-d', str(device), f'--set-ctrl={CONTROL}={value}')
    if read(device) != value:
        raise RuntimeError('Head color cadence did not read back as requested')


def acquire(logger, profile=None):
    if profile is None:
        config = Path(os.environ.get('XDG_CONFIG_HOME') or Path.home() / '.config')
        profile = config / 'autolife-collector' / 's3-head-color-device'
    try:
        stream = profile.open()
    except FileNotFoundError:
        return None
    with ExitStack() as stack:
        stack.enter_context(stream)
        # Hold the existing profile inode until restore: two recorders must
        # not undo one another's setting. Never write the factory config.
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        device = Path(stream.read().strip())
        validate(device)
        original = read(device)
        def restore():
            try:
                validate(device)
                if read(device) == 0:
                    set_value(device, original)
            except (ValueError, RuntimeError, OSError, subprocess.SubprocessError) as exc:
                logger.error(f'Could not restore head color cadence on {device}: {exc}')
        if original:
            stack.callback(restore)
            set_value(device, 0)
        logger.info(f'Head color: fixed source cadence, automatic exposure retained ({device})')
        return stack.pop_all()
