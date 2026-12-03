from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from collector.sensors import s3_camera_cadence as cadence


class CadenceTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.profile = Path(tmp.name) / 'profile'
        self.device = '/dev/v4l/by-path/test-video-index0'
        self.state = 1
        self.changes = []
        self.props = 'ID_VENDOR_ID=8086\nID_MODEL_ID=0b3a\nID_USB_INTERFACE_NUM=03\nID_V4L_CAPABILITIES=:capture:'
        self.fmt = "Pixel Format : 'YUYV'\nFrames per second: 60.000 (60/1)"
        self.logger = Mock()
        def v4l(tool, *args):
            if tool == 'udevadm':
                return self.props
            if '--get-parm' in args:
                return self.fmt
            if args[-1].startswith('--set-ctrl='):
                self.state = int(args[-1][-1])
                self.changes.append(self.state)
            return f'{cadence.CONTROL}: {self.state}'
        p = patch.object(cadence, 'output', side_effect=v4l)
        self.cli = p.start()
        self.addCleanup(p.stop)

    def test_no_profile_is_read_only_and_fixed_operator_setting_is_not_restored_to_one(self):
        self.assertIsNone(cadence.acquire(self.logger, self.profile))
        self.cli.assert_not_called()
        self.profile.write_text(self.device)
        self.state = 0
        with cadence.acquire(self.logger, self.profile):
            pass
        self.assertFalse(self.changes)

    def test_lease_is_exclusive_and_restores_even_on_exception(self):
        self.profile.write_text(self.device)
        with self.assertRaisesRegex(ValueError, 'abort'):
            with cadence.acquire(self.logger, self.profile):
                self.assertEqual(self.state, 0)
                with self.assertRaises(BlockingIOError):
                    cadence.acquire(self.logger, self.profile)
                raise ValueError('abort')
        self.assertEqual(self.changes, [0, 1])

    def test_wrong_device_interface_and_stream_are_never_written(self):
        self.profile.write_text('/dev/video4')
        with self.assertRaises(ValueError):
            cadence.acquire(self.logger, self.profile)
        self.cli.assert_not_called()
        self.profile.write_text(self.device)
        self.fmt = self.fmt.replace('60.000', '30.000')
        with self.assertRaisesRegex(ValueError, '60 Hz'):
            cadence.acquire(self.logger, self.profile)
        self.props = self.props.replace('0b3a', 'ffff')
        with self.assertRaisesRegex(ValueError, 'D435i'):
            cadence.acquire(self.logger, self.profile)
        self.assertFalse(self.changes)
