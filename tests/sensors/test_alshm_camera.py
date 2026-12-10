from collections import deque
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, call, patch

from collector.sensors.alshm_camera import AlshmCameraReader, _attach_camera
from collector.sensors.shm_camera import PIXEL_FORMAT_BGR, PIXEL_FORMAT_MJPEG


EPOCH = 1_795_676_558_900_000_000


def packet(source, capture, ms, fmt, data, size=(2, 2)):
    stamp = EPOCH + ms * 1_000_000
    plane = NS(sensor_id=0, source_frame_id=source, capture_id=capture, publish_epoch_ns=stamp,
               width=size[0], height=size[1], pixel_format=fmt, data=data)
    return NS(status="frame", frame=NS(planes=(plane,), meta=NS(publish_epoch_ns=stamp)))


class CameraAttachmentTest(unittest.TestCase):
    @patch("collector.sensors.alshm_camera.time.sleep")
    def test_busy_header_retries_same_camera_at_latest(self, sleep):
        class Busy(RuntimeError):
            pass

        channel, reader, logger = NS(spec=NS(name="right_jpeg")), object(), Mock()
        opener = Mock(side_effect=[Busy(), Busy(), reader])
        self.assertIs(_attach_camera(opener, channel, Busy, logger), reader)
        self.assertEqual(opener.call_args_list, [call(channel, start="latest")] * 3)
        self.assertEqual(sleep.call_args_list, [call(.005), call(.010)])
        logger.warning.assert_called_once()

    @patch("collector.sensors.alshm_camera.time.sleep")
    def test_persistent_contention_and_other_sdk_errors(self, sleep):
        class Busy(RuntimeError):
            pass

        channel, opener = NS(spec=NS(name="head_rgbd")), Mock(side_effect=Busy("busy"))
        with self.assertRaisesRegex(RuntimeError, "head_rgbd.*7 camera attachment attempts") as caught:
            _attach_camera(opener, channel, Busy, None)
        self.assertIsInstance(caught.exception.__cause__, Busy)
        self.assertEqual(opener.call_count, 7)
        self.assertLess(sum(item.args[0] for item in sleep.call_args_list), .32)
        for busy in (Busy, ()):  # Also support SDKs without a public WouldBlockError.
            opener.reset_mock()
            sleep.reset_mock()
            opener.side_effect = FileNotFoundError("missing camera")
            with self.assertRaises(FileNotFoundError):
                _attach_camera(opener, channel, busy, None)
            opener.assert_called_once_with(channel, start="latest")
            sleep.assert_not_called()


class WristRecoveryTest(unittest.TestCase):
    def make_reader(self, candidate, next_id=5490, next_capture=5492):
        reader = AlshmCameraReader.__new__(AlshmCameraReader)
        reader.shm_error = OSError
        reader.publisher_lost = ()
        reader.formats = {"BGR": (PIXEL_FORMAT_BGR, 3, 1), "MJPG": (PIXEL_FORMAT_MJPEG, 3, 0)}
        reader.logger = Mock()
        reader.last_wrists = {}
        reader.history = {"hand_right": deque(maxlen=16)}
        reader.decoded_wrists = {"hand_right": NS(spec=NS(slots=4))}
        self.decoded = Mock()
        self.decoded.read.side_effect = [candidate, NS(status="no_data", frame=None)]
        reader.open_camera_channel = Mock(return_value=self.decoded)
        jpeg = Mock()
        jpeg.read.side_effect = [packet(5488, 5490, 0, "MJPG", b"a"),
                                 packet(next_id, next_capture, 68, "MJPG", b"b")]
        reader.readers = [("right_jpeg", jpeg, {0: "hand_right"})]
        return reader

    def test_gap_recovers_exact_original_exposure_before_newest_jpeg(self):
        pixels = bytes(range(12))
        reader = self.make_reader(packet(5489, 5491, 34, "BGR", pixels))
        self.assertEqual(len(reader.read_frames()), 1)
        frames = [row[2] for row in reader.read_frames()]
        self.assertEqual([(f.timestamp_ns, f.pixel_format, f.data) for f in frames],
                         [(EPOCH + 34_000_000, PIXEL_FORMAT_BGR, pixels),
                          (EPOCH + 68_000_000, PIXEL_FORMAT_MJPEG, b"b")])
        reader.open_camera_channel.assert_called_once_with(reader.decoded_wrists["hand_right"], start="oldest")
        self.decoded.close.assert_called_once()
        reader.logger.info.assert_called_once()
        trace = reader.diagnostics()["hand_right"]
        self.assertEqual([entry["source_frame_id"] for entry in trace], [5488, 5489, 5490])
        self.assertEqual(trace[1]["read_status"], "verified_decoded_recovery")
        self.assertNotIn("data", trace[0])

    def test_rejects_nonmatching_capture_id_or_stale_timestamp(self):
        for candidate in (packet(5489, 1, 34, "BGR", bytes(12)),
                          packet(5489, 5491, -30, "BGR", bytes(12)),
                          packet(5489, 5491, 34, "BGR", bytes(24), size=(2, 4))):
            with self.subTest(candidate=candidate):
                reader = self.make_reader(candidate)
                reader.read_frames()
                self.assertEqual([row[2].data for row in reader.read_frames()], [b"b"])
                self.decoded.close.assert_called_once()
                reader.logger.info.assert_not_called()

    def test_retry_original_jpeg_requires_the_same_exposure_and_different_payload(self):
        for source, capture, ms, data, expected in ((5488,5490,0,b'fresh',b'fresh'),
                (5489,5490,0,b'fresh',None),(5488,5491,0,b'fresh',None),
                (5488,5490,1,b'fresh',None),(5488,5490,0,b'a',None)):
            with self.subTest(source=source,capture=capture,ms=ms,data=data):
                reader=self.make_reader(packet(source,capture,ms,'MJPG',data))
                bad=reader.read_frames()[0][2]
                channel=NS(spec=NS(slots=4))
                reader.jpeg_sources={'hand_right':(channel,0)}
                retry=reader.original_jpeg('hand_right',bad)
                self.assertEqual(retry.data if retry else None,expected)
                self.decoded.close.assert_called_once()

    def test_continuous_jpeg_does_not_open_decoded_reader(self):
        reader = self.make_reader(None, next_id=5489, next_capture=5491)
        reader.read_frames()
        self.assertEqual(len(reader.read_frames()), 1)
        reader.open_camera_channel.assert_not_called()

    def test_incomplete_sdk_pair_never_emits_a_lone_plane(self):
        for enabled in (True, False):
            reader=self.make_reader(None)
            reader.allow_incomplete_packet=enabled
            reader.history={n:deque(maxlen=16) for n in ('rgbd_head_color','rgbd_head_depth')}
            reader.readers=[('head',reader.readers[0][1],dict(enumerate(reader.history)))]
            if enabled:
                self.assertEqual(reader.read_frames(),[])
                self.assertTrue(all(rows[-1]['read_status']=='incomplete_packet' for rows in reader.diagnostics().values()))
            else:
                with self.assertRaisesRegex(ValueError,'missing a required image plane'):
                    reader.read_frames()

    def test_history_is_bounded_and_includes_native_gap_without_a_frame(self):
        reader = self.make_reader(None)
        reader.readers[0][1].read.side_effect = [
            *(packet(i, i, i * 33, "MJPG", b"x") for i in range(20)),
            NS(status="gap", gap_count=3, frame=None), NS(status="no_data", gap_count=0, frame=None)]
        for _ in range(22):
            reader.read_frames()
        rows = reader.diagnostics()["hand_right"]
        self.assertEqual(len(rows), 16)
        self.assertEqual(rows[0]["source_frame_id"], 5)
        self.assertEqual((rows[-1]["publish_ns"], rows[-1]["sdk_gap_count"]), (None, 3))

    def test_optional_sdk_fields_and_malformed_auxiliary_never_hide_the_jpeg(self):
        for failure in ("missing_primary_id", "missing_aux_id", "truncated_aux_pixels", "bad_slot_metadata"):
            with self.subTest(failure=failure):
                candidate = packet(5489, 5491, 34, "BGR", bytes(12))
                reader = self.make_reader(candidate)
                if failure == "missing_primary_id":
                    baseline = packet(5488, 5490, 0, "MJPG", b"a")
                    del baseline.frame.planes[0].capture_id
                    reader.readers[0][1].read.side_effect = [baseline, packet(5490, 5492, 68, "MJPG", b"b")]
                elif failure == "missing_aux_id":
                    del candidate.frame.planes[0].capture_id
                elif failure == "truncated_aux_pixels":
                    candidate.frame.planes[0].data = b"short"
                else:
                    reader.decoded_wrists["hand_right"].spec.slots = None
                self.assertEqual([row[2].data for row in reader.read_frames()], [b"a"])
                self.assertEqual([row[2].data for row in reader.read_frames()], [b"b"])
                reader.logger.info.assert_not_called()

    def test_a_late_jpeg_does_not_reopen_an_already_consumed_gap(self):
        reader = self.make_reader(packet(5489, 5491, 34, "BGR", bytes(12)))
        reader.read_frames()
        reader.read_frames()
        for source, capture, ms in ((5488, 5490, 0), (5491, 5493, 101)):
            plane = packet(source, capture, ms, "MJPG", b"x").frame.planes[0]
            self.assertFalse(reader._recover_wrist_gap("hand_right", plane, plane.publish_epoch_ns))
        self.assertEqual(reader.open_camera_channel.call_count, 1)
