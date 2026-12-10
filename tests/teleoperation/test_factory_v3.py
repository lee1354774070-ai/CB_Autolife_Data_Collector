"""Factory CS3 wire and gesture regressions. No ROS publishers or hardware."""
import struct
import unittest
from concurrent.futures import Future

from collector.teleoperation import factory_v3 as v3
from vr_collector_control import ButtonInputs, VrSession, input_topics


WALL = 1_000_000_000



def wire(seq=1, *, stamp=WALL, pressed=(0, 0), touched=(0, 0), grips=(0., 0.),
         status=(15, 15), count=0, generation=1, mode=1, flags=0, left_y=0.):
    data = bytearray(173 + 29 * count)
    struct.pack_into('<4sBBHQQ', data, 0, b'CS3\0', 2, mode, flags | bool(count), seq, stamp)
    for i, off in enumerate((64, 114)):
        struct.pack_into('<BBHH4f', data, off, status[i], 0, pressed[i], touched[i], 0, grips[i], 0, left_y if i == 0 else 0.)
    data[164] = count
    for i in range(count):
        data[165 + 29*i] = i
    struct.pack_into('<IHH', data, len(data)-8, 11003, 17, generation)
    return bytes(data)


class V3InputTests(unittest.TestCase):
    def test_wire_layout_and_ros_octets(self):
        for count in (0, 15, 18):
            raw = wire(78, count=count, pressed=(2, 10), grips=(1., .81))
            for data in (raw, memoryview(raw), list(raw), [bytes((x,)) for x in raw]):
                s = v3.decode_snapshot(data, now_us=WALL+13_000)
                self.assertEqual((s.sequence, s.left_pressed, s.right_pressed), (78, 2, 10))
                self.assertAlmostEqual(s.right_grip, .81)

    def test_fail_closed_for_partial_stale_or_untracked_input(self):
        for offset, value in [(0, 0), (4, 3), (5, 3), (6, 1), (65, 1), (164, 18), (169, 0), (169, 32)]:
            raw = bytearray(wire()); raw[offset] = value
            with self.subTest(offset=offset, value=value), self.assertRaises(ValueError):
                v3.decode_snapshot(raw, now_us=WALL)
        for bad in (wire()[:-1], wire()+b'x', wire(count=19), wire(status=(15, 0)), wire(generation=0),
                    wire(grips=(float('nan'), 1)), wire(grips=(1, 1.5)), [b''] * 173):
            with self.assertRaises(ValueError):
                v3.decode_snapshot(bad, now_us=WALL)
        for now in (WALL-201_000, WALL+501_000):
            with self.assertRaises(ValueError):
                v3.decode_snapshot(wire(), now_us=now)

    def test_clock_generation_duplicates_temporal_gaps_and_skipped_sequences(self):
        s = v3.SnapshotStream()
        def read(seq, ms, **kw):
            t = WALL + ms*1000
            return s.read(wire(seq, stamp=t, **kw), ms/1000, now_us=t)
        self.assertTrue(read(5, 0)[1])
        self.assertIsNone(read(5, 10))
        self.assertIsNone(read(3, 15))
        self.assertFalse(read(9, 22)[1])  # Common on the wire; still only 22 ms.
        self.assertTrue(read(15, 300)[1])
        self.assertTrue(read(1, 310, generation=2)[1])

    def make_session(self, *, subtask=False):
        self.events, self.feedback = [], []
        def submit(cmd):
            self.events.append(cmd)
            return Future()
        self.session = VrSession(submit, lambda _: None, feedback=self.feedback.append,
                                 log=lambda _: None, start_delay=0., subtask_mode=subtask,
                                 v3_reset_supported=True)
        self.inputs = ButtonInputs(self.session.on_controls, self.session.invalidate_input,
                                   accept_v3=self.session.on_v3_frame)
        self.ms = self.seq = 0

    def feed(self, button=0, *, held=True, advance=50, **kw):
        self.ms += advance
        self.seq += 1
        edge = 2 if held else 0
        kw.setdefault('pressed', (edge, edge | button))
        kw.setdefault('grips', (float(held),)*2)
        stamp = WALL + self.ms * 1000
        self.inputs.feed('v3', wire(self.seq, stamp=stamp, **kw), self.ms/1000, now_us=stamp)

    def hold(self, button, *, held=True, frames=41):
        self.feed(held=held)
        for _ in range(frames):
            self.feed(button, held=held)
        self.feed(held=held)

    def test_original_start_save_and_protocol_lock(self):
        self.make_session()
        self.feed(v3.RIGHT_A)  # Held at startup cannot count.
        self.feed()
        self.assertEqual(self.events, [])
        self.inputs.feed('json', '{"bad":true}', 0.)
        self.hold(v3.RIGHT_A, frames=4)
        self.assertEqual(self.events, ['start'])
        self.assertEqual(self.inputs.source, 'v3')
        self.session.pending = None
        self.session.state = 'recording'
        self.hold(v3.RIGHT_B, frames=4)
        self.assertEqual(self.events, ['start', 'save'])

    def test_discard_on_one_release_only_and_only_current_episode(self):
        for state in ('recording', 'invalid', 'truncated', 'idle', 'unknown'):
            self.make_session()
            self.session.state = state
            self.feed()
            for _ in range(55):
                self.feed(v3.RIGHT_A)
            self.assertEqual(self.events, [])
            self.feed()
            for _ in range(10):
                self.feed()
            self.assertEqual(self.events, ['discard'] if state in ('recording', 'invalid', 'truncated') else [])

    def test_subtask_short_and_long_b_keep_existing_meanings(self):
        for frames, expected in ((4, 'mark_subtask'), (22, 'save')):
            self.make_session(subtask=True)
            self.session.state = 'recording'
            self.hold(v3.RIGHT_B, frames=frames)
            self.assertEqual(self.events, [expected])

    def test_release_cannot_be_manufactured_or_reclassified(self):
        for broken in (dict(mode=0), dict(status=(15, 0)), dict(advance=250), dict(generation=2),
                       dict(held=False), dict(grips=(1., 0.)), dict(button=v3.RIGHT_A | v3.RIGHT_B)):
            with self.subTest(broken=broken):
                self.make_session()
                self.session.state = 'recording'
                self.feed()
                for _ in range(42):
                    self.feed(v3.RIGHT_A)
                self.feed(**broken)
                self.feed()
                self.assertEqual(self.events, [])

    def test_paused_open_grips_b_requires_continuous_neutral_sticks_and_one_long_hold(self):
        for state, saved, bg, expected in (('idle', True, False, ['reset']), ('idle', False, False, []),
                                         ('idle', True, True, []), ('recording', True, False, []),
                                         ('invalid', True, False, []), ('unknown', True, False, [])):
            self.make_session()
            self.session.state, self.session.pause_confirmed, self.session.background_busy = state, saved, bg
            self.hold(v3.RIGHT_B, held=False, frames=4)
            self.hold(v3.RIGHT_B, held=False)
            self.assertEqual(self.events, expected)
        for broken in (dict(left_y=.6), dict(mode=0), dict(mode=2), dict(flags=8), dict(status=(0, 15)),
                       dict(grips=(0., .5)), dict(pressed=(2, v3.RIGHT_B)), dict(advance=200)):
            self.make_session()
            self.session.pause_confirmed = True
            self.feed(held=False)
            for _ in range(25):
                self.feed(v3.RIGHT_B, held=False)
            self.feed(v3.RIGHT_B, held=False, **broken)
            for _ in range(30):
                self.feed(v3.RIGHT_B, held=False)
            self.feed(held=False)
            self.assertEqual(self.events, [], broken)

    def test_switching_grips_during_b_and_touch_or_left_bits_have_no_effect(self):
        self.make_session()
        self.session.pause_confirmed = True
        self.feed()
        for _ in range(15):
            self.feed(v3.RIGHT_B)
        for _ in range(44):
            self.feed(v3.RIGHT_B, held=False)
        self.feed(held=False)
        self.feed(held=False, touched=(0, v3.RIGHT_A), pressed=(v3.RIGHT_A | v3.RIGHT_B, 0))
        self.feed(held=False)
        self.assertEqual(self.events, [])

    def test_queued_save_and_newer_episode_cannot_arm_reset(self):
        self.make_session()
        s = self.session
        def queued(req, index, stamp):
            s.accept_status(dict(request_id=req, wall_time=stamp, event='save_queued', success=True,
                                 episode_index=index, frames=60))
        queued('one', 2, 1.)
        self.assertFalse(s.pause_confirmed)
        result = dict(request_id='other', episode_index=2, frames=60, job_id='j1', success=True, event='save')
        s.accept_background(dict(pending=0, completed=[result]))
        self.assertFalse(s.pause_confirmed)
        result.update(request_id='one')
        s.accept_background(dict(pending=0, completed=[result]))
        self.assertTrue(s.pause_confirmed)
        queued('two', 3, 2.)
        s.accept_status(dict(request_id='three', wall_time=3., event='start', success=True))
        s.accept_background(dict(pending=0, completed=[dict(result, request_id='two', episode_index=3, job_id='j2')]))
        self.assertFalse(s.pause_confirmed)
        self.assertEqual(s.state, 'recording')

    def test_topic_resolution(self):
        self.assertEqual(set(input_topics('auto', '0_367')), {'json', 'v3'})
        self.assertEqual(input_topics('/custom/vr_input', '0_367'), {'json': '/custom/vr_input'})
        self.assertEqual(input_topics('/control_v3_snapshot_0_367', None), {'v3': '/control_v3_snapshot_0_367'})
        with self.assertRaises(ValueError):
            input_topics('auto', None)
        with self.assertRaises(ValueError):
            input_topics('/control_v3_snapshot_0_344', '0_367')
