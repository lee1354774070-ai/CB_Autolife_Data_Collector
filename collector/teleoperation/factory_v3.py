"""Read the factory CS3 v2 snapshot published as std_msgs/ByteMultiArray."""
from dataclasses import dataclass
import math
import struct
import time


# The input is the CS3 payload, not the ALB3 RDP transport envelope.
HEADER = struct.Struct('<4sBBHQQIQ7f')
HAND = struct.Struct('<BBHH4f7f')
BODY = struct.Struct('<B7f')
CLOCK = struct.Struct('<IHH')
BODY_COUNT = HEADER.size + 2 * HAND.size
BASE_SIZE = BODY_COUNT + 1 + CLOCK.size
MAX_BODY_JOINTS = 18
MAX_SIZE = BASE_SIZE + MAX_BODY_JOINTS * BODY.size
# The squeeze bit changes with the analog side grip on the CS3 stream. It is
# never a face button, including on headsets which report analog and digital.
SQUEEZE_BIT = 0x0002
BASE_DRIVE_ARMED = 0x0008  # Header flags, not the right-hand button word.
RIGHT_A, RIGHT_B = 0x0008, 0x0010
DEFAULT_HOLD_SEC = 2.0


@dataclass(frozen=True, slots=True)
class Snapshot:
    mode: int
    flags: int
    sequence: int
    captured_us: int
    generation: int
    left_pressed: int
    right_pressed: int
    left_grip: float
    right_grip: float
    tracked: tuple[bool, bool]
    touched: tuple[int, int]  # Observation only. Capacitive contact is not a press.
    sticks_centered: bool

    @property
    def buttons_live(self):
        return self.mode in (1, 2) or bool(self.flags & BASE_DRIVE_ARMED)

    @property
    def face(self):
        # The headset consumes X/Y locally; only the right press mask carries A/B.
        return self.right_pressed & (RIGHT_A | RIGHT_B)

    @property
    def posture(self):
        left, right = self.left_pressed, self.right_pressed
        if min(self.left_grip, self.right_grip) > .55 and left & right & SQUEEZE_BIT:
            return 'held'
        if (self.mode in (1, 2) and not self.flags & BASE_DRIVE_ARMED
                and max(self.left_grip, self.right_grip) <= .25 and not (left | right) & SQUEEZE_BIT):
            return 'released'
        return None


def _octets(data):
    size = len(data)
    if not BASE_SIZE <= size <= MAX_SIZE:
        raise ValueError('Invalid CS3 snapshot size')
    try:
        raw = memoryview(data).cast('B')
    except TypeError:
        # ROS Jazzy can expose ByteMultiArray.data as a list of one-byte bytes,
        # whereas UInt8MultiArray / newer bindings often use a buffer object.
        raw = bytes(data) if isinstance(data[0], int) else b''.join(data)
    if len(raw) != size:
        raise ValueError('Expected one octet per CS3 array element')
    return raw


def decode_snapshot(data, *, now_us=None, require_both=True):
    raw = _octets(data)
    magic, version, mode, flags, seq, stamp, _, _, *head = HEADER.unpack_from(raw)
    if magic != b'CS3\0' or version != 2 or mode not in (0, 1, 2) or flags & ~63:
        raise ValueError('Unsupported CS3 header')
    count = raw[BODY_COUNT]
    if (count > MAX_BODY_JOINTS or len(raw) != BASE_SIZE + count * BODY.size
            or bool(count) != bool(flags & 1)):
        raise ValueError('Invalid CS3 body length or flags')
    _, clock_flags, generation = CLOCK.unpack_from(raw, len(raw) - CLOCK.size)
    now_us = time.time_ns() // 1000 if now_us is None else now_us
    if (not clock_flags & 1 or clock_flags & ~31 or not generation or not stamp
            or not -200_000 <= now_us - stamp <= 500_000):
        raise ValueError('Unmapped or stale CS3 clock')
    if not all(map(math.isfinite, head)):
        raise ValueError('Invalid CS3 headset pose')
    hands = []
    for off in (HEADER.size, HEADER.size + HAND.size):
        status, reserved, pressed, touched, *values = HAND.unpack_from(raw, off)
        # Require active, position valid, orientation valid and tracked on both
        # hands. A disappearing controller is not a button release.
        if (status & ~15 or reserved or (require_both and status != 15)
                or not all(map(math.isfinite, values)) or not 0 <= values[1] <= 1):
            raise ValueError('Incomplete CS3 controller tracking or invalid grip')
        hands.append((pressed, values[1], status == 15, touched, max(abs(values[2]), abs(values[3])) <= .20))
    for i in range(count):
        if not all(map(math.isfinite, BODY.unpack_from(raw, BODY_COUNT + 1 + i * BODY.size)[1:])):
            raise ValueError('Invalid CS3 body pose')
    (left, gl, lt, lc, ls), (right, gr, rt, rc, rs) = hands
    return Snapshot(mode, flags, seq, stamp, generation, left, right, gl, gr, (lt, rt), (lc, rc), ls and rs)


class SnapshotStream:
    """Return (sample, discontinuity), ignoring duplicate and out-of-order input."""

    def __init__(self, timeout=0.75):
        self.timeout = timeout
        self.previous = None
        self.last_rx = None

    def read(self, data, now, *, now_us=None, require_both=True):
        sample = decode_snapshot(data, now_us=now_us, require_both=require_both)
        old = self.previous
        reset = old is None or now - self.last_rx > self.timeout or sample.generation != old.generation
        if not reset and (sample.sequence <= old.sequence or sample.captured_us <= old.captured_us):
            return None
        # CS3 sequence numbers can skip while captures remain only 11 ms apart.
        # Do not cancel a real press just because another packet was not delivered.
        gap = (reset or sample.mode != old.mode or sample.buttons_live != old.buttons_live
               or sample.captured_us - old.captured_us > 150_000 or now - self.last_rx > .15)
        self.previous, self.last_rx = sample, now
        return sample, gap


class FactoryGestures:
    """One action on a genuine face release, using the capture clock of the headset.

    A neutral sample in the *same* posture and episode state must precede the
    press. Changing grip while B is down cannot turn a save into a reset.
    """

    def __init__(self, hold_sec=DEFAULT_HOLD_SEC, subtask_hold_sec=None):
        self.hold_us = round(hold_sec * 1_000_000)
        self.subtask_hold_us = None if subtask_hold_sec is None else round(subtask_hold_sec * 1_000_000)
        self.reset()

    def reset(self):
        self.context = self.down = None
        self.neutral = False

    def update(self, frame, state):
        face, posture = frame.face, frame.posture
        if (not state or not all(frame.tracked) or not frame.buttons_live or not posture
                or face == RIGHT_A | RIGHT_B or (posture == 'released' and not frame.sticks_centered)):
            self.reset()
            return None
        context = (posture, state, frame.mode)
        if self.context != context:
            self.reset()
            self.context = context
        if face:
            if self.neutral:
                self.down = (face, frame.captured_us)
                self.neutral = False
            elif self.down and self.down[0] != face:
                self.reset()  # No neutral sample between two different face buttons.
            return None
        down, self.down = self.down, None
        self.neutral = True
        if down is None:
            return None
        button, pressed_at = down
        held_us = frame.captured_us - pressed_at
        if held_us < 40_000:
            return None
        if posture == 'released':
            return 'reset' if state == 'paused' and button == RIGHT_B and held_us >= self.hold_us else None
        if button == RIGHT_A:
            if state in ('idle', 'paused'):
                return 'start' if held_us < self.hold_us else None
            if state in ('recording', 'invalid', 'truncated') and held_us >= self.hold_us:
                return 'discard'
        elif state == 'truncated':
            return 'save'
        elif state == 'recording':
            if self.subtask_hold_us is not None and held_us < self.subtask_hold_us:
                return 'mark_subtask'
            return 'save'
        return None
