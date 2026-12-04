"""Local-only playback of the Collector's NDJSON speech protocol."""
from contextlib import contextmanager
import json
from pathlib import Path
import queue
import re
import shlex
import shutil
import subprocess
import sys
import threading
import time

ADAPTER = Path(__file__).resolve().parents[1] / 'collector_pc_speech.py'


def voice():
    if sys.platform == 'darwin' and shutil.which('say'):
        voices = subprocess.check_output(['say', '-v', '?'], text=True, timeout=4)
        match = re.search(r'^(.+?)\s+zh[_-](?:CN|TW)\s+', voices, re.M)
        if match:
            return ['say', '-v', match[1].strip()]
    elif shutil.which('spd-say'):
        try:
            listing = subprocess.check_output(['spd-say', '-L'], text=True, timeout=4, stderr=subprocess.DEVNULL)
        except (OSError, subprocess.SubprocessError):
            listing = ''
        for language in ('zh-CN', 'cmn', 'zh', 'zh-TW'):
            if re.search(r'\s' + language + r'\s', listing, re.I):
                return ['spd-say', '-w', '-l', language]
    if shutil.which('espeak-ng'):
        return ['espeak-ng', '-v', 'cmn']
    raise RuntimeError('No local Chinese TTS engine. Install Speech Dispatcher or espeak-ng on Linux, or a Chinese voice on macOS.')


def speak(command, text):
    # One literal argument (also safe for a phrase beginning with a dash).
    result = subprocess.run([*command, ' ' + text], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL, timeout=12)
    if result.returncode:
        raise RuntimeError(f'{command[0]} exited with {result.returncode}; check the local voice and sound output.')


def cues(stream, base, mode):
    session = last_id = None
    seq = 0
    while raw := stream.readline(65537):
        if len(raw) > 65536:
            raise ValueError('Oversized speech packet')
        packet = json.loads(raw)
        seq += 1
        if not isinstance(packet, dict):
            raise ValueError('Malformed speech packet')
        kind = packet.get('kind')
        if kind == 'error':
            raise ValueError(str(packet.get('text', 'Remote speech reader failed'))[:200])
        if packet.get('version') != 1 or packet.get('seq') != seq:
            raise ValueError('Speech stream version or sequence changed')
        if seq == 1:
            session = packet.get('session_id')
            if (kind != 'connected' or not isinstance(session, str) or not session
                    or packet.get('base_dir') != base or packet.get('mode') != mode):
                raise ValueError('Speech source does not match the confirmed session')
        elif packet.get('session_id') != session:
            raise ValueError('Speech session changed')
        elif kind == 'ended':
            return
        elif kind == 'speech':
            event, text = packet.get('id'), packet.get('text')
            if not isinstance(event, str) or not event or not isinstance(text, str) or not text or len(text) > 1024:
                raise ValueError('Malformed speech event')
            if event != last_id:
                yield text
            last_id = event
        elif kind != 'heartbeat':
            raise ValueError('Unexpected speech packet')
    raise EOFError('Speech stream disconnected; use the collection terminal to verify results.')


def warn(exc):
    print(f'Workstation speech unavailable: {exc} Collection controls are unchanged.', file=sys.stderr, flush=True)


@contextmanager
def feedback(conn, base, mode, launch_id, command):
    """An independent SSH channel, reader and bounded audio queue; never owns the PTY."""
    source = 'vr' if mode in ('vr', 'subtask') else 'recorder'
    remote = shlex.join(['python3', '-IBu', '-', '--base-dir', base, '--launch-id', launch_id, '--source-mode', source])
    try:
        # Send the self-contained reader, not an installation or a change to the robot checkout.
        with ADAPTER.open('rb') as program:
            proc = subprocess.Popen([*conn.session(), '-T', conn.host, remote], stdin=program, stdout=subprocess.PIPE)
    except OSError as exc:
        warn(exc)
        yield
        return

    waiting = queue.Queue(maxsize=12)
    finished, muted = threading.Event(), threading.Event()

    def read():
        try:
            for text in cues(proc.stdout, base, source):
                if not muted.is_set():
                    waiting.put_nowait((time.monotonic(), text))
        except queue.Full:
            muted.set()
            warn('Audio queue full; stopped instead of speaking stale cues.')
        except (EOFError, OSError, ValueError) as exc:
            muted.set()
            warn(exc)
        finally:
            finished.set()
            proc.stdout.close()

    def play():
        try:
            while not muted.is_set() and not (finished.is_set() and waiting.empty()):
                try:
                    stamp, text = waiting.get(timeout=.1)
                except queue.Empty:
                    continue
                if time.monotonic() - stamp > 10:
                    raise RuntimeError('Audio is too far behind live collection.')
                speak(command, text)
        except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
            muted.set()
            warn(exc)

    reader = threading.Thread(target=read, name='speech-reader', daemon=True)
    player = threading.Thread(target=play, name='local-voice', daemon=True)
    reader.start()
    player.start()
    try:
        yield
    finally:
        # The recorder is already finished. Allow the read-only observer to
        # drain final log lines; a failed launch may never create a recorder.
        try:
            proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        reader.join()
        player.join()
