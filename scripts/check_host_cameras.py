"""Observe and decode changing RGB frames; do not publish, record or start camera producers."""
import logging
import os
from pathlib import Path
import sys
import time

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from collector.sensors.alshm_camera import AlshmCameraReader
from collector.sensors.jpeg_decoding import decode_camera_jpegs, select_jpeg_decoder
from collector.sensors.shm_camera import frame_to_hwc


def observe(seconds=4):
    names = ("rgbd_head_color", "hand_left", "hand_right")
    readers, last, failures = {}, {}, {}
    counts = dict.fromkeys(names, 0)
    decoder = select_jpeg_decoder(os.getenv("JPEG_DECODER", "auto"), "cuda:0", logging.getLogger("camera-check"))
    try:
        for name in names:
            try:
                readers[name] = AlshmCameraReader([name])
            except (RuntimeError, ValueError, OSError) as exc:
                failures[name] = str(exc)
        end = time.monotonic() + seconds
        while time.monotonic() < end and any(n not in failures and counts[n] < 3 for n in readers):
            for n, reader in readers.items():
                if n in failures or counts[n] >= 3:
                    continue
                try:
                    for row in reader.read_frames():
                        name, _, f, arrived = row
                        if (name != n or f.timestamp_ns <= last.get(n, 0)
                                or abs(arrived - f.timestamp_ns / 1e9) > 1):
                            continue
                        images = decode_camera_jpegs([row], set(), decoder)
                        rgb = images[id(f)] if id(f) in images else frame_to_hwc(f, False, rgb=True)
                        if rgb.shape != (f.height, f.width, 3) or str(rgb.dtype) != "uint8":
                            raise ValueError("Invalid RGB image")
                        last[n], counts[n] = f.timestamp_ns, counts[n] + 1
                except (RuntimeError, ValueError, OSError) as exc:
                    failures[n] = str(exc)
            time.sleep(.005)
    finally:
        for reader in readers.values():
            reader.close()
    for n in names:
        print(f"{n}: " + (f"OBSERVED ({counts[n]} fresh decoded frames)" if counts[n] >= 3 and n not in failures
                            else "NOT VERIFIED: " + failures.get(n, f"only {counts[n]} fresh decoded frames")), flush=True)
    return all(v >= 3 for v in counts.values()) and not failures


if __name__ == "__main__":
    sys.exit(0 if observe() else 1)
