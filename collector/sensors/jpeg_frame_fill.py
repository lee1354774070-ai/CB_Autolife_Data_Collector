"""Episode-local provenance for one explicitly allowed, causal peer-camera hold."""
from pathlib import Path

from collector.storage.episode_storage import durable_json


class JpegFrameFill:
    def __init__(self):
        self.reset()

    def reset(self):
        self.previous = {}  # Last written genuine peer images, by reference (no pixel copies).
        self.fault_id = None
        self.record = None

    def resolve(self, camera, anchor_camera, anchor, marker, index, started, now, max_age):
        prior = self.previous.get(camera)
        if (not prior or prior[0] != index - 1 or index < 1 or self.record is not None
                or marker.bad_jpeg_id is None or marker.bad_jpeg_id != self.fault_id or camera == anchor_camera):
            raise ValueError('no immediately preceding genuine row in this episode')
        source = prior[1]
        if (None in (source.source_ns, anchor.source_ns, marker.source_ns) or source.bad_jpeg_id is not None
                or source.image_hwc is None or source.source_ns >= marker.source_ns
                or source.stamp_sec < started or marker.stamp_sec < started
                or source.native_size != marker.native_size):
            raise ValueError('unverified source time, episode boundary or dimensions')
        delta = source.source_ns - anchor.source_ns
        if not -40_000_000 <= delta <= 0 or not 0 <= now - source.received_sec <= max_age:
            raise ValueError(f'previous image is noncausal, stale or outside 40 ms ({delta / 1e6:+.3f} ms)')
        return source, dict(method='previous_valid', camera=camera, anchor_camera=anchor_camera,
            frame_index=index, source_frame_index=index-1, diagnostic_id=self.fault_id,
            anchor_stamp_ns=anchor.source_ns, bad_stamp_ns=marker.source_ns, source_stamp_ns=source.source_ns,
            source_minus_anchor_ms=delta/1e6, bad_minus_anchor_ms=(marker.source_ns-anchor.source_ns)/1e6)


def write_fill_manifest(root, episode_index, frames, record):
    if record is None:
        return
    if not 0 < record['frame_index'] < frames or record['source_frame_index'] != record['frame_index'] - 1:
        raise ValueError('JPEG fill frame index does not belong to this episode')
    path = Path(root) / 'annotations/jpeg_repairs' / f'episode_{episode_index:06d}.json'
    if path.exists():
        raise FileExistsError(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    durable_json(path, dict(version=1, episode_index=episode_index, frames=frames, repairs=[record]))
