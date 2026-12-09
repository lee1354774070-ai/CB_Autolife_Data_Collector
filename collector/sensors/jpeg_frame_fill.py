"""Bounded causal camera repair. Planning a row never advances capture state."""
from dataclasses import dataclass
from itertools import chain
from pathlib import Path

from collector.storage.episode_storage import durable_json


NS = 1_000_000_000
RGBD = ("rgbd_head_color", "rgbd_head_depth")
MAX_RUN = 3


class CameraGap(ValueError):
    """The next row cannot be reconstructed; earlier accepted rows are intact."""


@dataclass
class RowImages:
    images: dict
    repairs: dict


class JpegFrameFill:
    def __init__(self, fps):
        self.fps = fps
        self.limit_ns = min(100_000_000, round(MAX_RUN * NS / fps))
        self.reset()

    def reset(self):
        self.history = {}  # Only genuine camera packets, never synthetic timestamps.
        self.runs = {}
        self.counts = {}
        self.peaks = {}
        self.records = []
        self.truncation = None
        self.clock_origin = None
        self.clock_slots = 0

    def missing_slot(self, reference, waiting, now, wait_sec, ratio):
        """Return a missing nominal slot, without consuming a later real anchor.

        With no ready reference, wait for camera jitter AND the normal matching
        window. Round from the last real clock packet, not cumulatively per row.
        """
        if self.clock_origin is None:
            return None
        target = self.clock_origin + round((self.clock_slots + 1) * NS / self.fps)
        if reference is not None:
            stamp = reference.source_ns
            if stamp is not None and stamp - target > ratio * NS / self.fps:
                return target
        elif not waiting and now >= target / NS + wait_sec + ratio / self.fps:
            return target
        return None

    def plan(self, matches, buffers, target, ref, virtual, index, started, now,
             normal_delta, max_age, same_authority=None):
        """Keep normal matches; resolve exceptions against one common time window."""
        images, repairs = {}, {}
        reasons = {}
        for name, sample in matches.items():
            if name == ref and virtual:
                reasons[name] = 'reference_gap'
            elif sample is None:
                reasons[name] = 'missing_camera'
            elif sample.bad_jpeg_id is not None:
                if sample.source_ns is None:
                    raise CameraGap(f'{name}: damaged packet has no comparable timestamp')
                reasons[name] = 'bad_jpeg'
            elif target is not None and sample.source_ns is not None and abs(sample.source_ns-target) > normal_delta * NS:
                reasons[name] = 'unsynchronized_camera'
            elif name in self.history and sample.source_ns is not None and sample.source_ns <= self.history[name][1].source_ns:
                reasons[name] = 'repeated_source'
        paired = all(name in matches for name in RGBD)
        groups = [(n,) for n in matches if not paired or n not in RGBD]
        if paired:
            groups.append(RGBD)
            a, b = (matches[n] for n in RGBD)
            if a is None or b is None or a.source_ns is None or a.source_ns != b.source_ns:
                reasons.setdefault(RGBD[0], 'rgbd_pair_mismatch')

        def hold(group, reason):
            if target is None:
                raise CameraGap('reference has no comparable source timestamp')
            options = []
            for name in group:
                if self.runs.get(name, 0) >= MAX_RUN:
                    raise CameraGap(f'{name}: more than {MAX_RUN} consecutive repaired rows')
                previous = self.history.get(name)
                candidate = matches[name]
                expected = candidate.native_size if candidate is not None else None
                if expected is None and previous:
                    expected = previous[1].native_size
                available = {}
                for row, sample in chain((previous,) if previous else (), ((None, s) for s in buffers[name])):
                    stamp = sample.source_ns
                    if (stamp is None or sample.image_hwc is None or sample.bad_jpeg_id is not None
                            or not 0 <= target-stamp <= self.limit_ns or stamp < started
                            or (previous is not None and stamp < previous[1].source_ns)
                            # The source was intentionally held for this interval;
                            # do not charge it twice against the processing-age guard.
                            or not 0 <= now-sample.received_sec <= max_age + (target-stamp)/NS
                            or (expected is not None and sample.native_size != expected)):
                        continue
                    available.setdefault(stamp, (row, sample))
                options.append(available)
            # A head color/depth hold must select the same genuine publication.
            common = set(options[0]).intersection(*options[1:])
            stamp = (max(common, default=None) if same_authority is None else
                     next((s for s in sorted(common, reverse=True) if same_authority(s, target)), None))
            if stamp is None:
                raise CameraGap(f'{"/".join(group)}: no eligible past exposure ({reason})')
            for name, options_for_camera in zip(group, options):
                row, images[name] = options_for_camera[stamp]
                candidate = matches[name]
                repairs[name] = dict(camera=name, reason=reasons.get(name, reason), frame_index=index,
                    anchor_camera=ref, anchor_stamp_ns=target, source_stamp_ns=stamp,
                    source_frame_index=row, source_minus_anchor_ms=(stamp-target)/1e6,
                    candidate_stamp_ns=candidate.source_ns if candidate is not None else None,
                    diagnostic_id=candidate.bad_jpeg_id if candidate is not None else None)

        for group in groups:
            reason = next((reasons[n] for n in group if n in reasons), None)
            if reason:
                hold(group, reason)
            else:
                images.update((n, matches[n]) for n in group)
        # A normal future peer and a causal hold can each be close to the
        # anchor yet be too far apart. Try causal peers before stopping.
        if target is None or any(s.source_ns is None for s in images.values()):
            if repairs:
                raise CameraGap('cannot verify all source timestamps on a repaired row')
            return RowImages(images, repairs)
        while True:
            stamps = [target, *(s.source_ns for s in images.values())]
            if max(stamps)-min(stamps) <= self.limit_ns:
                break
            group = next((g for g in groups if g[0] not in repairs
                          and images[g[0]].source_ns > min(stamps) + self.limit_ns), None)
            if group is None:
                raise CameraGap('camera row exceeds the timestamp span limit')
            hold(group, 'row_time_span')
        return RowImages(images, repairs)

    def commit(self, plan, target, virtual, index):
        if virtual:
            self.clock_slots += 1
        else:
            self.clock_origin, self.clock_slots = target, 0
        for name, sample in plan.images.items():
            rec = plan.repairs.get(name)
            if sample.source_ns is not None:
                self.history[name] = (rec['source_frame_index'] if rec else index, sample)
            else:
                self.history.pop(name, None)
            self.runs[name] = self.runs.get(name, 0) + 1 if rec else 0
            if rec:
                self.counts[name] = self.counts.get(name, 0) + 1
                self.peaks[name] = max(self.peaks.get(name, 0), self.runs[name])
                self.records.append(rec)

    def summary(self):
        return {n: dict(filled=self.counts.get(n, 0), max_consecutive=self.peaks.get(n, 0)) for n in self.runs}

    def audit(self):
        if self.records or self.truncation:
            return dict(version=2, repairs=self.records, cameras=self.summary(), truncation=self.truncation)
        return None


def write_fill_manifest(root, episode_index, frames, audit):
    if audit is None:
        return
    if 'version' not in audit:  # An already queued save from the preceding release.
        audit = dict(version=1, repairs=[audit])
    for r in audit['repairs']:
        i, source = r['frame_index'], r['source_frame_index']
        if not 0 <= i < frames or (source is not None and not 0 <= source < i):
            raise ValueError('camera repair does not belong to this episode')
    path = Path(root) / 'annotations/jpeg_repairs' / f'episode_{episode_index:06d}.json'
    if path.exists():
        raise FileExistsError(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    durable_json(path, dict(audit, episode_index=episode_index, frames=frames))
