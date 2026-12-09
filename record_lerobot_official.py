#!/usr/bin/env python3
"""Record Autolife ROS2 topics into an official LeRobotDataset v3 dataset.

The default robot schema is 16 dimensions (two 7-DoF arms and two grippers).
Head (3), upper-waist (2), or waist/leg (4) groups can be appended. Joint-based
action modes use the exact same names and ordering as ``observation.state`` so
LeRobot's index-wise relative-action transform remains physically meaningful.

RGB frames are stored as ordinary LeRobot video features.  With LeRobot 0.6 or
newer, the optional uint16 depth stream is stored through the native depth-video
pipeline, preserving physical depth instead of converting it to an 8-bit image.

Batch collection behavior:
* start   -> begin accumulating a new episode buffer
* save    -> save current episode buffer into the same dataset root
* discard -> drop current episode buffer and keep the dataset untouched
* quit    -> save pending frames (if any) and stop the whole recording session

Rows follow the reference camera clock. Optional bounded camera repair can
reconstruct a missing clock slot; telemetry and action always use the row's
target time, never the timestamp of borrowed pixels.
"""

from __future__ import annotations

import argparse
import fcntl
import gc
import inspect
import json
import os
import signal
import threading
import time
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from queue import Empty, SimpleQueue
from typing import Any

from collector.recorder_config import TOPIC_NODE_ID, parse_args
from collector_pc_speech import emit_receipt

# Validate standalone invocations (including help) before any ROS/ML imports.
if __name__ == "__main__":
    _cli_args = parse_args()

import cv2
import numpy as np
import rclpy
try:
    from lerobot.datasets import LeRobotDataset
except ImportError:
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
try:
    from lerobot.configs import RGBEncoderConfig
except ImportError:
    RGBEncoderConfig = None
try:
    from lerobot.configs import DepthEncoderConfig
except ImportError:
    DepthEncoderConfig = None
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from collector.sensors.camera_config import CAMERA_SPECS, COLLECTION_HEIGHT, COLLECTION_WIDTH, DEFAULT_DEPTH_CAMERA_TOPICS
from collector.schema.robot_schema import RobotSchema, build_robot_schema, parse_gripper_command
from dagger.labels import (
    DaggerLabels, features_for_actions as dagger_features, timestamp_ns as dagger_timestamp_ns,
    validate_features as validate_dagger_features, success_annotation,
)
from collector.storage.episode_storage import EpisodeStore, StorageBudget, StorageLimitError
from collector.storage.first_frames import stage_first_frames
from collector.schema.eef_schema import (
    EEF_NAMES, SCHEMA_PATH, EefSyncError, capture_schema, parse_eef_pose,
    synchronized_pose, validate_layout,
)
from subtask_annotations import (
    SUBTASK_FEATURE, SubtaskAnnotations, check_pending_annotations, prepare_annotation,
)
from collector.sensors.shm_camera import (
    EPOCH_NS_MAX, EPOCH_NS_MIN, ShmCameraReader, frame_to_hwc, read_shm_frame, read_shm_metadata, shm_timestamp_sec,
)
from collector.sensors.jpeg_decoding import JpegFailureDiagnostics, decode_camera_jpegs, is_bad_jpeg_error, isolate_bad_jpegs, select_jpeg_decoder
from collector.sensors.jpeg_frame_fill import CameraGap, JpegFrameFill, write_fill_manifest
from collector.sensors.time_sync import (
    camera_sample_for_adjacent_frames,
    frame_interval_error_ratio,
    latest_at_or_before,
    linear_interpolation_alpha,
    nearest_sample,
    oldest_ready_sample,
    payload_timestamp_sec,
    telemetry_timestamps,
    surrounding_samples,
)
from collector.storage.video_encoding import accelerated_rgb_encoding, select_encoder, validate_resume_encoding


@dataclass
class ImageSample:
    image_hwc: np.ndarray | None
    stamp_sec: float
    received_sec: float
    width: int
    height: int
    is_depth_map: bool
    source_ns: int | None = None
    native_size: tuple[int, int] | None = None
    bad_jpeg_id: int | None = None


@dataclass(frozen=True)
class TimedSample:
    """Parsed telemetry value with source/aligned and local receive times."""

    value: Any
    stamp_sec: float
    received_sec: float


@dataclass(frozen=True)
class StateSample:
    """State and status-target action parsed from one atomic status packet."""

    state: np.ndarray
    status_target_action: np.ndarray | None
    stamp_sec: float
    received_sec: float


def write_json_atomic(path: Path, payload: dict[str, Any]) -> None:
    """Replace a small JSON IPC file without exposing a partial document."""

    path.parent.mkdir(parents=True, exist_ok=True)
    temporary_path = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    temporary_path.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
    os.replace(temporary_path, path)


def parse_json_payload(text: str) -> Any | None:
    if not text:
        return None
    brace = text.find("{")
    bracket = text.find("[")
    if brace >= 0 and bracket >= 0:
        start = min(brace, bracket)
    elif brace >= 0:
        start = brace
    elif bracket >= 0:
        start = bracket
    else:
        return None
    try:
        return json.loads(text[start:])
    except json.JSONDecodeError:
        return None


def parse_gripper_action(obj: Any) -> tuple[float | None, float | None] | None:
    """Keep a gripper command only when it controls at least one gripper."""

    values = parse_gripper_command(obj)
    return values if any(value is not None for value in values) else None


def ros_stamp_to_sec(msg: Image) -> float:
    stamp = msg.header.stamp
    if stamp.sec == 0 and stamp.nanosec == 0:
        return time.time()
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def image_msg_to_hwc(msg: Image, is_depth_map: bool) -> np.ndarray:
    """Convert a ROS Image to LeRobot's HWC representation.

    ROS rows may contain padding, so conversion honors ``msg.step`` instead of
    blindly reshaping the complete byte buffer.  Depth remains uint16 in sensor
    units (millimetres on robot 283); LeRobot 0.6 performs its own quantization.
    """

    required_bytes = msg.height * msg.step
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if raw.size < required_bytes:
        raise ValueError(f"image buffer has {raw.size} bytes, expected at least {required_bytes}")
    rows = raw[:required_bytes].reshape(msg.height, msg.step)

    if is_depth_map:
        if msg.encoding not in ("16UC1", "mono16"):
            raise ValueError(f"depth camera requires 16UC1/mono16, got {msg.encoding}")
        row_bytes = msg.width * 2
        packed = np.ascontiguousarray(rows[:, :row_bytes])
        byte_order = ">u2" if msg.is_bigendian else "<u2"
        return packed.view(byte_order).reshape(msg.height, msg.width, 1).astype(np.uint16, copy=False)

    if msg.encoding not in ("rgb8", "bgr8"):
        raise ValueError(f"RGB camera requires rgb8/bgr8, got {msg.encoding}")
    row_bytes = msg.width * 3
    image = rows[:, :row_bytes].reshape(msg.height, msg.width, 3)
    if msg.encoding == "bgr8":
        image = image[..., ::-1]
    return np.ascontiguousarray(image)


def standard_camera_image(image: np.ndarray, width: int, height: int, is_depth: bool) -> np.ndarray:
    """Letterbox RGB and depth identically in space and preserve depth samples."""

    channels = 1 if is_depth else 3
    dtype = np.uint16 if is_depth else np.uint8
    if min(width, height) <= 0 or image.shape != (height, width, channels) or image.dtype != dtype:
        raise ValueError(f"declared {width}x{height}x{channels}, received {image.shape} {image.dtype}")
    if (width, height) == (COLLECTION_WIDTH, COLLECTION_HEIGHT):
        return image

    scale = min(COLLECTION_WIDTH / width, COLLECTION_HEIGHT / height)
    resized_width = max(1, round(width * scale))
    resized_height = max(1, round(height * scale))
    interpolation = cv2.INTER_NEAREST_EXACT if is_depth else cv2.INTER_AREA
    resized = cv2.resize(image, (resized_width, resized_height), interpolation=interpolation)
    resized = resized.reshape(resized_height, resized_width, channels)
    if (resized_width, resized_height) == (COLLECTION_WIDTH, COLLECTION_HEIGHT):
        return resized

    # Zero is the sensor's invalid depth value.
    output = np.zeros((COLLECTION_HEIGHT, COLLECTION_WIDTH, channels), dtype=dtype)
    top = (COLLECTION_HEIGHT - resized_height) // 2
    left = (COLLECTION_WIDTH - resized_width) // 2
    output[top:top + resized_height, left:left + resized_width] = resized
    return output


def dataset_features(
    active_images: dict[str, ImageSample],
    state_names: tuple[str, ...],
    action_names: tuple[str, ...] | list[str],
    with_subtasks: bool = False,
    with_dagger: bool = False,
    hand_features: dict[str, dict[str, Any]] | None = None,
) -> dict[str, dict[str, Any]]:
    """Create metadata directly from the resolved schema and live cameras."""

    features: dict[str, dict[str, Any]] = {
        "observation.state": {"dtype": "float32", "shape": (len(state_names),), "names": list(state_names)},
        "action": {"dtype": "float32", "shape": (len(action_names),), "names": list(action_names)},
    }
    if with_subtasks:
        features["subtask_index"] = dict(SUBTASK_FEATURE)
    if with_dagger:
        features.update(dagger_features(action_names))
    if hand_features:
        features.update(hand_features)
    for camera_name, latest in active_images.items():
        feature = {
            "dtype": "video",
            "shape": (latest.height, latest.width, 1 if latest.is_depth_map else 3),
            "names": ["height", "width", "channel"],
        }
        if latest.is_depth_map:
            feature["info"] = {"is_depth_map": True, "video.output_unit": "mm"}
        features[f"observation.images.{camera_name}"] = feature
    return features


def call_lerobot_dataset(method: Any, **kwargs: Any) -> LeRobotDataset:
    supported = inspect.signature(method).parameters
    return method(**{key: value for key, value in kwargs.items() if key in supported})


def make_rgb_encoder(args: argparse.Namespace) -> Any | None:
    if RGBEncoderConfig is None:
        return None
    kwargs: dict[str, Any] = {"vcodec": args.vcodec}
    if args.video_crf is not None:
        kwargs["crf"] = args.video_crf
    if args.video_preset is not None:
        kwargs["preset"] = args.video_preset
    if args.video_gop is not None:
        kwargs["g"] = args.video_gop
    return RGBEncoderConfig(**kwargs)


def make_depth_encoder(args: argparse.Namespace) -> Any | None:
    """Build LeRobot 0.6's native depth encoder only when depth is requested."""

    if not args.with_depth:
        return None
    if DepthEncoderConfig is None:
        raise RuntimeError(
            "Depth recording requires LeRobot >= 0.6 with DepthEncoderConfig. "
        )
    tuning = {}
    if args.depth_vcodec == "hevc":
        # x265 ignores the general encoder thread setting. Every mode must
        # leave CPU capacity for vision/teleoperation; retain lossless depth.
        workers = getattr(args, 'depth_encoder_threads', 2)
        tuning = dict(preset="ultrafast", extra_options={
            "x265-params": f"lossless=1:pools={workers}:frame-threads=1:bframes=0:scenecut=0"})
    return DepthEncoderConfig(
        vcodec=args.depth_vcodec,
        depth_min=args.depth_min,
        depth_max=args.depth_max,
        shift=args.depth_shift,
        use_log=args.depth_use_log,
        **tuning,
    )


class OfficialLeRobotRecorder(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__("official_lerobot_recorder")
        self.args = args
        self.subtasks = SubtaskAnnotations(args.subtasks)
        # Only an unresolved publication latches the session. Ordinary write
        # failures invalidate the private workspace, which can be discarded.
        self.background_saves = None
        self.active_episode_index = None
        self.save_failed = False
        self.episode_store = None
        self.storage_budget = None
        # Mid-episode acknowledgements may live on NAS. Keep their file I/O off
        # the frame/ROS thread; one outstanding receipt also bounds the queue.
        self.mark_status_writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix="subtask_receipt")
        self.mark_status_future = None
        self.receipt_writer_closed = False
        self.pending_start_payload = None
        self.schema: RobotSchema = build_robot_schema(
            with_head=args.with_head,
            with_waist=args.with_waist,
            with_upper_waist=args.with_upper_waist,
        )
        self.state_names = self.schema.names + (EEF_NAMES if args.with_eef_state else ())
        self.action_names = self.schema.names + (EEF_NAMES if args.with_eef_action else ())
        self.dagger = (DaggerLabels(args.sync_signal_buffer_size, action_names=self.action_names)
                       if getattr(args, "dagger", False) else None)
        self.capture_layout = capture_schema(
            self.schema.names, with_state=args.with_eef_state, with_action=args.with_eef_action,
            state_topic=args.state_eef_topic, action_topic=args.action_eef_topic, action_mode=args.action_mode)
        self.dataset: LeRobotDataset | None = None
        self.active_cameras: list[str] = []
        self.channel_first_cameras: set[str] = set()
        self.stop_requested = False
        self.is_recording = False
        # ``frames_written`` includes all episodes already present when a
        # dataset is resumed.  Keep a separate session counter for live FPS;
        # otherwise a large historical dataset makes the reported rate huge.
        self.frames_written = 0
        self.session_frames_written = 0
        self.record_ticks_waited = 0
        self.episodes_invalidated = 0
        self.image_buffer_overflows = 0
        self.current_episode_frames = 0
        self.saved_episodes = 0
        self.discarded_episodes = 0
        self.task_episode_counts: Counter[str] = Counter()
        self.session_saved_by_task: Counter[str] = Counter()
        self.session_discarded_by_task: Counter[str] = Counter()
        self.last_progress = time.time()
        self.last_progress_frame_count = 0
        self.started_sec = time.time()
        self.sync_log = None
        self.sync_log_failed = False
        self.control_queue: SimpleQueue[str] = SimpleQueue()
        self.motion_lock_path: Path | None = (
            Path(args.motion_lock_file).expanduser().resolve()
            if args.motion_lock_file
            else None
        )
        self.motion_lock_handle = None
        if self.motion_lock_path is not None:
            self.motion_lock_path.parent.mkdir(parents=True, exist_ok=True)
            self.motion_lock_handle = self.motion_lock_path.open("a+", encoding="utf-8")
            self.get_logger().info(f"motion lock file: {self.motion_lock_path}")

        self.latest_images: dict[str, ImageSample] = {}
        # Images are large, so their buffers are deliberately short. Telemetry
        # buffers are inexpensive and longer to tolerate different ROS rates.
        self.image_buffers: dict[str, deque[ImageSample]] = {
            name: deque(maxlen=args.sync_image_buffer_size) for name in args.cameras
        }
        self.state_buffer: deque[StateSample] = deque(maxlen=args.sync_signal_buffer_size)
        self.eef_state_buffer: deque[TimedSample] = deque(maxlen=args.sync_signal_buffer_size)
        self.action_body_buffer: deque[TimedSample] = deque(maxlen=args.sync_signal_buffer_size)
        self.action_gripper_buffer: deque[TimedSample] = deque(maxlen=args.sync_signal_buffer_size)
        self.action_eef_buffer: deque[TimedSample] = deque(maxlen=args.sync_signal_buffer_size)
        self.sync_reference_camera: str | None = None
        self.last_reference_stamp_sec: float | None = None
        self.last_episode_anchor_stamp_sec: float | None = None
        self.episode_invalid = False
        self.episode_invalid_reason: str | None = None
        self.state_ready_written = False
        self.control_thread: threading.Thread | None = None
        self.last_shm_timestamps: dict[str, int] = {}
        self.reported_image_overflows: set[str] = set()
        self.shm_readers = ({name: ShmCameraReader(CAMERA_SPECS[name]) for name in args.cameras}
                            if args.image_source == 'shm' else {})
        self.alshm_reader = None
        self.head_cadence = None
        self._pending_sdk_head = None  # (anchor timestamp, monotonic retry deadline)
        self._last_catchup_anchor = None
        self._catchup_attempts = 0
        self._camera_choices = {name: deque(maxlen=8) for name in args.cameras}
        self.hand_sensors = None
        self.tactile_events = None
        self.hardware_video_encoder = None
        # Delay CUDA imports/probing until telemetry is ready. The launcher
        # waits for state before starting cameras; GPU startup must not consume
        # that state-ready deadline or place CPU warmup frames in a GPU session.
        self.jpeg_decoder = None
        self.jpeg_failures = JpegFailureDiagnostics(args.output_dir)
        self.jpeg_fill = JpegFrameFill(args.fps) if args.allow_jpeg_frame_fill else None
        self.image_decoding = {
            'image_source': args.image_source, 'requested_backend': args.jpeg_decoder,
            'backend': 'upstream_ros' if args.image_source == 'ros' else 'pending',
            'device': None,
        }

        image_qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        if args.image_source == "ros":
            for name, topic in args.cameras.items():
                is_depth_map = name in args.depth_cameras
                self.create_subscription(Image, topic, self._make_image_cb(name, is_depth_map), image_qos)
                camera_type = "depth" if is_depth_map else "RGB"
                self.get_logger().info(f"{camera_type} camera {name}: ROS topic {topic}")
        else:
            for name in args.cameras:
                source = ("SDK 3.x ALSHM" if args.image_source == "alshm"
                          else f"direct SHM ({CAMERA_SPECS[name].buffer_path})")
                self.get_logger().info(
                    f"{'depth' if name in args.depth_cameras else 'RGB'} camera {name}: {source}"
                )

        self.create_subscription(String, args.state_topic, self._state_ros_cb, 20)
        if args.action_mode == "joint":
            self.create_subscription(String, args.action_arm_topic, self._action_arm_cb, 20)
            self.create_subscription(String, args.action_gripper_topic, self._action_gripper_cb, 20)
        if args.with_eef_state:
            self.create_subscription(String, args.state_eef_topic, self._state_eef_ros_cb, 20)
            self.get_logger().info(f"EEF state topic: {args.state_eef_topic}")
        if args.with_eef_action:
            self.create_subscription(String, args.action_eef_topic, self._action_eef_ros_cb, 20)
            self.get_logger().info(f"EEF action topic: {args.action_eef_topic}")
        self.get_logger().info(f"state topic: {args.state_topic}")
        self.get_logger().info(f"state/action joints ({self.schema.size}): {', '.join(self.schema.names)}")
        self.get_logger().info(f"action mode: {args.action_mode}")
        if args.standard_camera_resolution:
            self.get_logger().info(f"collection image resolution: {COLLECTION_WIDTH}x{COLLECTION_HEIGHT} (RGB and depth)")
        if args.action_mode == "status_target":
            self.get_logger().info(
                f"action source: controller targets in {args.state_topic}; grippers use measured positions")
        else:
            self.get_logger().info(f"action arm topic: {args.action_arm_topic}")
            self.get_logger().info(f"action gripper topic: {args.action_gripper_topic}")
        self.get_logger().info(
            f"dataset dimensions: state={len(self.state_names)}, action={len(self.action_names)}; "
            f"EEF state={args.with_eef_state}, action={args.with_eef_action} (robot frame, m, quaternion XYZW)")

    def _make_image_cb(self, camera_name: str, is_depth_map: bool):
        def cb(msg: Image) -> None:
            received_sec = time.time()
            try:
                image = image_msg_to_hwc(msg, is_depth_map)
            except Exception as exc:
                self.get_logger().warn(f"drop {camera_name}: {exc}")
                return
            stamp = msg.header.stamp
            source_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            self._store_image(
                camera_name=camera_name,
                image=image,
                stamp_sec=ros_stamp_to_sec(msg),
                source_ns=(source_ns if self.jpeg_fill is not None and EPOCH_NS_MIN <= source_ns <= EPOCH_NS_MAX else None),
                received_sec=received_sec,
                width=msg.width,
                height=msg.height,
                is_depth_map=is_depth_map,
            )
        return cb

    def _store_image(
        self,
        *,
        camera_name: str,
        image: np.ndarray | None,
        stamp_sec: float,
        received_sec: float,
        width: int,
        height: int,
        is_depth_map: bool,
        source_ns: int | None = None,
        bad_jpeg_id: int | None = None,
    ) -> None:
        """Store one complete image and detect bounded-FIFO overwrites."""

        if self.dataset is not None and camera_name not in self.active_cameras:
            return  # Late cameras cannot change the saved dataset schema.

        native_size = (width, height) if source_ns is not None else None
        if bad_jpeg_id is None and getattr(self.args, "standard_camera_resolution", False):
            try:
                image = standard_camera_image(image, width, height, is_depth_map)
            except ValueError as exc:
                if self.is_recording:
                    self._invalidate_episode("camera_resolution_invalid", received_sec, camera=camera_name, detail=str(exc))
                self.get_logger().warn(f"drop {camera_name}: {exc}")
                return
            height, width = image.shape[:2]

        sample = ImageSample(
            image_hwc=image,
            stamp_sec=stamp_sec,
            received_sec=received_sec,
            width=width,
            height=height,
            is_depth_map=is_depth_map,
            source_ns=source_ns, native_size=native_size, bad_jpeg_id=bad_jpeg_id,
        )
        buffer = self.image_buffers[camera_name]
        # Before the operator starts an episode, a full FIFO is expected: it
        # simply retains a short rolling warmup window. Only an overwrite
        # during active recording can affect saved data and must invalidate the
        # entire episode.
        if self.is_recording and buffer.maxlen is not None and len(buffer) >= buffer.maxlen:
            self.image_buffer_overflows += 1
            if camera_name not in self.reported_image_overflows:
                self.reported_image_overflows.add(camera_name)
                self._log_sync(
                    {
                        "event": "image_buffer_overflow",
                        "camera": camera_name,
                        "capacity": buffer.maxlen,
                        "wall_time": received_sec,
                    }
                )
                self._invalidate_episode(
                    f"image_buffer_overflow:{camera_name}",
                    received_sec,
                    capacity=buffer.maxlen,
                )
        if bad_jpeg_id is None:  # Only genuine images may seed a future episode's warmup.
            self.latest_images[camera_name] = sample
        buffer.append(sample)

    def start_image_capture(self) -> None:
        """Select the JPEG backend once, then enable SHM polling after state readiness."""
        enabled_force = getattr(self.args, "with_force", False)
        enabled_tactile = getattr(self.args, "with_tactile", False)
        if (enabled_force or enabled_tactile) and self.hand_sensors is None:
            if not self.state_buffer:
                raise RuntimeError("Hand sensor capture requires a complete joint-state packet first")
            from collector.sensors.hand_sensors import AGILE_STATUS_NORMAL, HandSensorCapture
            from collector.sensors.tactile_limit import TactileEvents
            sensor_hz = 2 * self.args.fps
            if self.args.tactile_event_threshold_n is not None:
                self.tactile_events = TactileEvents(self.args.tactile_event_threshold_n,
                    self.args.max_state_age_sec, self.args.max_sync_delta_sec, {AGILE_STATUS_NORMAL})
                sensor_hz = max(100, sensor_hz)
            self.hand_sensors = HandSensorCapture(enabled_force, enabled_tactile,
                self.args.sync_signal_buffer_size, self.tactile_events)
            self.hand_sensors.start(sensor_hz)
        if self.image_decoding['backend'] != 'pending':
            return
        if not self.state_buffer:
            raise RuntimeError('Image capture requires a complete joint-state packet first')
        if getattr(self.args, "image_source", "shm") == "alshm":
            from collector.sensors.alshm_camera import AlshmCameraReader
            if self.args.fps == 30 and "rgbd_head_color" in self.args.cameras:
                from collector.sensors.s3_camera_cadence import acquire
                self.head_cadence = acquire(self.get_logger())
            self.alshm_reader = AlshmCameraReader(self.args.cameras, logger=self.get_logger(),
                                                  allow_incomplete_packet=self.jpeg_fill is not None)
        self.jpeg_decoder = select_jpeg_decoder(
            self.args.jpeg_decoder, self.args.jpeg_device, self.get_logger())
        self.image_decoding.update(
            backend=getattr(self.jpeg_decoder, 'backend', 'nvjpeg') if self.jpeg_decoder is not None else 'opencv',
            device=str(self.jpeg_decoder.device) if self.jpeg_decoder is not None else None)
        self.create_timer(1.0 / float(self.args.image_poll_fps), self._poll_shm_images)

    def _poll_shm_images(self) -> None:
        """Batch-snapshot SHM metadata, then append new images in FIFO order.

        The SHM ABI exposes the latest complete frame rather than a kernel
        queue. First read all camera metadata in one tight pass. This makes
        the four-camera snapshot as close in time as the file interface allows;
        only then copy image bytes for metadata entries whose source timestamp
        is new. Each completed image is appended to its own FIFO, and
        ``_record_tick`` later chooses the nearest timestamp across those FIFOs.

        If a producer updates metadata while its bytes are being copied,
        ``read_shm_frame`` rejects that generation and the next poll retries it.
        """

        poll_sec = time.time()
        self._last_shm_poll_gap_ms = (poll_sec - getattr(self, '_last_shm_poll_sec', poll_sec)) * 1000
        self._last_shm_poll_sec = poll_sec
        try:
            copied_frames = (self.alshm_reader.read_frames()
                             if self.alshm_reader is not None else self._read_legacy_shm_frames())
        except (RuntimeError, ValueError) as exc:
            if self.is_recording:
                self._camera_gap("camera_source_failed", poll_sec, detail=str(exc))
            raise

        # Decode only the JPEGs already present in this poll. Raw color/depth
        # and all original timestamps keep their existing paths and ordering.
        bad = set()
        event_ns = None
        try:
            jpeg_images = decode_camera_jpegs(copied_frames, self.args.depth_cameras, self.jpeg_decoder)
        except Exception as exc:
            for _, spec, frame, _ in copied_frames:
                self.last_shm_timestamps[spec.meta_path] = frame.timestamp_ns
            now = time.monotonic()
            if not self.is_recording and now - self.__dict__.get('_last_jpeg_failure_log_sec', -float('inf')) < 1:
                return
            self._last_jpeg_failure_log_sec = now
            event_ns = time.time_ns()
            isolated = (isolate_bad_jpegs(copied_frames, self.args.depth_cameras, self.jpeg_decoder, exc)
                        if self.is_recording and self.jpeg_fill is not None else None)
            if isolated is None:
                if self.is_recording:
                    self._invalidate_episode('jpeg_decode_failed', time.time(), error=str(exc), diagnostic_id=event_ns)
                self.jpeg_failures.submit(copied_frames, str(exc), event_ns)
                self.get_logger().error(f'JPEG decode failed; batch rejected: {exc} (diagnostic {event_ns})')
                return
            jpeg_images, bad = isolated
            self.jpeg_failures.submit(copied_frames, str(exc), event_ns)
            for name, spec, damaged, received in copied_frames:
                if id(damaged) not in bad:
                    continue
                original = self.alshm_reader.original_jpeg(name, damaged) if self.alshm_reader is not None else None
                if original is not None:
                    try:
                        verified = decode_camera_jpegs([(name, spec, original, received)],
                                                       self.args.depth_cameras, self.jpeg_decoder)
                    except Exception as retry_error:
                        # An unclassified backend fault must not become a hold.
                        if not is_bad_jpeg_error(retry_error, original.data):
                            self._invalidate_episode('jpeg_decode_failed', time.time(), error=str(retry_error),
                                                     diagnostic_id=event_ns)
                            return
                    else:
                        jpeg_images[id(damaged)] = verified[id(original)]
                        bad.remove(id(damaged))
                        self._log_sync(dict(event='jpeg_original_recovered', camera=name,
                            source_stamp_ns=damaged.timestamp_ns, diagnostic_id=event_ns, wall_time=time.time()))
                        continue
                self._log_sync(dict(event='jpeg_fault_isolated', episode_index=self.active_episode_index, camera=name,
                                    diagnostic_id=event_ns, bad_stamp_ns=damaged.timestamp_ns, wall_time=time.time()))
        for camera_name, spec, frame, received_sec in copied_frames:
            try:
                image = jpeg_images.get(id(frame))
                if image is None and id(frame) not in bad:
                    image = frame_to_hwc(frame, camera_name in self.args.depth_cameras, rgb=True)
            except ValueError as exc:
                self.get_logger().warn(f"drop {camera_name}: {exc}")
                continue
            self._store_image(
                camera_name=camera_name,
                image=image,
                stamp_sec=shm_timestamp_sec(frame.timestamp_ns, received_sec),
                received_sec=received_sec,
                width=frame.width,
                height=frame.height,
                is_depth_map=camera_name in self.args.depth_cameras,
                **(dict(source_ns=(frame.timestamp_ns if EPOCH_NS_MIN <= frame.timestamp_ns <= EPOCH_NS_MAX else None),
                        bad_jpeg_id=event_ns if id(frame) in bad else None) if self.jpeg_fill is not None else {}),
            )
            self.last_shm_timestamps[spec.meta_path] = frame.timestamp_ns

        # Polls can retry a waiting head or drain one extra ready anchor.
        # The normal timer remains responsible for steady-state recording.
        if self.is_recording and self.alshm_reader is not None:
            if self._pending_sdk_head is not None or self._sdk_catchup_ready(time.time()):
                self._record_tick()

    def _read_legacy_shm_frames(self):
        metadata_by_camera: dict[str, tuple[Any, tuple[int, ...]]] = {}
        cameras = self.active_cameras if self.dataset is not None else self.args.cameras
        for camera_name in cameras:
            # Exactly one SHM source per logical camera. Hands read *_jpeg;
            # no second representation can enter the FIFO for the same frame.
            spec = CAMERA_SPECS[camera_name]
            reader = self.shm_readers.get(camera_name)
            metadata = reader.read_metadata() if reader is not None else read_shm_metadata(spec)
            if (
                metadata is None
                or metadata[0] <= 0
                or self.last_shm_timestamps.get(spec.meta_path) == metadata[0]
            ):
                continue
            metadata_by_camera[camera_name] = (spec, metadata)

        # Copy every camera before decoding any JPEG. Decoding one hand can
        # let the depth producer replace the generation captured above.
        copied_frames = []
        for camera_name, (spec, metadata) in metadata_by_camera.items():
            reader = self.shm_readers.get(camera_name)
            frame = reader.read_frame(metadata) if reader is not None else read_shm_frame(spec, metadata)
            if frame is None:
                # One bounded retry on a fresh generation, still before decode.
                # read_shm_frame validates the metadata pair on both attempts.
                metadata = reader.read_metadata() if reader is not None else read_shm_metadata(spec)
                if (metadata is None or metadata[0] <= 0
                        or self.last_shm_timestamps.get(spec.meta_path) == metadata[0]):
                    continue
                frame = reader.read_frame(metadata) if reader is not None else read_shm_frame(spec, metadata)
            if frame is None or frame.timestamp_ns != metadata[0]:
                continue
            copied_frames.append((camera_name, spec, frame, time.time()))
        return copied_frames

    def _state_ros_cb(self, msg: String, message_info: Any) -> None:
        # Both arguments are required: rclpy otherwise selects message-only.
        self._state_cb(msg, message_info)

    def _state_cb(self, msg: String, message_info: Any = None) -> None:
        obj = parse_json_payload(msg.data)
        stamp_sec, received_sec = telemetry_timestamps(
            obj, time.time(), message_info, self.args.max_state_age_sec)
        state = self.schema.parse_state(obj) if obj is not None else None
        if state is not None:
            self.state_buffer.append(
                StateSample(
                    state=state,
                    status_target_action=self.schema.parse_status_target(obj),
                    # DDS source time survives callback/PNG scheduling delays.
                    # Invalid SDK clocks fall back to this local publication
                    # time; old packets still fail the unchanged age guards.
                    stamp_sec=stamp_sec,
                    received_sec=received_sec,
                )
            )
            self._write_state_ready_file()

    def _write_state_ready_file(self) -> None:
        """Atomically tell the launcher that joint buffering has started."""

        if self.state_ready_written or not self.args.state_ready_file:
            return
        ready_path = Path(self.args.state_ready_file)
        write_json_atomic(
            ready_path,
            {
                "pid": os.getpid(),
                "state_samples": len(self.state_buffer),
                "wall_time": time.time(),
            },
        )
        self.state_ready_written = True
        self.get_logger().info("first complete state packet received; camera startup may proceed")

    def all_requested_cameras_seen(self) -> bool:
        """Return whether every configured image topic has produced a frame."""

        return set(self.args.cameras).issubset(self.latest_images)

    def hand_sensor_problems(self) -> list[str]:
        if self.hand_sensors is None:
            return []
        return self.hand_sensors.problems(time.time(), self.args.max_state_age_sec)

    def requested_eef_ready(self) -> bool:
        now = time.time()
        return all(not enabled or (buffer and now - buffer[-1].received_sec <= age)
                   for enabled, buffer, age in (
                       (self.args.with_eef_state, self.eef_state_buffer, self.args.max_state_age_sec),
                       (self.args.with_eef_action, self.action_eef_buffer, self.args.max_action_hold_sec)))

    def _store_eef(self, msg: String, buffer: deque[TimedSample], max_age: float,
                   message_info: Any = None) -> None:
        # These are vendor telemetry reports, not DAgger proxy commands. Do not
        # feed them into the command-authority/epoch tracker in _store_action.
        payload = parse_json_payload(msg.data)
        value = parse_eef_pose(payload)
        if value is not None:
            stamp, received = telemetry_timestamps(payload, time.time(), message_info, max_age)
            buffer.append(TimedSample(value, stamp, received))

    def _state_eef_ros_cb(self, msg: String, message_info: Any) -> None:
        self._store_eef(msg, self.eef_state_buffer, self.args.max_state_age_sec, message_info)

    def _action_eef_ros_cb(self, msg: String, message_info: Any) -> None:
        self._store_eef(msg, self.action_eef_buffer, self.args.max_action_hold_sec, message_info)

    def _store_action(self, msg: String, parser: Any, buffer: deque[TimedSample]) -> None:
        obj = parse_json_payload(msg.data)
        if obj is None:
            return
        value = parser(obj)
        if value is not None:
            received_sec = time.time()
            if getattr(self, "dagger", None) is not None:
                try:
                    stamp = dagger_timestamp_ns(obj.get("timestamp_ns")) / 1e9
                    if abs(stamp - received_sec) > self.args.max_action_hold_sec:
                        return
                    self.dagger.ingest(obj, gripper=buffer is self.action_gripper_buffer)
                except (TypeError, ValueError):
                    return
            else:
                stamp = payload_timestamp_sec(obj, received_sec, max_clock_skew_sec=self.args.max_action_hold_sec)
            buffer.append(
                TimedSample(
                    value,
                    stamp,
                    received_sec,
                )
            )

    def _action_arm_cb(self, msg: String) -> None:
        self._store_action(msg, self.schema.parse_body_command, self.action_body_buffer)

    def _action_gripper_cb(self, msg: String) -> None:
        self._store_action(msg, parse_gripper_action, self.action_gripper_buffer)

    def _control_fifo_loop(self) -> None:
        if not self.args.control_fifo:
            return
        fifo_path = Path(self.args.control_fifo)
        while not self.stop_requested:
            try:
                with fifo_path.open("r", encoding="utf-8") as fifo:
                    for line in fifo:
                        command = line.strip()
                        if command:
                            self.control_queue.put(command)
                        if self.stop_requested:
                            break
            except FileNotFoundError:
                return
            except Exception as exc:
                self.get_logger().warn(f"control fifo error: {exc}")
                time.sleep(0.2)

    def start_control_listener(self) -> None:
        if not self.args.control_fifo:
            return
        self.control_thread = threading.Thread(target=self._control_fifo_loop, daemon=True)
        self.control_thread.start()

    def _load_existing_task_counts(self) -> None:
        """Recover per-task episode totals from LeRobot episode metadata.

        Both LeRobot 0.5.1 and 0.6 expose episode rows through
        ``dataset.meta.episodes``.  Each row contains a ``tasks`` list.  Counting
        unique values per row makes this robust to a future episode containing
        more than one language annotation while still counting each episode only
        once for each task category.
        """

        if self.saved_episodes == 0:
            return
        try:
            meta = self.dataset.meta if self.dataset is not None else None
            if getattr(self, 'background_saves', None):
                from lerobot.datasets.lerobot_dataset import LeRobotDatasetMetadata
                meta = LeRobotDatasetMetadata(self.args.repo_id, root=Path(self.args.output_dir))
            episodes = getattr(meta, "episodes", None)
            if episodes is None and hasattr(meta, "ensure_readable"):
                meta.ensure_readable()
                episodes = getattr(meta, "episodes", None)
            if episodes is None:
                raise RuntimeError("episode metadata is unavailable")
            for episode in episodes:
                tasks = episode.get("tasks", [])
                if isinstance(tasks, str):
                    tasks = [tasks]
                for task in set(tasks):
                    if isinstance(task, str) and task:
                        self.task_episode_counts[task] += 1
        except Exception as exc:
            # Recording can continue even if an unusual legacy metadata layout
            # prevents historical per-task reconstruction. New session counts
            # will still be exact and the warning makes the limitation visible.
            self.get_logger().warn(f"could not load historical per-task episode counts: {exc}")

    def _write_command_status(
        self,
        event: str,
        success: bool,
        request_id: str | None,
        *,
        episode_index: int | None = None,
        frames: int = 0,
        message: str,
        subtask_status: dict | None = None,
        task_outcome: dict | None = None,
        camera_quality: dict | None = None,
    ) -> None:
        """Publish ordered receipts without blocking an active acquisition.

        Start waits for its ordered log barrier in the receipt worker, not in
        the ROS callback. Receipt timestamps preserve invalidation precedence.
        """

        if not self.args.status_file:
            return
        all_tasks = [] if event == "mark_subtask" else sorted(
            set(self.task_episode_counts)
            | set(self.session_saved_by_task)
            | set(self.session_discarded_by_task)
            | {self.args.task_name},
            key=str.casefold,
        )
        payload = {
            "event": event,
            "success": success,
            "recording": self.is_recording,
            "episode_invalid": self.episode_invalid,
            "publication_uncertain": self.save_failed,
            "request_id": request_id,
            "task": self.args.task_name,
            "episode_index": episode_index,
            "frames": frames,
            "expert_frames": (
                (self.dagger.last_expert_frames if event in ("save", "save_queued", "discard") and success
                 else self.dagger.expert_frames) if getattr(self, "dagger", None) else 0
            ),
            "message": message,
            "subtasks": subtask_status if subtask_status is not None else self.subtasks.progress(),
            "total_saved_episodes": self.saved_episodes,
            "session_saved_episodes": sum(self.session_saved_by_task.values()),
            "session_discarded_episodes": sum(self.session_discarded_by_task.values()),
            "task_counts": [
                {
                    "task": task,
                    "total": self.task_episode_counts[task],
                    "session_added": self.session_saved_by_task[task],
                    "session_discarded": self.session_discarded_by_task[task],
                }
                for task in all_tasks
            ],
            "wall_time": time.time(),
        }
        if task_outcome is not None:
            payload["task_outcome"] = task_outcome
        if camera_quality is not None:
            payload["camera_quality"] = camera_quality
        status_path = Path(self.args.status_file)
        if event == 'start' and success:
            self.pending_start_payload = payload
        pending = self.mark_status_future
        if (event in {"start", "mark_subtask"} or
                (pending is not None and not pending.done())) and not getattr(self, 'receipt_writer_closed', False):
            try:
                barrier = (self.sync_log.barrier()
                           if event == 'start' and success and self.sync_log is not None else None)
                def persist():
                    if barrier is not None:
                        barrier.result()
                    result = payload
                    if event == 'start' and success and self.episode_invalid:
                        result = dict(payload, success=False, recording=False, episode_invalid=True,
                                      message=self.episode_invalid_reason or 'episode invalidated during start')
                    write_json_atomic(status_path, result)
                    emit_receipt(result)
                self.mark_status_future = self.mark_status_writer.submit(persist)
            except Exception as exc:
                # Admission can fail before submit (e.g. a full log queue).
                # Route this through the same fail-closed command guard, not
                # an exception escaping the ROS callback or a blocking flush.
                from concurrent.futures import Future
                failed_receipt = Future()
                failed_receipt.set_exception(exc)
                self.mark_status_future = failed_receipt
        else:
            try:
                write_json_atomic(status_path, payload)
                emit_receipt(payload)
            except OSError as exc:
                # Do not undo a committed save or crash on a full status mount.
                # The client must see an unknown result, never a false success.
                self.get_logger().error(f"command receipt unavailable ({event}): {exc}")
                if self.is_recording:
                    self._invalidate_episode('receipt_write_failed', time.time(), detail=str(exc))

    def _validate_resume_schema(self, info: dict[str, Any]) -> None:
        """Reject changes that LeRobot cannot append to an existing dataset.

        Feature shapes and camera keys are fixed when a dataset is created.  A
        clear startup error is much safer than failing after an episode has been
        collected, or writing vectors with a different physical interpretation.
        """

        features = info.get("features", {})
        validate_dagger_features(features, getattr(self, "dagger", None) is not None)
        hand_sensors = getattr(self, "hand_sensors", None)
        expected = hand_sensors.features if hand_sensors is not None else {}
        existing = {
            key: value for key, value in features.items()
            if key.startswith(("observation.force.", "observation.tactile."))
        }
        if existing.keys() != expected.keys() or any(
            existing[key].get("dtype") != spec["dtype"]
            or tuple(existing[key].get("shape", ())) != spec["shape"]
            or existing[key].get("names") != spec["names"]
            for key, spec in expected.items()
        ):
            raise RuntimeError("Hand sensor schema differs from the existing dataset. Use the original switches or a new dataset root.")
        subtask_feature = features.get("subtask_index")
        if bool(subtask_feature) != self.subtasks.enabled or (
            subtask_feature and (
                subtask_feature.get("dtype") != "int64" or list(subtask_feature.get("shape", [])) != [1]
            )
        ):
            raise RuntimeError(
                "Subtask annotation schema differs from the existing dataset. "
                "Use a new dataset root when enabling/disabling SUBTASKS_JSON."
            )
        existing_fps = info.get("fps")
        try:
            fps_matches = float(existing_fps) == float(self.args.fps)
        except (TypeError, ValueError):
            fps_matches = False
        if not fps_matches:
            raise RuntimeError(
                f"Existing dataset FPS is {existing_fps!r}; this run requests {self.args.fps}. "
                "Resume with the original COLLECT_FPS or use a new dataset root."
            )
        state_shape = features.get("observation.state", {}).get("shape", [])
        action_shape = features.get("action", {}).get("shape", [])
        expected_state_size = self.schema.size + (len(EEF_NAMES) if getattr(self.args, "with_eef_state", False) else 0)
        expected_action_size = self.schema.size + (len(EEF_NAMES) if getattr(self.args, "with_eef_action", False) else 0)
        if not state_shape or int(state_shape[0]) != expected_state_size:
            raise RuntimeError(
                f"Existing dataset state size is {state_shape}; this run requires {expected_state_size}. "
                "Use a new dataset root when changing joint groups or WITH_EEF_STATE."
            )
        if not action_shape or int(action_shape[0]) != expected_action_size:
            raise RuntimeError(
                f"Existing dataset action size is {action_shape}; this run requires {expected_action_size}. "
                "Use matching joint/EEF settings or a new dataset root; legacy 15-D EEF recording is no longer supported."
            )

        existing_camera_features = {
            key.removeprefix("observation.images."): value
            for key, value in features.items()
            if key.startswith("observation.images.")
        }
        existing_cameras = set(existing_camera_features)
        live_requested_cameras = set(self.latest_images)
        if existing_cameras != live_requested_cameras:
            missing = sorted(existing_cameras - live_requested_cameras)
            added = sorted(live_requested_cameras - existing_cameras)
            details = []
            if missing:
                details.append("required but not live: " + ", ".join(missing))
            if added:
                details.append("live but absent from dataset: " + ", ".join(added))
            raise RuntimeError(
                "Requested cameras do not match the existing dataset (" + "; ".join(details) + "). "
                "Resume with the original camera set or use a new dataset root."
            )
        if getattr(self.args, "standard_camera_resolution", False):
            for name, feature in existing_camera_features.items():
                axes = list(feature.get("names") or [])
                shape = list(feature.get("shape") or [])
                if len(shape) == len(axes) == 3 and "width" in axes and "height" in axes:
                    width, height = shape[axes.index("width")], shape[axes.index("height")]
                else:
                    width, height = None, None
                if (width, height) != (COLLECTION_WIDTH, COLLECTION_HEIGHT):
                    raise RuntimeError(
                        f"Existing {name} video shape {shape} does not match "
                        f"{COLLECTION_WIDTH}x{COLLECTION_HEIGHT}. Select a new dataset root."
                    )
        existing_depth = {
            name
            for name, feature in existing_camera_features.items()
            if feature.get("info", {}).get("is_depth_map")
            or feature.get("info", {}).get("video.is_depth_map")
            or name in DEFAULT_DEPTH_CAMERA_TOPICS
        }
        if bool(existing_depth) != self.args.with_depth:
            raise RuntimeError(
                "WITH_DEPTH must match the setting used when this dataset root was created. "
                "LeRobot cannot add or remove a video feature while resuming."
            )

        existing_names = features.get("observation.state", {}).get("names")
        expected_names = list(self.schema.names) + (list(EEF_NAMES) if getattr(self.args, "with_eef_state", False) else [])
        if existing_names and list(existing_names) != expected_names:
            self.get_logger().warn(
                "resuming a legacy dataset whose state/action labels predate canonical names; "
                "vector order is compatible, but metadata names remain unchanged"
            )

    def create_dataset(self) -> None:
        if not callable(getattr(LeRobotDataset, 'resume', None)):
            raise RuntimeError('Transactional episode saving requires LeRobot >= 0.6 with DatasetWriter/resume.')
        active = {name: self.latest_images[name] for name in self.args.cameras if name in self.latest_images}
        if len(active) < self.args.min_cameras:
            missing = sorted(set(self.args.cameras).difference(active))
            raise RuntimeError(
                f"Only {len(active)} active camera(s) after warmup, need at least {self.args.min_cameras}. "
                f"Active: {', '.join(sorted(active)) or 'none'}. Missing: {', '.join(missing) or 'none'}."
            )
        missing_depth = sorted(set(self.args.depth_cameras).difference(active))
        if missing_depth:
            raise RuntimeError("Requested depth camera(s) are not publishing: " + ", ".join(missing_depth))
        if not self.state_buffer:
            raise RuntimeError(
                "No complete state packet received for the selected joint schema. "
                "Check the state topic and WITH_HEAD/WITH_UPPER_WAIST/WITH_WAIST settings."
            )
        if self.args.action_mode == "status_target" and not any(
            sample.status_target_action is not None for sample in self.state_buffer
        ):
            raise RuntimeError("State packets do not contain all status-target fields required by this schema.")
        if not self.requested_eef_ready():
            raise RuntimeError(
                "Requested EEF telemetry is missing, malformed, or stale. "
                f"State: {self.args.state_eef_topic}; target: {self.args.action_eef_topic}. "
                "Enable the controller's pose reports before recording. No zero filling or FK fallback is used.")

        sensor_problems = self.hand_sensor_problems()
        if sensor_problems:
            raise RuntimeError("Required hand sensor data unavailable: " + "; ".join(sensor_problems))

        # Construct encoders before touching the output directory so unsupported
        # depth configurations fail without leaving a partial dataset shell.
        rgb_encoder = make_rgb_encoder(self.args)
        depth_encoder = make_depth_encoder(self.args)
        self.hardware_video_encoder = select_encoder(
            self.args, {(sample.width, sample.height) for sample in active.values()
                        if not sample.is_depth_map}, self.get_logger())
        output_dir = Path(self.args.output_dir)
        self.episode_store = EpisodeStore(output_dir, robot_type=self.args.robot_type)
        if not getattr(self.args, 'background_save', False) and any((output_dir / '.collector-queue').glob('*/job.json')):
            raise RuntimeError('Pending background saves exist; restart with BACKGROUND_SAVE=1 to recover before synchronous rollback')
        recovered = self.episode_store.recover()
        if recovered is not None:
            self.get_logger().warn(f"interrupted unsaved workspace retained for inspection: {recovered}")
        check_pending_annotations(output_dir)
        info_path = output_dir / "meta" / "info.json"
        existing_info = None

        if info_path.exists():
            existing_info = json.loads(info_path.read_text(encoding="utf-8"))
            if self.hardware_video_encoder is not None:
                validate_resume_encoding(existing_info)

        self._dataset_options = dict(
            repo_id=self.args.repo_id, image_writer_threads=0,
            vcodec=self.args.vcodec, rgb_encoder=rgb_encoder, depth_encoder=depth_encoder,
            batch_encoding_size=1, streaming_encoding=False,
            encoder_queue_maxsize=self.args.encoder_queue_maxsize,
            encoder_threads=self.args.encoder_threads,
        )
        if info_path.exists():
            self._validate_resume_schema(existing_info)
            schema_path = output_dir / SCHEMA_PATH
            if schema_path.exists():
                stored_layout = json.loads(schema_path.read_text(encoding="utf-8"))
                validate_layout(existing_info, stored_layout)
                if stored_layout != self.capture_layout:
                    raise RuntimeError("Joint/EEF layout or telemetry source changed; use the original settings or a new dataset root.")
            elif self.args.with_eef_state or self.args.with_eef_action:
                raise RuntimeError("Existing dataset has no collector_schema.json; cannot safely append EEF columns.")
            else:
                self.capture_layout = None  # Keep legacy metadata and names intact.
            # Preserve feature insertion order. Sorting here could silently
            # change the default reference camera between create and resume.
            self.active_cameras = [
                key.replace("observation.images.", "")
                for key in existing_info.get("features", {})
                if key.startswith("observation.images.")
            ]
            # Datasets created by early collector versions declared video as
            # CHW.  New datasets follow LeRobot's HWC convention.  Preserve the
            # old layout only while appending to one of those legacy roots.
            self.channel_first_cameras = {
                name
                for name in self.active_cameras
                if (shape := existing_info["features"][f"observation.images.{name}"].get("shape", []))
                and shape[0] in (1, 3)
                and shape[-1] not in (1, 3)
            }
            self.saved_episodes = int(existing_info.get("total_episodes", 0))
            self.frames_written = int(existing_info.get("total_frames", 0))
            self.get_logger().info(f"resuming dataset with {self.saved_episodes} saved episode(s)")
        else:
            if output_dir.exists():
                if any(output_dir.iterdir()):
                    raise RuntimeError(
                        f"Dataset root exists but is not a valid LeRobot dataset: {output_dir}. "
                        "If this is a broken partial run, move it away or delete it first."
                    )
                else:
                    output_dir.rmdir()

            self.active_cameras = list(active)
            self.dataset = call_lerobot_dataset(
                LeRobotDataset.create,
                root=output_dir,
                fps=int(self.args.fps),
                features=dataset_features(active, self.state_names, self.action_names, self.subtasks.enabled,
                                          self.dagger is not None,
                                          self.hand_sensors.features if self.hand_sensors is not None else None),
                robot_type=self.args.robot_type,
                use_videos=True,
                video_files_size_in_mb=self.args.video_files_size_in_mb,
                data_files_size_in_mb=self.args.data_files_size_in_mb,
                **self._dataset_options,
            )

            self.dataset.finalize()  # Publish only the initial, empty schema.
            self.dataset = None
            if self.capture_layout is not None:
                write_json_atomic(output_dir / SCHEMA_PATH, self.capture_layout)

        if getattr(self.args, 'background_save', False):
            from background_saves import BackgroundSaves
            from dataclasses import asdict
            self._capture_info = json.loads(info_path.read_text())
            self.background_saves = BackgroundSaves(self.episode_store, dict(
                repo_id=self.args.repo_id, rgb=asdict(rgb_encoder),
                encoder_threads=self.args.encoder_threads,
                hardware_rgb=asdict(self.hardware_video_encoder) if self.hardware_video_encoder else None,
                depth=asdict(depth_encoder) if depth_encoder is not None else None), autostart=False)

        self.storage_budget = StorageBudget(
            output_dir, min_free_gb=self.args.min_free_disk_gb,
            max_temp_gb=self.args.max_episode_temp_gb, max_seconds=self.args.max_episode_seconds)
        self._open_episode_dataset()

        # Resolve the anchor only after resume/create establishes the exact
        # camera feature set that will actually be written to this dataset.
        if not self.active_cameras:
            raise RuntimeError("At least one recorded camera is required for timestamp synchronization.")
        requested_reference = self.args.sync_reference_camera
        if requested_reference is not None and requested_reference not in self.active_cameras:
            raise RuntimeError(
                f"Synchronization reference camera '{requested_reference}' is not recorded by this dataset. "
                f"Recorded cameras: {', '.join(self.active_cameras)}"
            )
        # On robot 283 the hand-left stream has a more stable receive cadence
        # than the native head-color stream. Keep explicit overrides intact,
        # prefer hand_left for the normal full-camera set, and fall back to the
        # first active camera for camera-only or custom configurations.
        self.sync_reference_camera = requested_reference or (
            "hand_left" if "hand_left" in self.active_cameras else self.active_cameras[0]
        )

        self._load_existing_task_counts()
        from collector.storage.episode_storage import AsyncTextLog
        self.sync_log = AsyncTextLog(Path(self.args.output_dir) / "sync_log.jsonl")
        if self.background_saves:
            self.background_saves.start()
            self.storage_budget.extra_reserve = self.background_saves.reserved_bytes
            self._publish_background_status()
        elif self.args.status_file:
            write_json_atomic(Path(self.args.status_file).with_name('.official_background_saves.json'),
                              dict(pending=0, completed=[], error=None))
        self._log_sync({'event': 'image_decoder_selected', 'wall_time': time.time(), **self.image_decoding})
        if self.alshm_reader is not None:
            # The first full collection after importing torch/LeRobot can stop
            # all Python threads longer than the native four-slot camera ring.
            # Pay that cold-start cost before reporting ready, not on the first
            # operator command. Keep ordinary GC and all freshness checks on.
            gc.collect(2)
        self.started_sec = time.time()
        self.create_timer(1.0 / float(self.args.fps), self._record_tick)
        self.get_logger().info(f"active cameras: {', '.join(self.active_cameras)}")
        self.get_logger().info(
            f"sync reference: {self.sync_reference_camera}, "
            f"max delta: {self.args.max_sync_delta_sec * 1000:.1f} ms"
        )
        self.get_logger().info(f"dataset root: {self.args.output_dir}")
        episode_budget = (f'{self.args.max_episode_temp_gb:g} GiB' if self.args.max_episode_temp_gb
                          else 'unlimited (disk reserve remains active)')
        self.get_logger().info(
            f"storage guards: free>={self.args.min_free_disk_gb:g} GiB + encoding reserve, "
            f"episode budget={episode_budget}, duration<={self.args.max_episode_seconds:g} s, "
            f"image queue<={self.args.image_writer_max_pending} jobs/{self.args.image_writer_max_mb:g} MiB"
        )
        self.get_logger().info("waiting for 'start' command to begin episode recording")
        if self.dagger is not None:
            self._write_command_status("ready", True, None, message="DAgger recorder initialized; no episode started")

    def _open_episode_dataset(self) -> None:
        from collector.storage.image_writer import CaptureImageWriter
        background = getattr(self, 'background_saves', None)
        if background:
            if background.pending >= background.limit or background.error:
                self.dataset = None
                return
            root = background.new_capture()
            info = self._capture_info
        else:
            root = self.episode_store.prepare()
            info = json.loads((Path(self.args.output_dir) / 'meta/info.json').read_text())
        if not background and info['total_episodes']:
            self.dataset = call_lerobot_dataset(LeRobotDataset.resume, root=root, **self._dataset_options)
        else:
            self.dataset = call_lerobot_dataset(
                LeRobotDataset.create, root=root, fps=info['fps'], features=info['features'],
                robot_type=info.get('robot_type'), use_videos=True,
                video_files_size_in_mb=self.args.video_files_size_in_mb,
                data_files_size_in_mb=self.args.data_files_size_in_mb,
                **self._dataset_options)
        self.dataset.writer.image_writer = CaptureImageWriter(
            self.args.image_writer_threads, self.args.image_writer_max_pending,
            self.args.image_writer_max_mb, low_cpu=True)
        if self.capture_layout is not None:
            # LeRobot.create() starts fresh metadata for an empty dataset. Carry
            # the layout into each transaction, including its first episode.
            write_json_atomic(root / SCHEMA_PATH, self.capture_layout)

    def _close_episode_dataset(self) -> None:
        """Join writes before deleting a workspace, including a failed first row."""
        if self.dataset is None:
            return
        writer = self.dataset.writer
        image_writer = writer.image_writer
        if image_writer is not None:
            try:
                image_writer.stop()
            except Exception as exc:
                self.get_logger().warn(f"discarding failed temporary image work: {exc}")
            finally:
                writer.image_writer = None
        # Finalization can flush failed-save metadata, but ONLY in the private
        # workspace. Never remove it until all writers are closed.
        self.dataset.finalize()
        self.dataset = None

    def _held_signal(
        self,
        samples: deque[TimedSample],
        anchor_sec: float,
        now: float,
    ) -> TimedSample | None:
        """Return the latest causal command that is still valid at the anchor."""

        sample = latest_at_or_before(samples, anchor_sec)
        if sample is None:
            return None
        if anchor_sec - sample.stamp_sec > self.args.max_action_hold_sec:
            return None
        if now - sample.received_sec > self.args.max_action_hold_sec + self.args.max_sync_delta_sec:
            return None
        return sample

    def _build_action(
        self,
        anchor_sec: float,
        interpolated_state: np.ndarray,
        now: float,
    ) -> tuple[np.ndarray, dict[str, float], dict[str, float]] | None:
        """Build an action whose source packet is synchronized to the anchor."""

        if self.args.action_mode == "status_target":
            status_sample = latest_at_or_before(
                (sample for sample in self.state_buffer if sample.status_target_action is not None),
                anchor_sec,
            )
            if status_sample is None or status_sample.status_target_action is None:
                return None
            if anchor_sec - status_sample.stamp_sec > self.args.max_action_hold_sec:
                return None
            return (
                status_sample.status_target_action.copy(),
                {"action_status_target": (status_sample.stamp_sec - anchor_sec) * 1000.0},
                {"action_status_target": (now - status_sample.received_sec) * 1000.0},
            )

        body_sample = self._held_signal(self.action_body_buffer, anchor_sec, now)
        if body_sample is None:
            if self.args.fallback_action_to_state:
                return (
                    interpolated_state.copy(),
                    {"action_state_fallback": 0.0},
                    {"action_state_fallback": 0.0},
                )
            return None
        gripper_sample = self._held_signal(self.action_gripper_buffer, anchor_sec, now)
        if gripper_sample is None:
            return None
        action = self.schema.compose_command_action(body_sample.value, gripper_sample.value)
        if action is None:
            return None
        return (
            action,
            {
                "action_body": (body_sample.stamp_sec - anchor_sec) * 1000.0,
                "action_gripper": (gripper_sample.stamp_sec - anchor_sec) * 1000.0,
            },
            {
                "action_body": (now - body_sample.received_sec) * 1000.0,
                "action_gripper": (now - gripper_sample.received_sec) * 1000.0,
            },
        )

    def _wait_for_reference(self, reason: str, now: float, **details: Any) -> None:
        """Record a timer tick that is waiting for a usable reference frame.

        No source frame is discarded here. The timer simply returns and tries
        again after more camera and state samples enter their FIFOs.
        """

        self.record_ticks_waited += 1
        self._log_sync({"event": "wait", "reason": reason, "wall_time": now, **details})

    def _capture_diagnostics(self, now: float) -> dict:
        """Read failure evidence once; never add per-frame disk logging."""
        evidence = {
            'last_shm_poll_age_ms': (now - getattr(self, '_last_shm_poll_sec', now)) * 1000,
            'last_shm_poll_gap_ms': getattr(self, '_last_shm_poll_gap_ms', None),
            'previous_record_tick_ms': getattr(self, '_last_record_tick_ms', None),
            'recent_gc_pause': dict(getattr(self, '_recent_gc_pause', {})),
        }
        if self.args.image_source == 'shm':
            evidence['cameras'] = {}
            for name in self.active_cameras:
                try:
                    spec = CAMERA_SPECS[name]
                    metadata = read_shm_metadata(spec)
                    evidence['cameras'][name] = {
                        'last_copied_ns': self.last_shm_timestamps.get(spec.meta_path),
                        'producer_ns': metadata[0] if metadata else None,
                    }
                except Exception as exc:
                    evidence['cameras'][name] = {'diagnostic_error': str(exc)}
        elif self.args.image_source == 'alshm' and self.alshm_reader is not None:
            try:
                evidence['sdk_reads'] = self.alshm_reader.diagnostics()
            except Exception as exc:
                evidence['sdk_diagnostic_error'] = str(exc)
            evidence['sdk_catchup_attempts'] = self._catchup_attempts
            evidence['image_fifos'] = {
                name: {'length': len(fifo), 'oldest_sec': fifo[0].stamp_sec if fifo else None,
                       'recent_stamps_sec': [s.stamp_sec for s in list(fifo)[-16:]],
                       'choices': [dict(frame_index=i, selected_sec=s, earlier_consumed=n)
                                   for i, s, n in self._camera_choices[name]]}
                for name, fifo in self.image_buffers.items()}
        return evidence

    def _invalidate_episode(self, reason: str, now: float, **details: Any) -> None:
        """Freeze the current buffer so it can never be saved as valid data."""

        if self.episode_invalid:
            return
        self.episodes_invalidated += 1
        self.episode_invalid = True
        self._pending_sdk_head = None
        self.episode_invalid_reason = reason
        self.is_recording = False
        self._drain_tactile_events(end="episode_invalid")
        self._release_motion_lock()
        pending_start = self.pending_start_payload
        self.pending_start_payload = None
        if pending_start is not None:
            # A start write may already be in progress on a slow mount. Queue
            # a terminal rejection behind it so command-only clients also see
            # the invalid result, not just VR's separate episode event file.
            # Invalidation is latched, so this adds at most one queued receipt.
            self._write_command_status('start', False, pending_start['request_id'],
                                       message=reason, episode_index=pending_start.get('episode_index'))
        event = {
                "event": "episode_invalidated",
                "reason": reason,
                "buffered_frames": self.current_episode_frames,
                "wall_time": now,
                "capture_diagnostics": self._capture_diagnostics(now),
                **details,
            }
        # Disk-full must not throw again while reporting the original failure.
        # RAM state is authoritative; DAgger also detects a stale progress file.
        try:
            self._log_sync(event)
        except OSError as exc:
            self.get_logger().error(f"could not append invalidation log: {exc}")
        if self.args.episode_event_file:
            try:
                write_json_atomic(Path(self.args.episode_event_file), event)
            except OSError as exc:
                self.get_logger().error(f"could not write invalidation event: {exc}")
        self.get_logger().error(
            f"EPISODE INVALID: {reason}; "
            "press S or D to discard it before starting again"
        )

    def _consume_image_sample(self, camera_name: str, selected: ImageSample) -> None:
        """Remove one matched frame and all older frames from a camera FIFO."""

        buffer = self.image_buffers[camera_name]
        skipped = 0
        while buffer:
            if buffer.popleft() is selected:
                if self.alshm_reader is not None:
                    self._camera_choices[camera_name].append((self.current_episode_frames, selected.stamp_sec, skipped))
                return
            skipped += 1

    def _camera_gap(self, reason, now, **details):
        """Stop before the unrepairable row; never publish an incomplete row."""
        if not self.current_episode_frames or self.jpeg_fill is None:
            self._invalidate_episode(reason, now, **details)
            return
        self.is_recording = False
        self._pending_sdk_head = None
        self._drain_tactile_events(end="camera_gap")
        self._release_motion_lock()
        event = dict(event='episode_truncated', episode_index=self.active_episode_index,
                     buffered_frames=self.current_episode_frames, wall_time=now, reason=reason, **details)
        self.jpeg_fill.truncation = event
        self._log_sync(event)
        if self.args.episode_event_file:
            write_json_atomic(Path(self.args.episode_event_file), event)
        self.get_logger().warn(f"Camera gap: {reason}. Paused; Save keeps the first "
                               f"{self.current_episode_frames} rows, Discard drops them.")

    def _sdk_catchup_ready(self, now):
        """One extra FIFO tick only when two distinct anchors are already ready.

        A 30 Hz timer consuming a 30 Hz feed cannot recover a lost timer tick
        on its own. Never skip to the newest frame or spin on a waiting anchor.
        """
        fifo = self.image_buffers.get(self.sync_reference_camera)
        if not fifo or len(fifo) < 2:
            return False
        cutoff = now - max(self.args.max_sync_delta_sec, self.args.max_state_interpolation_gap_sec)
        after = self.last_reference_stamp_sec
        oldest = second = None
        for sample in fifo:
            stamp = sample.stamp_sec
            if sample.received_sec > cutoff or (after is not None and stamp <= after):
                continue
            if oldest is None or stamp < oldest:
                oldest, second = stamp, oldest
            elif stamp != oldest and (second is None or stamp < second):
                second = stamp
        if second is None or self._last_catchup_anchor == oldest:
            return False
        self._last_catchup_anchor = oldest
        self._catchup_attempts += 1
        return True

    def _defer_sdk_head(self, camera, reference, now):
        """Allow a lagging SDK head publication at most two additional camera polls.

        The reference stays in its FIFO. Once a newer head packet has passed
        the upper boundary, sequential reads cannot repair this window. Age,
        overflow, and the original synchronization tolerance still apply.
        """
        if (self.alshm_reader is None or camera not in ("rgbd_head_color", "rgbd_head_depth")
                or self.sync_reference_camera not in ("hand_left", "hand_right")):
            return False
        anchor = reference.stamp_sec
        if any(s.stamp_sec >= anchor - self.args.max_sync_delta_sec for s in self.image_buffers[camera]):
            return False
        tick = time.monotonic()
        if self._pending_sdk_head is None:
            budget = min(2 / self.args.image_poll_fps, 1 / self.args.fps,
                         self.args.max_image_age_sec - (now - reference.received_sec))
            if budget <= 0:
                return False
            self._pending_sdk_head = (anchor, tick + budget)
            self._wait_for_reference("await_sdk_head", now, anchor_sec=anchor, camera=camera,
                                     max_extra_wait_ms=budget * 1000)
        stamp, deadline = self._pending_sdk_head
        return stamp == anchor and tick < deadline

    def _wait_for_camera_buffers(self, now: float) -> bool:
        """Wait for every active camera to contribute its next FIFO sample.

        Starting an episode clears the reference warmup FIFO. Cameras are independent,
        so one stream can publish its first post-start frame before another.
        Treating that short phase offset as a missing camera would invalidate an
        otherwise healthy episode before its first dataset frame is written.

        A stream is only considered failed when its latest received frame has
        exceeded ``max_image_age_sec`` (or no frame has ever been received).
        """

        waiting_for: list[str] = []
        for camera_name in self.active_cameras:
            if self.image_buffers[camera_name]:
                continue
            if self.jpeg_fill is not None and camera_name in self.jpeg_fill.history:
                continue  # The row planner still enforces source age, run length and authority.

            latest = self.latest_images.get(camera_name)
            is_reference = camera_name == self.sync_reference_camera
            if latest is None:
                reason = "missing_reference_camera" if is_reference else f"missing_camera:{camera_name}"
                self._invalidate_episode(reason, now)
                return True

            receive_age = now - latest.received_sec
            if receive_age > self.args.max_image_age_sec:
                reason = "reference_camera_stalled" if is_reference else f"camera_stalled:{camera_name}"
                self._invalidate_episode(reason, now, receive_age_ms=receive_age * 1000.0)
                return True
            waiting_for.append(camera_name)

        if not waiting_for:
            return False
        self._wait_for_reference("camera_frames_not_ready", now, cameras=waiting_for)
        return True

    def _record_tick(self) -> None:
        if self.stop_requested or self.dataset is None or not self.is_recording:
            return
        started = time.perf_counter()
        try:
            if self.sync_log is not None:
                try:
                    self.sync_log.check()
                except OSError as exc:
                    self.sync_log_failed = True
                    self._invalidate_episode('sync_log_write_failed', time.time(), detail=str(exc))
                    return
            self.dataset.writer.image_writer.check()
            self.storage_budget.check()
            count = self.current_episode_frames
            self._record_frame()
            # A gap may only become visible when the next genuine anchor is
            # already ready. Drain at most one extra row rather than retaining
            # one full tick of extra latency for every such incident.
            if (self.jpeg_fill is not None and self.jpeg_fill.clock_slots and self.is_recording
                    and self.current_episode_frames > count):
                now = time.time()
                wait = max(self.args.max_sync_delta_sec, self.args.max_state_interpolation_gap_sec)
                if any(s.stamp_sec > self.last_reference_stamp_sec and now-s.received_sec >= wait
                       for s in self.image_buffers[self.sync_reference_camera]):
                    self.dataset.writer.image_writer.check()
                    self.storage_budget.check()
                    self._record_frame()
        except Exception as exc:
            # add_frame may have queued some cameras before failing. Nothing
            # in this workspace has been published to the saved dataset.
            reason = str(exc) if isinstance(exc, StorageLimitError) else 'capture_write_failed'
            self._invalidate_episode(reason, time.time(), detail=str(exc))
        finally:
            self._last_record_tick_ms = (time.perf_counter() - started) * 1000

    def _record_frame(self) -> None:
        now = time.time()
        dagger = getattr(self, "dagger", None)
        if dagger is not None and not dagger.ready:
            # Starting the recorder precedes hardware enable. No frames have
            # been accepted yet: establish a fresh, explicit action/label start
            # barrier instead of making up expert labels or skipping mid-run.
            if now - self.started_sec > self.args.dagger_start_timeout_sec:
                self._invalidate_episode("dagger_start_barrier_timeout", now)
                return
            ready = (dagger.labels and dagger.labels[-1]["timestamp_ns"] >= dagger.started_ns
                     and self.action_body_buffer and self.action_gripper_buffer
                     and all(now - samples[-1].stamp_sec <= self.args.max_action_hold_sec
                             for samples in (self.action_body_buffer, self.action_gripper_buffer)))
            self._clear_warmup_images()
            self.last_reference_stamp_sec = None
            if ready:
                # A delayed SHM frame can arrive after clearing the buffers.
                # Keep the first anchor strictly after the provenance barrier.
                self.last_reference_stamp_sec = max(now, dagger.labels[-1]["timestamp_ns"] / 1e9)
                dagger.ready = True
                self._log_sync({"event": "dagger_start_barrier_ready", "wall_time": now,
                                "after_stamp_sec": self.last_reference_stamp_sec})
            return
        if self.args.duration is not None and now - self.started_sec >= self.args.duration:
            self.stop_requested = True
            return

        reference_name = self.sync_reference_camera
        if reference_name is None:
            self._invalidate_episode("missing_reference_camera", now)
            return
        if self._wait_for_camera_buffers(now):
            return
        ref_fifo = self.image_buffers[reference_name]
        wait_sec = max(self.args.max_sync_delta_sec, self.args.max_state_interpolation_gap_sec)
        fill = self.jpeg_fill
        after = self.last_reference_stamp_sec
        if fill is not None and fill.clock_origin is not None and self.last_episode_anchor_stamp_sec is not None:
            # A burst or late duplicate is still a genuine pixel candidate, not
            # a second clock tick. Leave it in the FIFO for the normal planner.
            earliest = self.last_episode_anchor_stamp_sec + (1-self.args.max_frame_interval_error_ratio)/self.args.fps
            after = max(after, earliest-1e-6)
        reference = oldest_ready_sample(
            ref_fifo,
            now_sec=now,
            wait_sec=wait_sec,
            after_stamp_sec=after,
        )
        virtual = False
        if fill is not None:
            waiting = reference is None and any(after is None or s.stamp_sec > after for s in ref_fifo)
            slot = fill.missing_slot(reference, waiting, now, wait_sec, self.args.max_frame_interval_error_ratio)
            if slot is not None:
                virtual = True
                reference = ImageSample(None, slot / 1e9, slot / 1e9, 0, 0, False, source_ns=slot)
        if reference is None:
            latest_reference = ref_fifo[-1] if ref_fifo else self.latest_images[reference_name]
            if now - latest_reference.received_sec > self.args.max_image_age_sec:
                self._camera_gap(
                    "reference_camera_stalled",
                    now,
                    receive_age_ms=(now - latest_reference.received_sec) * 1000.0,
                )
                return
            self._wait_for_reference("no_reference_frame_ready", now)
            return
        reference_age = now - reference.received_sec
        if reference_age > self.args.max_image_age_sec and not virtual:
            self._camera_gap(
                "stale_reference_camera",
                now,
                receive_age_ms=reference_age * 1000.0,
            )
            return
        anchor_sec = reference.stamp_sec

        frame_interval_ms: float | None = None
        if self.last_episode_anchor_stamp_sec is not None:
            frame_interval = anchor_sec - self.last_episode_anchor_stamp_sec
            expected_interval = 1.0 / float(self.args.fps)
            frame_interval_ms = frame_interval * 1000.0
            interval_error_ratio = frame_interval_error_ratio(
                self.last_episode_anchor_stamp_sec,
                anchor_sec,
                float(self.args.fps),
            )
            if interval_error_ratio > self.args.max_frame_interval_error_ratio:
                self._camera_gap(
                    "reference_frame_interval",
                    now,
                    interval_ms=frame_interval_ms,
                    expected_interval_ms=expected_interval * 1000.0,
                    interval_error_ratio=interval_error_ratio,
                )
                return

        state_before, state_after = surrounding_samples(self.state_buffer, anchor_sec)
        if state_before is None or state_after is None:
            # These diagnostic bounds are unnecessary on the normal frame path.
            state_stamps = [sample.stamp_sec for sample in self.state_buffer]
            state_oldest_sec = min(state_stamps, default=None)
            state_latest_sec = max(state_stamps, default=None)

        if state_before is None:
            # State samples are chronological. Once the oldest retained sample
            # is newer than this image, a "before" sample can never arrive.
            self._invalidate_episode(
                "state_interpolation_before_missing",
                now,
                anchor_sec=anchor_sec,
                state_oldest_sec=state_oldest_sec,
                state_latest_sec=state_latest_sec,
                state_samples=len(self.state_buffer),
            )
            return
        if state_after is None:
            latest_receive_age = now - state_before.received_sec
            if latest_receive_age > self.args.max_state_age_sec:
                self._invalidate_episode(
                    "state_stream_stalled",
                    now,
                    anchor_sec=anchor_sec,
                    state_latest_sec=state_latest_sec,
                    receive_age_ms=latest_receive_age * 1000.0,
                    state_samples=len(self.state_buffer),
                )
                return
            # The reference image remains in its FIFO. Retry the same image
            # after the next state callback supplies the interpolation endpoint.
            self._wait_for_reference(
                "state_interpolation_after_not_ready",
                now,
                anchor_sec=anchor_sec,
                state_oldest_sec=state_oldest_sec,
                state_latest_sec=state_latest_sec,
                anchor_ahead_ms=(anchor_sec - state_before.stamp_sec) * 1000.0,
                state_samples=len(self.state_buffer),
            )
            return
        before_delta = anchor_sec - state_before.stamp_sec
        after_delta = state_after.stamp_sec - anchor_sec
        state_span = state_after.stamp_sec - state_before.stamp_sec
        if state_span > self.args.max_state_interpolation_gap_sec:
            self._invalidate_episode(
                "state_interpolation_gap",
                now,
                before_delta_ms=before_delta * 1000.0,
                after_delta_ms=after_delta * 1000.0,
                span_ms=state_span * 1000.0,
            )
            return
        before_age = now - state_before.received_sec
        after_age = now - state_after.received_sec
        if before_age > self.args.max_state_age_sec or after_age > self.args.max_state_age_sec:
            self._invalidate_episode(
                "state_interpolation_stale",
                now,
                before_age_ms=before_age * 1000.0,
                after_age_ms=after_age * 1000.0,
            )
            return

        interpolation_alpha = linear_interpolation_alpha(
            state_before.stamp_sec,
            state_after.stamp_sec,
            anchor_sec,
        )
        if interpolation_alpha is None:
            self._invalidate_episode("state_interpolation_order", now)
            return
        interpolated_state = (
            state_before.state.copy()
            if state_span <= 0
            else state_before.state + (state_after.state - state_before.state) * interpolation_alpha
        ).astype(np.float32, copy=False)

        frame: dict[str, Any] = {
            "task": self.args.task_name,
            "observation.state": interpolated_state,
        }
        if self.subtasks.enabled:
            # Do not label a prospective subtask until the operator confirms it.
            # Confirmed spans are filled into this column immediately before save.
            frame["subtask_index"] = np.array([-1], dtype=np.int64)
        sync_deltas_ms = {
            "state_before": (state_before.stamp_sec - anchor_sec) * 1000.0,
            "state_after": (state_after.stamp_sec - anchor_sec) * 1000.0,
        }
        receive_ages_ms = {
            "state_before": before_age * 1000.0,
            "state_after": after_age * 1000.0,
        }
        next_anchor_sec = None
        if self.alshm_reader is not None and reference_name in ("hand_left", "hand_right"):
            next_anchor_sec = next(
                (sample.stamp_sec for sample in self.image_buffers[reference_name] if sample.stamp_sec > anchor_sec),
                None,
            )
        matches = {}
        for camera_name in self.active_cameras:
            if camera_name == reference_name:
                image_match = None if virtual else (reference, 0.0)
            elif next_anchor_sec is not None and camera_name in ("rgbd_head_color", "rgbd_head_depth"):
                # The SDK pair carries identical timestamps, so both planes select the same publication.
                image_match = camera_sample_for_adjacent_frames(
                    self.image_buffers[camera_name], anchor_sec, next_anchor_sec, self.args.max_sync_delta_sec
                )
            else:
                image_match = nearest_sample(self.image_buffers[camera_name], anchor_sec)
            if image_match is None:
                if fill is not None:
                    matches[camera_name] = None
                    continue
                self._invalidate_episode(f"missing_camera:{camera_name}", now)
                return
            image_sample, image_delta = image_match
            if image_delta > self.args.max_sync_delta_sec:
                if self._defer_sdk_head(camera_name, reference, now):
                    return
                if fill is not None and image_sample.source_ns is not None and reference.source_ns is not None:
                    matches[camera_name] = image_sample
                    continue
                self._camera_gap(
                    f"unsynchronized_camera:{camera_name}",
                    now,
                    sync_delta_ms=image_delta * 1000.0,
                    signed_camera_minus_anchor_ms=(image_sample.stamp_sec - anchor_sec) * 1000,
                    anchor_stamp_sec=anchor_sec, anchor_camera=reference_name, frame_interval_ms=frame_interval_ms,
                    candidate_stamp_sec=image_sample.stamp_sec, candidate_read_sec=image_sample.received_sec,
                    max_delta_ms=self.args.max_sync_delta_sec * 1000, frame_index=self.current_episode_frames,
                )
                return
            image_age = now - image_sample.received_sec
            if image_age > self.args.max_image_age_sec:
                self._camera_gap(
                    f"stale_camera:{camera_name}",
                    now,
                    receive_age_ms=image_age * 1000.0,
                )
                return
            matches[camera_name] = image_sample
        if fill is not None:
            try:
                plan = fill.plan(matches, self.image_buffers, reference.source_ns, reference_name, virtual,
                    self.current_episode_frames, round(self.started_sec*1e9), now, self.args.max_sync_delta_sec,
                    self.args.max_image_age_sec, dagger.same_camera_authority if dagger is not None else None)
            except CameraGap as exc:
                self._camera_gap(str(exc), now, frame_index=self.current_episode_frames, anchor_stamp_sec=anchor_sec)
                return
        matched_images = plan.images if fill is not None else matches
        for camera_name, image_sample in matched_images.items():
            frame[f"observation.images.{camera_name}"] = image_sample.image_hwc
            if camera_name in self.channel_first_cameras:
                frame[f"observation.images.{camera_name}"] = np.transpose(image_sample.image_hwc, (2, 0, 1))
            sync_deltas_ms[f"image:{camera_name}"] = (
                (image_sample.source_ns - reference.source_ns) / 1e6
                if image_sample.source_ns is not None and reference.source_ns is not None
                else (image_sample.stamp_sec - anchor_sec) * 1000.0)
            receive_ages_ms[f"image:{camera_name}"] = (now - image_sample.received_sec) * 1000.0

        action_result = self._build_action(anchor_sec, interpolated_state, now)
        if action_result is None:
            self._invalidate_episode("missing_stale_or_noncausal_action", now)
            return
        action, action_deltas_ms, action_ages_ms = action_result
        frame["action"] = action
        sync_deltas_ms.update(action_deltas_ms)
        receive_ages_ms.update(action_ages_ms)

        if not self._append_eef(frame, anchor_sec, now, sync_deltas_ms, receive_ages_ms):
            return
        if getattr(self, "hand_sensors", None) is not None:
            try:
                sensor_fields, sensor_offsets = self.hand_sensors.match(
                    anchor_sec, now, self.args.max_sync_delta_sec, self.args.max_state_age_sec
                )
            except ValueError as exc:
                self._invalidate_episode("hand_sensor_sync_failed", now, detail=str(exc))
                return
            frame.update(sensor_fields)
            sync_deltas_ms.update(sensor_offsets)

        if dagger is not None:
            try:
                labels = dagger.frame(anchor_sec, action_deltas_ms, self.args.max_action_hold_sec)
            except ValueError as exc:
                self._invalidate_episode(
                    "missing_dagger_provenance", now, detail=str(exc), anchor_sec=anchor_sec,
                    started_ns=dagger.started_ns,
                    label_oldest_ns=dagger.labels[0]["timestamp_ns"] if dagger.labels else None,
                    label_latest_ns=dagger.labels[-1]["timestamp_ns"] if dagger.labels else None,
                )
                return
            frame.update({key: np.asarray(value, dtype=np.int64).reshape(-1) for key, value in labels.items()})
        self.storage_budget.admit(frame)
        self.dataset.add_frame(frame)
        if fill is not None:
            fill.commit(plan, reference.source_ns, virtual, self.current_episode_frames)
        if dagger is not None:
            dagger.expert_frames += int(any(labels["dagger.action_train_mask"]))
        for camera_name, image_sample in matched_images.items():
            if fill is None or camera_name not in plan.repairs:
                self._consume_image_sample(camera_name, image_sample)
            else:
                # Do not consume a later real exposure used to detect a gap.
                # A held sample may no longer be in the FIFO at all.
                fifo = self.image_buffers[camera_name]
                while fifo and (fifo[0].stamp_sec <= image_sample.stamp_sec or
                                (fifo[0].bad_jpeg_id is not None and fifo[0].stamp_sec <= anchor_sec)):
                    fifo.popleft()
        self.last_reference_stamp_sec = anchor_sec
        self._pending_sdk_head = None
        self.last_episode_anchor_stamp_sec = anchor_sec
        self.frames_written += 1
        self.session_frames_written += 1
        self.current_episode_frames += 1
        frame_index = self.current_episode_frames - 1
        self._drain_tactile_events(frame_index=frame_index, anchor=anchor_sec)
        self._log_sync({
            "event": "frame",
            "episode_index": self.active_episode_index,
            "frame_index": frame_index,
            "frame": self.frames_written,
            "current_episode_frames": self.current_episode_frames,
            "wall_time": now,
            "anchor_camera": reference_name,
            "anchor_stamp_sec": anchor_sec,
            "frame_interval_ms": frame_interval_ms,
            "state_interpolation_alpha": interpolation_alpha,
            "sync_deltas_ms": sync_deltas_ms,
            "receive_ages_ms": receive_ages_ms,
            **({'camera_repairs': list(plan.repairs.values())} if fill is not None and plan.repairs else {}),
        })
        if now - self.last_progress >= 5.0:
            elapsed = now - self.last_progress
            window_frames = self.session_frames_written - self.last_progress_frame_count
            fps = window_frames / elapsed if elapsed > 0 else 0.0
            self.get_logger().info(
                f"frames={self.frames_written}, current_episode_frames={self.current_episode_frames}, "
                f"saved_episodes={self.saved_episodes}, waiting_ticks={self.record_ticks_waited}, "
                f"invalidated={self.episodes_invalidated}, recording={self.is_recording}, effective_fps={fps:.2f}"
            )
            self.last_progress = now
            self.last_progress_frame_count = self.session_frames_written

    def _append_eef(self, frame, anchor_sec, now, deltas, ages) -> bool:
        """Append pose channels only after joint/control provenance is resolved.

        Matching stays on the image clock and never blocks the ROS executor.
        DAgger control remains joint-based; its labels still refer to the joint
        proxy commands, while appended EEF targets are controller telemetry.
        """
        if self.args.with_eef_state:
            try:
                pose, pose_deltas, pose_ages = synchronized_pose(
                    self.eef_state_buffer, anchor_sec, now,
                    max_gap=self.args.max_state_interpolation_gap_sec, max_age=self.args.max_state_age_sec)
            except EefSyncError as exc:
                if exc.wait:
                    self._wait_for_reference(str(exc), now, anchor_sec=anchor_sec)
                else:
                    self._invalidate_episode(str(exc), now, anchor_sec=anchor_sec)
                return False
            frame["observation.state"] = np.concatenate((frame["observation.state"], pose))
            deltas.update(pose_deltas)
            ages.update(pose_ages)
        if self.args.with_eef_action:
            sample = self._held_signal(self.action_eef_buffer, anchor_sec, now)
            if sample is None:
                self._invalidate_episode("missing_stale_or_noncausal_eef_action", now, anchor_sec=anchor_sec)
                return False
            frame["action"] = np.concatenate((frame["action"], sample.value))
            deltas["eef_action"] = (sample.stamp_sec - anchor_sec) * 1000
            ages["eef_action"] = (now - sample.received_sec) * 1000
        return True

    def _drain_tactile_events(self, **boundary) -> None:
        if self.tactile_events is not None:
            for event in self.tactile_events.drain(**boundary):
                self._log_sync(event)

    def _log_sync(self, event: dict[str, Any]) -> None:
        if self.sync_log is None or self.sync_log_failed:
            return
        try:
            self.sync_log.write_event(event)
        except OSError as exc:
            self.sync_log_failed = True
            self.get_logger().error(f"sync diagnostic log unavailable: {exc}")
            # Keep the object for the controlled shutdown barrier. Joining a
            # stuck disk worker here would freeze the acquisition callback.
            if self.is_recording:
                self._invalidate_episode('sync_log_write_failed', time.time(), detail=str(exc))

    def _flush_sync_log(self) -> None:
        """Detect buffered write failures before acknowledging start/publication.

        Do not flush every frame: disk latency must not enter the 30 Hz loop.
        A failed diagnostic stream remains latched until session restart; a
        discard must not silently allow a new episode without its sync record.
        """
        if self.sync_log_failed:
            raise OSError('sync log failed; resolve storage and restart the session')
        if self.sync_log is not None:
            try:
                self.sync_log.flush()
            except OSError:
                self.sync_log_failed = True
                raise

    def has_pending_episode(self) -> bool:
        if self.dataset is None:
            return False
        if self.episode_invalid:
            return True  # A failed save may already have popped buffer['size'].
        return self.dataset.has_pending_frames()

    def _reset_episode_state(self) -> None:
        """Return all in-memory episode bookkeeping to the paused state."""

        self.current_episode_frames = 0
        self.is_recording = False
        if self.jpeg_fill is not None:
            self.jpeg_fill.reset()
        self._pending_sdk_head = None
        self._last_catchup_anchor = None
        self._catchup_attempts = 0
        for choices in self._camera_choices.values():
            choices.clear()
        self.episode_invalid = False
        self.episode_invalid_reason = None
        self.last_episode_anchor_stamp_sec = None
        if self.storage_budget is not None:
            self.storage_budget.started = None
        self.reported_image_overflows.clear()
        self.subtasks.reset()
        if getattr(self, "dagger", None) is not None:
            self.dagger.reset()

    def _acquire_motion_lock(self) -> bool:
        """Hold the robot motion lock only while an episode is recording."""

        if self.motion_lock_handle is None:
            return True
        try:
            fcntl.flock(self.motion_lock_handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self.get_logger().warn("episode start refused: motion lock is held by a reset command")
            return False
        return True

    def _release_motion_lock(self) -> None:
        if self.motion_lock_handle is not None:
            fcntl.flock(self.motion_lock_handle.fileno(), fcntl.LOCK_UN)

    def _clear_warmup_images(self) -> None:
        """Drop the anchor backlog, retaining one cross-camera boundary neighbor.

        A camera may lead the first new anchor by just a few milliseconds.
        Clearing that neighbor manufactures a gap when the next frame is more
        than MAX_SYNC_DELTA_SEC away. This is matching context, not a saved
        pre-start row: normal timestamp/age checks still apply to every row.
        """
        for name, buffer in self.image_buffers.items():
            neighbor = self.latest_images.get(name) if name != self.sync_reference_camera else None
            buffer.clear()
            if neighbor is not None:
                buffer.append(neighbor)

    def start_episode(self, reason: str, request_id: str | None = None) -> bool:
        # Both keyboard and VR clients need an explicit outcome, including a
        # rejected start. Sending a command alone does not mean recording began.
        rejection = None
        background = getattr(self, 'background_saves', None)
        if background:
            self._poll_background_saves()
            if background.error or background.pending >= background.limit:
                self._write_command_status('start', False, request_id,
                    message='后台保存失败，数据保留' if background.error else '后台保存队列已满，请等待落盘')
                return False
            if self.dataset is None:
                self._open_episode_dataset()
        if self.save_failed:
            rejection = "previous save failed; inspect dataset and restart the collector"
        elif self.sync_log_failed:
            rejection = "sync log failed; resolve storage and restart the collector"
        elif self.dataset is None:
            rejection = "dataset is not ready yet"
        elif self.is_recording:
            rejection = "episode is already recording"
        elif self.episode_invalid:
            rejection = "invalid episode must be discarded before starting another episode"
        elif self.has_pending_episode() or self.current_episode_frames > 0:
            rejection = "pending episode frames still exist"
        elif not self._acquire_motion_lock():
            rejection = "robot motion lock is busy"
        if rejection:
            self.get_logger().warn(rejection)
            self._write_command_status("start", False, request_id, message=rejection)
            return False
        self._reset_episode_state()
        try:
            # Finish any earlier log work BEFORE establishing the new camera
            # boundary. The new start record is flushed by its async receipt.
            self._flush_sync_log()
            self.storage_budget.start()
        except (OSError, RuntimeError) as exc:
            self._release_motion_lock()
            self._write_command_status('start', False, request_id, message=f"storage unavailable: {exc}")
            return False
        episode_index = self.saved_episodes + (background.pending if background else 0)
        self.active_episode_index = episode_index
        # Warmup frames are useful for dataset creation but belong before the
        # operator's start command. Clear them so a full warmup FIFO is not
        # mistaken for an overflow in the new episode.
        reference_baseline = (
            self.image_buffers[self.sync_reference_camera][-1].stamp_sec
            if self.sync_reference_camera and self.image_buffers[self.sync_reference_camera]
            else None
        )
        self._clear_warmup_images()
        self.is_recording = True
        # Do not use an image captured before the operator pressed Enter. The
        # next timer tick waits for a strictly newer reference-camera frame.
        self.last_reference_stamp_sec = reference_baseline
        # Start a fresh reporting window so time spent paused between episodes
        # does not artificially lower the displayed effective FPS.
        self.started_sec = time.time()
        if self.alshm_reader is not None:
            # SDK publication times use the host epoch. The native ring may
            # still contain pre-start frames that our Python FIFO never saw.
            self.last_reference_stamp_sec = max(reference_baseline or self.started_sec, self.started_sec)
        if self.tactile_events is not None:
            self.tactile_events.begin(episode_index, self.started_sec)
        if getattr(self, "dagger", None) is not None:
            self.dagger.started_ns = time.time_ns()
        self.last_progress = self.started_sec
        self.last_progress_frame_count = self.session_frames_written
        self._log_sync({
            "event": "episode_started",
            "episode_index": episode_index,
            "reason": reason,
            "wall_time": self.started_sec,
            "image_decoding": self.image_decoding,
            "allow_jpeg_frame_fill": self.jpeg_fill is not None,
        })
        if self.episode_invalid:
            self._write_command_status('start', False, request_id, message=self.episode_invalid_reason)
            return False
        self.get_logger().info(f"episode {episode_index} started ({reason})")
        self._write_command_status(
            "start", True, request_id, episode_index=episode_index, message="episode started"
        )
        return True

    def mark_subtask(self, request_id: str | None = None) -> bool:
        """Close a nonempty accepted-frame span, saving on the final mark.

        Commands and add_frame run on the same recorder thread, so the boundary
        cannot race a frame write. Frames still waiting in camera FIFOs are not
        included: this is an operator annotation, not hardware time alignment.
        """
        if not self.is_recording or self.episode_invalid or self.save_failed:
            self._write_command_status("mark_subtask", False, request_id,
                                       message="a valid recording episode is required")
            return False
        try:
            complete = self.subtasks.mark(self.current_episode_frames)
        except ValueError as exc:
            self._write_command_status("mark_subtask", False, request_id, message=str(exc))
            return False
        # Do not write/flush a sidecar or relabel all frames here. The small
        # receipt is asynchronous; spans/labels are materialized only on save.
        if complete:
            return self.save_current_episode("subtasks_complete", request_id)
        self._write_command_status("mark_subtask", True, request_id, episode_index=getattr(self, "active_episode_index", None) or self.saved_episodes,
                                   frames=self.current_episode_frames, message="subtask confirmed")
        return True

    def save_current_episode(self, reason: str, request_id: str | None = None, *, dagger_outcome: dict | None = None) -> bool:
        if self.save_failed:
            self._write_command_status("save", False, request_id, message="save failed: previous result uncertain; no retry")
            return False
        if self.episode_invalid:
            invalid_reason = self.episode_invalid_reason or "unknown synchronization failure"
            self.get_logger().warn(
                f"save rejected because episode is invalid ({invalid_reason}); discarding entire episode"
            )
            if getattr(self, "dagger", None) is not None:
                # The authority supervisor consumes discard acknowledgements to close a failed trial.
                return self.discard_current_episode(f"invalid:{invalid_reason}", request_id)
            self.discard_current_episode(f"invalid:{invalid_reason}", request_id, rejected_save=True)
            return False
        if (getattr(self, "dagger", None) is not None and self.is_recording
                and self.dataset is not None and self.current_episode_frames == 0):
            return self.discard_current_episode("empty_dagger_episode", request_id)
        if self.dataset is None or not self.has_pending_episode() or self.current_episode_frames <= 0:
            self.is_recording = False
            self._drain_tactile_events(end="empty_episode")
            self._release_motion_lock()
            self.get_logger().warn(f"no pending episode to save ({reason})")
            self._write_command_status(
                "save",
                False,
                request_id,
                message="no pending episode to save",
            )
            return False
        episode_index = self.active_episode_index if getattr(self, "background_saves", None) else self.saved_episodes
        episode_frames = self.current_episode_frames
        quality = self._camera_quality()
        if quality and quality["truncated"]:
            dagger_outcome = None  # A truncated trial is not an operator-confirmed success or failure.
        task_outcome = None
        if dagger_outcome is not None:
            try:
                if getattr(self, "dagger", None) is None:
                    raise ValueError("Task outcome confirmation requires DAgger recording")
                task_outcome = success_annotation(dagger_outcome, trial_id=self.dagger.trial_id,
                    episode_index=episode_index, task=self.args.task_name, frames=episode_frames,
                    expert_frames=self.dagger.expert_frames, request_id=request_id)
            except ValueError as exc:
                self._write_command_status("save", False, request_id, message=str(exc))
                return False
        self._drain_tactile_events(end="recording_stopped_for_save")
        if getattr(self, 'background_saves', None):
            return self._queue_current_episode(reason, request_id, task_outcome)
        subtask_status = self.subtasks.progress()
        self.get_logger().info(
            f"saving episode {episode_index} with {episode_frames} frame(s) ({reason})"
        )
        self.is_recording = False
        save_started = time.perf_counter()
        save_stages = {}
        try:
            self._check_save_storage(wait_for_images=True)
            save_stages["drain_and_storage_check"] = time.perf_counter() - save_started
            stage_first_frames(self.dataset, self.episode_store.work, episode_index)
            annotation_paths = None
            manifest = self._prepare_subtasks(episode_index, episode_frames, reason, subtask_status)
            if manifest is not None:
                annotation_paths = prepare_annotation(self.episode_store.work, manifest)
                subtask_status["annotation_file"] = str(Path(self.args.output_dir) /
                                                       annotation_paths[1].relative_to(self.episode_store.work))
            if task_outcome is not None:
                outcome_path = self.episode_store.work / "annotations/dagger" / f"episode_{episode_index:06d}.json"
                outcome_path.parent.mkdir(parents=True, exist_ok=True)
                if outcome_path.exists():
                    raise RuntimeError(f"DAgger outcome already exists: {outcome_path}")
                write_json_atomic(outcome_path, task_outcome)
            stage_started = time.perf_counter()
            with accelerated_rgb_encoding(self.dataset, self.hardware_video_encoder) as encoding_receipt:
                self.dataset.save_episode(parallel_encoding=False)
            if encoding_receipt is not None:
                encoding_receipt.update(episode_index=episode_index, frames=episode_frames, fps=int(self.args.fps))
                encoding_path = (self.episode_store.work / 'annotations/video_encoding'
                                 / f'episode_{episode_index:06d}.json')
                encoding_path.parent.mkdir(parents=True, exist_ok=True)
                if encoding_path.exists():
                    raise RuntimeError(f'Video encoding receipt already exists: {encoding_path}')
                write_json_atomic(encoding_path, encoding_receipt)
            save_stages["encode_and_write"] = time.perf_counter() - stage_started
            stage_started = time.perf_counter()
            self.dataset.finalize()
            save_stages["finalize"] = time.perf_counter() - stage_started
            if self.jpeg_fill is not None:
                write_fill_manifest(self.episode_store.work, episode_index, episode_frames, self.jpeg_fill.audit())
            if annotation_paths is not None:
                os.replace(*annotation_paths)
            self._flush_sync_log()
            stage_started = time.perf_counter()
            self.episode_store.commit(episode_index)
            save_stages["durable_commit"] = time.perf_counter() - stage_started
        except Exception as exc:
            self.get_logger().error(f"failed to save episode {episode_index}: {exc}")
            self._invalidate_episode('episode_save_failed', time.time(), detail=str(exc))
            # An unresolved publication journal cannot be retried/discarded in
            # this process. Restart recovers it before opening the dataset.
            if self.episode_store.journal.exists():
                self.save_failed = True
                self.stop_requested = True
            self._write_command_status(
                "save",
                False,
                request_id,
                episode_index=episode_index,
                frames=episode_frames,
                message=f"save failed: {exc}",
            )
            return False
        self.saved_episodes += 1
        self.task_episode_counts[self.args.task_name] += 1
        self.session_saved_by_task[self.args.task_name] += 1
        self._log_sync(
            {
                "event": "episode_saved",
                "episode_index": episode_index,
                "frames": episode_frames,
                "reason": reason,
                "total_saved_episodes": self.saved_episodes,
                "save_seconds": time.perf_counter() - save_started,
                "stage_seconds": save_stages,
                "wall_time": time.time(),
            }
        )
        self._reset_episode_state()
        self._release_motion_lock()
        # Commit succeeded. Failure to prepare the NEXT workspace must not turn
        # this episode into an apparent failed save or trigger duplicate saves.
        self.dataset = None
        if not self.stop_requested:
            try:
                self._open_episode_dataset()
            except Exception as exc:
                self.stop_requested = True
                self.get_logger().error(f"episode saved; next workspace unavailable: {exc}")
        self._write_command_status(
            "save",
            True,
            request_id,
            episode_index=episode_index,
            frames=episode_frames,
            message="episode saved",
            subtask_status=subtask_status,
            **({"camera_quality": quality} if quality is not None else {}),
            **({"task_outcome": task_outcome} if task_outcome is not None else {}),
        )
        return True

    def _camera_quality(self):
        if self.jpeg_fill is not None:
            return dict(cameras=self.jpeg_fill.summary(), truncated=self.jpeg_fill.truncation is not None)
        return None

    def _check_save_storage(self, *, wait_for_images):
        if wait_for_images:  # Background publication owns and drains its own image writer.
            self.dataset.writer.image_writer.wait_until_done()
        self.storage_budget.refresh()
        self.storage_budget.check(saving=True)

    def _prepare_subtasks(self, index, frames, reason, progress):
        if not self.subtasks.enabled:
            return None
        manifest = self.subtasks.manifest(index, self.args.task_name, frames, self.args.fps, reason)
        self.subtasks.apply_to_buffer(self.dataset, frames)
        progress.update(complete=manifest["annotation_complete"], needs_review=manifest["needs_review"])
        return manifest

    def _queue_current_episode(self, reason, request_id, outcome):
        background = self.background_saves
        index, frames = self.active_episode_index, self.current_episode_frames
        progress = self.subtasks.progress()
        self.is_recording = False
        started = time.monotonic()
        try:
            self._check_save_storage(wait_for_images=False)
            annotation = self._prepare_subtasks(index, frames, reason, progress)
            receipt = dict(request_id=request_id, task=self.args.task_name, frames=frames,
                           image_decoding=self.image_decoding,
                           reserved_bytes=self.storage_budget.bytes,
                           expert_frames=self.dagger.expert_frames if self.dagger else 0,
                           subtasks=progress, task_outcome=outcome, reason=reason)
            quality = self._camera_quality()
            if quality is not None:
                receipt['camera_quality'] = quality
                write_fill_manifest(self.dataset.root, index, frames, self.jpeg_fill.audit())
            self._flush_sync_log()
            background.submit(self.dataset, index, receipt, annotation, outcome)
        except Exception as exc:
            self._release_motion_lock()
            self._invalidate_episode('background_staging_failed', time.time(), detail=str(exc))
            self._write_command_status('save', False, request_id, message=f'save failed: {exc}')
            return False
        self.dataset = None
        self._reset_episode_state()
        self._release_motion_lock()
        self._log_sync(dict(event='episode_save_queued', episode_index=index, frames=frames,
                            staging_seconds=time.monotonic()-started, wall_time=time.time()))
        self._write_command_status('save_queued', True, request_id, episode_index=index, frames=frames,
                                   message='本条已进入后台保存，可以开始下一条；尚未确认落盘',
                                   subtask_status=progress, task_outcome=outcome, camera_quality=quality)
        self.storage_budget.extra_reserve = background.reserved_bytes
        self._publish_background_status()
        return True

    def _publish_background_status(self):
        if not self.args.status_file:
            return
        background = self.background_saves
        write_json_atomic(Path(self.args.status_file).with_name('.official_background_saves.json'),
            dict(pending=background.pending, error=background.error,
                 completed=background.completed, total_saved_episodes=self.saved_episodes,
                 wall_time=time.time()))

    def _poll_background_saves(self, wait=False):
        background = getattr(self, 'background_saves', None)
        if not background:
            return True
        try:
            results = background.poll(wait=wait)
        except Exception as exc:
            if self.is_recording and not self.episode_invalid:
                self._invalidate_episode('background_save_failed', time.time(), detail=str(exc))
            if not getattr(self, '_background_error_logged', False):
                self.get_logger().error(f'background save failed; raw data retained: {exc}')
                self._background_error_logged = True
                self._publish_background_status()
            return False
        self.storage_budget.extra_reserve = background.reserved_bytes
        for result in results:
            self.saved_episodes += 1
            self.task_episode_counts[result['task']] += 1
            self.session_saved_by_task[result['task']] += 1
            self._log_sync(dict(event='episode_saved', **{k:v for k,v in result.items() if k != 'event'}))
            self.get_logger().info(f"[SAVED BACKGROUND] Episode {result['episode_index']} | {result['frames']} frames")
        if results:
            self._publish_background_status()
        return not bool(background.error)

    def discard_current_episode(
        self, reason: str, request_id: str | None = None, *, rejected_save: bool = False
    ) -> bool:
        event = "save" if rejected_save else "discard"
        if self.save_failed:
            self._write_command_status(event, False, request_id,
                                       message="discard failed: previous save result uncertain; inspect dataset")
            return False
        invalid_reason = self.episode_invalid_reason
        self._drain_tactile_events(end="episode_discarded")
        has_buffered_frames = self.has_pending_episode() and self.current_episode_frames > 0
        if self.dataset is None or (not has_buffered_frames and not self.episode_invalid
                                    and not (getattr(self, "dagger", None) and self.is_recording)):
            self.is_recording = False
            self._release_motion_lock()
            self.get_logger().warn(f"no pending episode to discard ({reason})")
            self._write_command_status(
                event,
                False,
                request_id,
                message="no pending episode to discard",
            )
            return False
        discarded_frames = self.current_episode_frames
        quality = self._camera_quality()
        self.get_logger().warn(
            f"discarding current episode buffer with {discarded_frames} frame(s) ({reason})"
        )
        try:
            # Includes a partially submitted first frame with frame_count=0.
            capture = Path(self.dataset.root) if getattr(self, 'background_saves', None) else None
            self._close_episode_dataset()
            if capture is not None:
                import shutil
                shutil.rmtree(capture.parent)
            else:
                self.episode_store.discard()
        except Exception as exc:
            self.is_recording = False
            self._release_motion_lock()
            self._invalidate_episode('episode_discard_failed', time.time(), detail=str(exc))
            self._write_command_status(event, False, request_id, frames=discarded_frames,
                                       message=f"discard failed: {exc}")
            return False
        self.frames_written -= discarded_frames
        self.session_frames_written -= discarded_frames
        self.discarded_episodes += 1
        self.session_discarded_by_task[self.args.task_name] += 1
        self._log_sync(
            {
                "event": "episode_discarded",
                "reason": reason,
                "invalid_reason": invalid_reason,
                "discarded_frames": discarded_frames,
                "total_discarded_episodes": self.discarded_episodes,
                "wall_time": time.time(),
            }
        )
        self._reset_episode_state()
        self._release_motion_lock()
        if not self.stop_requested:
            try:
                self._open_episode_dataset()
            except Exception as exc:
                self.stop_requested = True
                self.get_logger().error(f"episode discarded; next workspace unavailable: {exc}")
        self._write_command_status(
            event,
            not rejected_save,
            request_id,
            frames=discarded_frames,
            message=(f"invalid episode discarded: {invalid_reason}" if invalid_reason else "episode discarded"),
            **({"camera_quality": quality} if quality is not None else {}),
        )
        return True

    def seal_batch(self, request_id=None):
        """Checkpoint already committed episodes without ending the recording service."""
        if self.is_recording or self.has_pending_episode() or self.save_failed or self.episode_invalid:
            self._write_command_status("seal", False, request_id, message="请先保存或丢弃当前条，再按 F 封口；数据保留")
            return False
        if not self._poll_background_saves(wait=True):
            self._write_command_status('seal', False, request_id, message='后台保存失败，暂存数据保留，请勿重录覆盖')
            return False
        if self.episode_store.journal.exists():
            self._write_command_status("seal", False, request_id, message="发布结果未确认，不能封口")
            return False
        try:
            self._flush_sync_log()
            write_json_atomic(Path(self.args.output_dir) / "meta" / "collection_seal.json",
                              {"total_episodes": self.saved_episodes, "wall_time": time.time(),
                               "request_id": request_id})
            seal_path = Path(self.args.output_dir) / "meta" / "collection_seal.json"
            with seal_path.open("rb") as handle:
                os.fsync(handle.fileno())
            fd = os.open(seal_path.parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)
        except Exception as exc:
            self._write_command_status("seal", False, request_id, message=f"封口失败：{exc}")
            return False
        self._write_command_status("seal", True, request_id,
                                   message="本批已封口，程序保持运行，可以开始下一条")
        return True

    def request_quit(self, reason: str) -> None:
        self._log_sync({"event": "quit_requested", "reason": reason, "wall_time": time.time()})
        self.stop_requested = True

    def process_control_commands(self) -> None:
        self._poll_background_saves()
        while True:
            if self.mark_status_future is not None:
                if not self.mark_status_future.done():
                    return  # Recording timers continue; only commands wait.
                completed_receipt = self.mark_status_future
                self.mark_status_future = None
                try:
                    completed_receipt.result()
                except Exception as exc:
                    self._invalidate_episode('receipt_write_failed', time.time(), detail=str(exc))
                    if self.mark_status_future is not None:
                        continue
                else:
                    self.pending_start_payload = None
            try:
                command_line = self.control_queue.get_nowait()
            except Empty:
                break

            parts = command_line.split(maxsplit=2)
            command = parts[0].lower()
            request_id = parts[1] if len(parts) >= 2 else None
            metadata = None
            if command == "guarded_start":
                from collector.sensors.tactile_limit import reject_unverified_factory_limit
                try:
                    if len(parts) != 3:
                        raise ValueError("missing request ID or tactile limit")
                    metadata = json.loads(parts[2])
                    if not isinstance(metadata, dict) or set(metadata) != {"gripper_tactile_limit_n"}:
                        raise ValueError("expected exactly gripper_tactile_limit_n")
                    reject_unverified_factory_limit(metadata["gripper_tactile_limit_n"])
                except ValueError as exc:
                    self._write_command_status("start", False, request_id, message=f"guarded start rejected: {exc}")
                continue  # Never fall through to the unguarded start or aliases.
            if len(parts) == 3:
                try:
                    metadata = json.loads(parts[2])
                    if command != "save" or not isinstance(metadata, dict):
                        raise ValueError("Only save accepts a task outcome object")
                except ValueError as exc:
                    self._write_command_status(command, False, request_id, message=f"invalid command metadata: {exc}")
                    continue
            if command in ("start", "enter", "resume"):
                self.start_episode(f"command:{command}", request_id)
            elif command == "save":
                self.save_current_episode("command:save", request_id,
                                          **({"dagger_outcome": metadata} if metadata is not None else {}))
            elif command == "mark_subtask":
                self.mark_subtask(request_id)
            elif command == "discard":
                self.discard_current_episode("command:discard", request_id)
            elif command == "seal":
                self.seal_batch(request_id)
            elif command == "quit":
                self.request_quit("command:quit")
            else:
                self.get_logger().warn(f"unknown control command: {command}")

    def finish(self) -> None:
        self.stop_requested = True
        self._drain_tactile_events(end="shutdown")
        self.mark_status_writer.shutdown(wait=True)
        self.receipt_writer_closed = True
        pending = self.mark_status_future
        self.mark_status_future = None
        if pending is not None:
            try:
                pending.result()
            except Exception as exc:
                self._invalidate_episode('receipt_write_failed', time.time(), detail=str(exc))
            else:
                self.pending_start_payload = None
        try:
            if self.dataset is not None and not self.save_failed:
                if self.episode_invalid:
                    self.discard_current_episode("shutdown:invalid_episode")
                elif getattr(self, "dagger", None) is not None and self.is_recording:
                    self.discard_current_episode("shutdown:unconfirmed_dagger_trial")
                elif self.has_pending_episode() and self.current_episode_frames > 0:
                    self.save_current_episode("shutdown")
            self._poll_background_saves(wait=True)
            self._close_episode_dataset()
            if (self.episode_store is not None and not self.save_failed and not self.episode_invalid
                    and not self.episode_store.journal.exists()):
                self.episode_store.discard()
        finally:
            if self.head_cadence is not None:
                self.head_cadence.close()
                self.head_cadence = None
            if getattr(self, 'background_saves', None):
                self.background_saves.close()
            for reader in self.shm_readers.values():
                reader.close()
            self.jpeg_failures.close()
            if self.alshm_reader is not None:
                self.alshm_reader.close()
            if self.hand_sensors is not None:
                self.hand_sensors.close()
            if self.storage_budget is not None:
                self.storage_budget.close()
            if self.episode_store is not None:
                self.episode_store.close()
            if self.sync_log is not None:
                try:
                    self.sync_log.close()
                except OSError as exc:
                    self.get_logger().error(f"sync log close failed: {exc}")
                self.sync_log = None
            self._release_motion_lock()
            if self.motion_lock_handle is not None:
                self.motion_lock_handle.close()
                self.motion_lock_handle = None
        if getattr(self, 'background_saves', None) and self.background_saves.error:
            raise RuntimeError('Background save failed; raw jobs retained; restart with BACKGROUND_SAVE=1 for recovery')


def gc_pause_observer(node):
    """Use the same pause measurement in the deployed process and passive tests."""
    started = {}
    def observe(phase, info):
        generation = info['generation']
        if phase == 'start':
            started[generation] = time.perf_counter()
        elif generation in started:
            duration_ms = (time.perf_counter() - started.pop(generation)) * 1000
            if duration_ms >= 20:
                node._recent_gc_pause = dict(generation=generation, duration_ms=duration_ms, wall_time=time.time())
    return observe


def main(args=None) -> None:
    if args is None:
        args = parse_args()
    # The ROS recorder is single-threaded; avoid a second OpenCV worker pool
    # competing with LeRobot image writers and the robot's control processes.
    cv2.setNumThreads(1)
    # Ordinary/VR/subtask captures need the same bounded native worker pools
    # as DAgger; final video encoding remains a separate save-time operation.
    import torch
    import pyarrow as pa
    torch.set_num_threads(1)
    torch.set_num_interop_threads(1)
    pa.set_cpu_count(1)
    pa.set_io_thread_count(1)
    print(f"Recorder resources: cpus={sorted(os.sched_getaffinity(0))}, "
          f"nice={os.getpriority(os.PRIO_PROCESS, 0)}, torch_threads=1, arrow_threads=1",
          flush=True)
    rclpy.init()
    node = OfficialLeRobotRecorder(args)
    record_gc_pause = gc_pause_observer(node)
    gc.callbacks.append(record_gc_pause)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def on_signal(signum, frame):
        if signum == signal.SIGUSR1:
            node.control_queue.put("save")
            return
        if signum == signal.SIGUSR2:
            node.control_queue.put("discard")
            return
        node.control_queue.put("quit")

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGUSR1, on_signal)
    signal.signal(signal.SIGUSR2, on_signal)
    try:
        # Start FIFO handling before warmup so launcher cleanup can stop a
        # recorder that is still waiting for state or camera readiness.
        node.start_control_listener()
        # Phase 1 deliberately runs before camera processes are launched. The
        # state callback writes ``state_ready_file``; the launcher observes it
        # and only then starts producing and publishing images.
        state_deadline = time.time() + args.state_warmup_sec
        while rclpy.ok() and time.time() < state_deadline and not node.stop_requested and not node.state_buffer:
            executor.spin_once(timeout_sec=0.05)
            node.process_control_commands()
        if node.stop_requested:
            return
        if not node.state_buffer:
            raise RuntimeError(
                f"No complete state packet received within {args.state_warmup_sec:g}s. "
                "Check the state topic and selected joint schema."
            )

        node.start_image_capture()
        # Phase 2 starts after state readiness and JPEG initialization. Wait
        # for every requested camera when possible, then let create_dataset()
        # apply MIN_CAMERAS and required-depth checks at the deadline.
        camera_deadline = time.time() + args.camera_warmup_sec
        while (
            rclpy.ok()
            and time.time() < camera_deadline
            and not node.stop_requested
            and not (node.all_requested_cameras_seen() and node.requested_eef_ready()
                     and not node.hand_sensor_problems())
        ):
            executor.spin_once(timeout_sec=0.05)
            node.process_control_commands()
        if node.stop_requested:
            return
        node.create_dataset()
        while rclpy.ok() and not node.stop_requested:
            executor.spin_once(timeout_sec=0.05)
            node.process_control_commands()
    finally:
        gc.callbacks.remove(record_gc_pause)
        try:
            node.finish()
        finally:
            executor.remove_node(node)
            node.destroy_node()
            rclpy.shutdown()
    print(f"frames_written={node.frames_written}")
    print(f"record_ticks_waited={node.record_ticks_waited}")
    print(f"episodes_invalidated={node.episodes_invalidated}")
    print(f"image_buffer_overflows={node.image_buffer_overflows}")
    print(f"episodes_saved={node.saved_episodes}")
    print(f"episodes_discarded={node.discarded_episodes}")
    print(f"dataset={args.output_dir}")


if __name__ == "__main__":
    main(_cli_args)
