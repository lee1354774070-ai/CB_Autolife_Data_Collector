"""Causal HG-DAgger provenance, independent of ROS and the policy framework.

The policy prefix is context, NOT an expert demonstration. Even after takeover,
an arm/gripper command from an earlier authority epoch must never become a
training target merely because a proxy republishes it with a newer timestamp.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math

from collector.schema.eef_schema import EEF_NAMES
from collector.schema.robot_schema import build_robot_schema

JOINT_LAYOUTS = {build_robot_schema(head, waist, upper).names
                 for head in (False, True) for waist, upper in ((False,False),(True,False),(False,True))}
DEFAULT_JOINTS = build_robot_schema(with_head=True, with_upper_waist=True).names


FIELDS = ("control_source", "is_intervention", "intervention_id", "train_mask",
          "authority_epoch", "anchor_timestamp_ns", "arm_command_timestamp_ns",
          "gripper_command_timestamp_ns")
FEATURES = {f"dagger.{key}": {"dtype": "int64", "shape": (1,), "names": [key]} for key in FIELDS}
for key in ("dagger.action_train_mask", "dagger.action_valid_mask"):
    FEATURES[key] = {"dtype": "int64", "shape": (len(DEFAULT_JOINTS),), "names": list(DEFAULT_JOINTS)}


def features_for_actions(action_names=DEFAULT_JOINTS):
    """Keep masks aligned; independent EEF reports do not prove expert origin."""
    names = tuple(action_names)
    joints = names[:-len(EEF_NAMES)] if names[-len(EEF_NAMES):] == EEF_NAMES else names
    if joints not in JOINT_LAYOUTS:
        raise ValueError("DAgger requires the configured collector joint order, optionally followed by EEF")
    return {**FEATURES, **{key: {"dtype": "int64", "shape": (len(names),), "names": list(names)}
                           for key in ("dagger.action_train_mask","dagger.action_valid_mask")}}


def timestamp_ns(value: object) -> int:
    # Refuse seconds, bools, strings, NaN, and implausible wall-clock stamps.
    if isinstance(value, bool) or not isinstance(value, int) or not 10**17 <= value < 2**63:
        raise ValueError("DAgger requires explicit Unix nanosecond timestamps")
    return value


@dataclass(frozen=True)
class ActionOrigin:
    effective_ns: int
    original_ns: int
    epoch: int
    valid: bool


class DaggerLabels:
    def __init__(self, capacity: int = 64, *, action_names=DEFAULT_JOINTS):
        self.names = features_for_actions(action_names)["dagger.action_train_mask"]["names"]
        self.labels: deque[dict] = deque(maxlen=capacity)
        self.arms: deque[ActionOrigin] = deque(maxlen=capacity)
        self.grippers: deque[ActionOrigin] = deque(maxlen=capacity)
        self.expert_frames = 0
        self.last_expert_frames = 0
        self.started_ns = 0
        self.ready = False
        self.trial_id = ""

    def reset(self) -> None:
        self.last_expert_frames = self.expert_frames
        self.expert_frames = 0
        self.ready = False
        self.trial_id = ""

    def ingest(self, packet: dict, *, gripper: bool = False) -> int:
        stamp = timestamp_ns(packet.get("timestamp_ns"))
        original = timestamp_ns(packet.get("original_command_timestamp_ns", stamp))
        epoch = packet.get("authority_epoch")
        if type(epoch) is not int or epoch < 0 or original > stamp:
            raise ValueError("invalid DAgger command origin")
        label = None if gripper else packet.get("dagger")
        if not gripper:
            if not isinstance(label, dict):
                raise ValueError("missing DAgger label")
            timestamp_ns(label.get("timestamp_ns"))
            boundary = timestamp_ns(label.get("authority_timestamp_ns"))
            if boundary > label["timestamp_ns"] or label.get("authority_epoch") != epoch:
                raise ValueError("invalid DAgger authority timestamp/epoch")
            if (type(label.get("control_source")) is not int or label["control_source"] not in (0, 1, 2)
                    or type(label.get("is_intervention")) is not int or label["is_intervention"] not in (0, 1)):
                raise ValueError("invalid DAgger source")
            if type(label.get("intervention_id")) is not int or label["intervention_id"] < 0:
                raise ValueError("invalid DAgger intervention id")
            if not isinstance(label.get("trial_id"), str) or not label["trial_id"]:
                raise ValueError("missing DAgger trial id")
        origin_epoch = packet.get("origin_authority_epoch", -1)
        if type(origin_epoch) is not int or origin_epoch < -1:
            raise ValueError("invalid DAgger origin epoch")
        valid = packet.get("command_valid", False)
        if type(valid) is not bool:
            raise ValueError("invalid command validity flag")
        origin = ActionOrigin(stamp, original, origin_epoch, valid)
        (self.grippers if gripper else self.arms).append(origin)
        if label is not None:
            self.labels.append(dict(label))
        return stamp

    def _label_at(self, stamp_ns):
        return max((x for x in reversed(self.labels) if self.started_ns <= x["timestamp_ns"] <= stamp_ns),
                    key=lambda x: x["timestamp_ns"], default=None)

    def same_camera_authority(self, source_ns, anchor_ns):
        """Borrow pixels only when command provenance covers both instants."""
        first, last = self._label_at(source_ns), self._label_at(anchor_ns)
        keys = ('trial_id', 'authority_epoch', 'control_source', 'is_intervention', 'intervention_id')
        return bool(first and last and source_ns >= last['authority_timestamp_ns']
                    and all(first[k] == last[k] for k in keys))

    def frame(self, anchor_sec: float, deltas_ms: dict[str, float], max_age_sec: float) -> dict[str, int | list[int]]:
        anchor = round(anchor_sec * 1e9)
        label = self._label_at(anchor)
        if label is None or anchor - label["timestamp_ns"] > max_age_sec * 1e9:
            raise ValueError("missing or stale DAgger label")
        if self.trial_id and label["trial_id"] != self.trial_id:
            raise ValueError("DAgger trial changed while recording")
        self.trial_id = label["trial_id"]
        origins = []
        for key, samples in (("action_body", self.arms), ("action_gripper", self.grippers)):
            delta = deltas_ms.get(key)
            if delta is None or not math.isfinite(delta) or delta > 0:
                raise ValueError("DAgger requires causal arm AND gripper targets")
            selected_ns = round((anchor_sec + delta / 1000) * 1e9)
            # The recorder currently stores seconds as float64; permit only its
            # sub-microsecond roundoff, not a different command generation.
            origin = next((x for x in reversed(samples) if abs(x.effective_ns - selected_ns) <= 512), None)
            if origin is None:
                raise ValueError("DAgger action origin was evicted")
            origins.append(origin)
        intervening = (label["control_source"] == 1 and label["is_intervention"] == 1
                       and label["intervention_id"] > 0)
        body, gripper = [int(x.valid and intervening and x.epoch == label["authority_epoch"]
                             and label["authority_timestamp_ns"] <= x.original_ns <= anchor)
                         for x in origins]
        # Preserve the old whole-frame contract; a held policy gripper must not
        # suppress valid body correction dimensions or become an expert label.
        action_mask = [0 if name in EEF_NAMES else gripper if name in ("left_gripper","right_gripper")
                       else body for name in self.names]
        valid_mask = [1 if name in EEF_NAMES else int(origins[int(name in ("left_gripper","right_gripper"))].valid)
                      for name in self.names]
        expert = body and gripper
        values = {key: int(label[key]) for key in
                  ("control_source", "is_intervention", "intervention_id", "authority_epoch")}
        values.update(train_mask=int(expert), anchor_timestamp_ns=anchor,
                      arm_command_timestamp_ns=origins[0].original_ns,
                      gripper_command_timestamp_ns=origins[1].original_ns)
        values["action_train_mask"] = action_mask
        values["action_valid_mask"] = valid_mask
        return {f"dagger.{key}": value for key, value in values.items()}


def validate_features(features: dict, enabled: bool) -> None:
    present = {key for key in features if key.startswith("dagger.")}
    if present != (set(FEATURES) if enabled else set()):
        raise ValueError("DAgger schema differs (including action_train_mask); use a new dataset directory; existing data is unchanged")
    if enabled:
        expected = features_for_actions(features.get("action", {}).get("names", DEFAULT_JOINTS))
        for key in expected:
            if features[key].get("dtype") != "int64" or list(features[key].get("shape", [])) != list(expected[key]["shape"]):
                raise ValueError(f"incompatible DAgger feature: {key}")
            if key in ("dagger.action_train_mask","dagger.action_valid_mask") and features[key].get("names") != expected[key]["names"]:
                raise ValueError("DAgger action mask joint order differs")


def success_annotation(metadata: dict, *, trial_id: str, episode_index: int,
                       task: str, frames: int, expert_frames: int,
                       request_id: str | None) -> dict:
    """Operator-confirmed episode outcome; never changes frame provenance."""
    if (not isinstance(metadata, dict)
            or set(metadata) != {"trial_id", "task_success", "human_takeover"}
            or type(metadata.get("task_success")) is not bool
            or type(metadata.get("human_takeover")) is not bool):
        raise ValueError("Invalid DAgger task outcome confirmation")
    if not trial_id or metadata["trial_id"] != trial_id:
        raise ValueError("DAgger task outcome confirmation belongs to a different trial")
    if expert_frames and not metadata["human_takeover"]:
        raise ValueError("Expert frames require a human takeover label")
    successful = metadata["task_success"]
    source = "human_intervention" if metadata["human_takeover"] else "autonomous"
    outcome = ("human_corrected_success" if metadata["human_takeover"] else "autonomous_success") if successful else "failure"
    return {"schema_version": 1, "episode_index": episode_index, "task": task,
            "frames": frames, "expert_frames": expert_frames, "trial_id": trial_id,
            "task_success": successful, "human_takeover": metadata["human_takeover"],
            "success_source": source if successful else None, "outcome": outcome,
            "annotation_source": "operator_confirmation", "request_id": request_id}
