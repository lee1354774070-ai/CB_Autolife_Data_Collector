"""Optional V3 posture reset: one factory request, verified by independent readback.

The reference is a commissioning artifact in SDK degrees, not a motion plan.
Never send its angles, clear a hardware fault, or manufacture a control ACK.
"""
from collections import deque
import fcntl
import json
import math
import re
import threading
import time

GROUPS = {"neck": 3, "leg_waist": 4, "left_arm": 7, "right_arm": 7}
FRESH_SEC, SETTLE_SEC = .25, .5


def positions(data):
    if not isinstance(data, dict):
        raise ValueError("Missing measured SDK joint positions")
    flat = []
    for name, size in GROUPS.items():
        values = data.get(name)
        if (not isinstance(values, list) or len(values) != size or
                not all(type(v) in (float, int) and math.isfinite(v) for v in values)):
            raise ValueError(f"Expected {size} finite angles in {name}")
        flat.extend(values)
    return tuple(flat)


def load_reference(path, suffix):
    obj = json.loads(path.read_text(encoding="utf-8"))
    if (not re.fullmatch(r"[0-9]+_[0-9]+", suffix) or not isinstance(obj, dict)
            or obj.get("robot_suffix") != suffix or obj.get("joint_coordinate_space") != "sdk_api"
            or not re.fullmatch(r"[0-9a-f]{64}", str(obj.get("robot_model_sha256", "")))):
        raise ValueError("Pose reference must match the ROS domain, robot, SDK coordinate space and model hash")
    return obj["robot_model_sha256"], positions(obj.get("joints_pos"))


def measured_state(obj, model_hash, wall):
    """Missing, masked, or faulted feedback must never permit a reset."""
    p, m = obj["protection"], obj["motor_enable_state"]
    stamp = obj["timestamp"]
    expected, ready = p["heartbeat_expected_mask"], p["heartbeat_ready_mask"]
    if (obj["robot_model_sha256"] != model_hash or obj["joint_coordinate_space"] != "sdk_api"
            or type(stamp) not in (float, int) or not -.03 <= wall - stamp <= FRESH_SEC
            or type(obj["state"]) is not int or obj["state"] not in (0, 1, 2)
            or obj["self_collide"] != 0 or obj["sync_approaching"] is not False
            or p["protected"] is not False or p["state"] != "NORMAL" or p["heartbeat_lost_mask"] != 0
            or type(expected) is not int or expected <= 0 or type(ready) is not int or ready & expected != expected
            or m["enabled"] is not True or m["requested_enabled"] is not True or m["pending"] is not False or m["error"] != ""):
        raise ValueError("Factory status is stale, moving to sync, unready, or protected")
    return stamp, obj["state"], positions(obj["joints_pos"])


class PoseWatch:
    """Keep only consecutive, fresh measured samples covering a stationary half-second."""
    def __init__(self, model_hash, goal):
        self.model_hash, self.goal = model_hash, goal
        self.samples = deque(maxlen=128)
        self.error = ""

    def feed(self, data, now, wall):
        try:
            stamp, mode, angles = measured_state(json.loads(data), self.model_hash, wall)
            if self.samples:
                last, previous_stamp, _, _ = self.samples[-1]
                if stamp <= previous_stamp or stamp - previous_stamp > FRESH_SEC or now - last > FRESH_SEC:
                    raise ValueError("Non-contiguous factory feedback")
            self.samples.append((now, stamp, mode, angles))
            while len(self.samples) > 1 and now - self.samples[1][0] >= SETTLE_SEC:
                self.samples.popleft()
            self.error = ""
        except (KeyError, TypeError, ValueError, AttributeError, OverflowError) as exc:
            self.samples.clear()
            self.error = str(exc)

    def settled(self, now, *, at_goal=False):
        if (not self.samples or now - self.samples[-1][0] > FRESH_SEC
                or self.samples[-1][0] - self.samples[0][0] < SETTLE_SEC):
            return False
        samples = tuple(self.samples)
        if any(max(axis) - min(axis) > .25 for axis in zip(*(s[3] for s in samples))):
            return False
        return not at_goal or all(mode == 0 and all(abs(a-b) <= 2.0 for a, b in zip(angles, self.goal))
                                  for _, _, mode, angles in samples)


class FactoryPoseReset:
    def __init__(self, node, suffix, reference, motion_lock, released, cancel):
        from nav_msgs.msg import Odometry
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        self.watch = PoseWatch(*load_reference(reference, suffix))
        if not motion_lock:
            raise ValueError("Factory pose reset requires the recorder motion lock")
        self.node, self.motion_lock, self.released, self.cancel = node, motion_lock, released, cancel
        self.topic, self.state_topic = f"/control_reset_{suffix}", f"/robot_state_topic_{suffix}"
        self.owner = f"node_arm_vr_control_service_{suffix}"
        self.input_topic = f"/control_v3_snapshot_{suffix}"
        self.odom_topic = f"/topic_gv_wheel_odom_{suffix}"
        self.condition = threading.Condition()
        self.monitoring = False
        self.after_send = False
        self.lost = False
        self.handle = None
        self.base_still_since = self.base_rx = self.base_stamp = None
        self.publisher = node.create_publisher(String, self.topic, 1)
        self.message = String(data="{}")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(String, self.state_topic, self._receive, qos)
        node.create_subscription(Odometry, self.odom_topic, self._odometry, qos)

    def _odometry(self, msg):
        with self.condition:
            if not self.monitoring:
                return
            now, wall = time.monotonic(), time.time()
            s, twist = msg.header.stamp, msg.twist.twist
            stamp = s.sec + s.nanosec / 1e9
            if (not -.03 <= wall - stamp <= FRESH_SEC
                    or (self.base_stamp is not None and not 0 < stamp - self.base_stamp <= FRESH_SEC)
                    or (self.base_rx is not None and now - self.base_rx > FRESH_SEC)
                    or not math.hypot(twist.linear.x, twist.linear.y) <= .01
                    or not abs(twist.angular.z) <= .02):
                self.base_still_since = None
                self.lost |= self.after_send
            elif self.base_still_since is None:
                self.base_still_since = now
            self.base_rx, self.base_stamp = now, stamp
            self.condition.notify()

    def _settled(self, now, *, at_goal=False):
        return (self.base_still_since is not None and self.base_rx is not None
                and now - self.base_rx <= FRESH_SEC and self.base_rx - self.base_still_since >= SETTLE_SEC
                and self.watch.settled(now, at_goal=at_goal))

    def _receive(self, msg):
        with self.condition:
            if self.monitoring:
                self.watch.feed(msg.data, time.monotonic(), time.time())
                if self.after_send and self.watch.error:
                    self.lost = True
                self.condition.notify()

    def _owners_match(self):
        def endpoint(items, name, kind):
            return len(items) == 1 and (items[0].node_namespace, items[0].node_name, items[0].topic_type) == ("/", name, kind)
        return (endpoint(self.node.get_subscriptions_info_by_topic(self.topic), self.owner, "std_msgs/msg/String")
                and self.publisher.get_subscription_count() == 1
                and endpoint(self.node.get_publishers_info_by_topic(self.state_topic), self.owner, "std_msgs/msg/String")
                and endpoint(self.node.get_publishers_info_by_topic(self.odom_topic), "base_drive_controller", "nav_msgs/msg/Odometry")
                and endpoint(self.node.get_publishers_info_by_topic(self.input_topic), "rdp_ros_bridge", "std_msgs/msg/ByteMultiArray"))

    def __call__(self):
        if self.handle is not None:
            raise RuntimeError("Previous reset unresolved; inspect before restarting")
        handle = open(self.motion_lock, "a+")
        dispatched = verified = False
        try:
            try:
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                return {"not_sent": True, "message": "Recorder or another motion owner is active"}
            self.handle = handle
            with self.condition:
                self.watch.samples.clear()
                self.watch.error = ""
                self.base_still_since = self.base_rx = self.base_stamp = None
                self.monitoring, self.after_send, self.lost = True, False, False
                deadline = time.monotonic() + 1.5
                while not self._settled(time.monotonic()):
                    if (self.cancel.is_set() or not self.released() or self.watch.error
                            or time.monotonic() >= deadline):
                        return {"not_sent": True, "message": self.watch.error or "Need live neutral input and stationary feedback"}
                    self.condition.wait(.04)
                if not self._owners_match() or self.cancel.is_set() or not self.released():
                    return {"not_sent": True, "message": "Factory ownership or headset readiness not verified"}
                if self._settled(time.monotonic(), at_goal=True):
                    return {"success": True}  # Confirmed already in the reviewed ASYNC posture.
                if not self._settled(time.monotonic()):
                    return {"not_sent": True, "message": "Factory status became stale"}
                self.watch.samples.clear()
                self.base_still_since = None
                dispatched = self.after_send = True
                self.publisher.publish(self.message)
                deadline = time.monotonic() + 30
                sent = time.monotonic()
                while not self._settled(time.monotonic(), at_goal=True):
                    now = time.monotonic()
                    if (self.lost or self.cancel.is_set() or now >= deadline
                            or now - self.base_rx > FRESH_SEC
                            or now - (self.watch.samples[-1][0] if self.watch.samples else sent) > FRESH_SEC):
                        raise RuntimeError("Pose request sent; completion unverified. Motion lock retained; do not retry.")
                    self.condition.wait(.04)
                if not self._owners_match() or self.lost or self.cancel.is_set():
                    raise RuntimeError("Factory ownership or feedback lost after pose request")
                verified = True
                return {"success": True}
        finally:
            with self.condition:
                self.monitoring = False
            if not dispatched or verified:
                handle.close()
                self.handle = None
