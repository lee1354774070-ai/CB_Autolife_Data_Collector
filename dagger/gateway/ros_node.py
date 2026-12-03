"""Adapt the resident gateway to the audited V4 controller; never publish a motor topic."""

import json
import math
import os
import ssl
import time

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

from dagger.robot_profile import resolve_robot
from collector.teleoperation.feedback import feedback_packet
from .authority import Authority, BODY, GRIP, VR_TIMEOUT, groups
from .credentials import token_file
from .transport import Endpoints, runtime_path

PREFIX = "/hg_dagger/"
V4 = "/openarmx_teleop_vr_306_v4/"


class GatewayNode(Node):
    def __init__(self):
        super().__init__("collector_command_gateway")
        profile = resolve_robot(os.environ)
        reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        # A single ROS consumer and DDS depth=1 keep a slow device from building
        # a trajectory backlog. The network workers never run in this executor.
        self.pub = {
            name: self.create_publisher(String, PREFIX + name, reliable)
            for name in (
                "control_state",
                "authority_heartbeat",
                "web_teleop_status",
                "selected/joint_target",
                "selected/gripper_target",
                "selected/eef_target",
                "selected/release_hold",
                "collector/arm_action",
                "collector/gripper_action",
            )
        }
        self.feedback_pub = self.create_publisher(String, "/collector/feedback", 5)
        self.a = Authority(profile.suffix, changed=self.changed)
        self.buttons = {}
        self.last_heartbeat = 0.0
        self.sub(profile.joint_topic, self.measured)
        self.sub(V4 + "status", self.controller)
        self.sub(V4 + "vr_input", self.vr)
        self.sub("/collector_dagger/controller_output", self.a.record_output)
        for name in ("eef_target", "gripper_target", "release_hold"):
            self.sub(PREFIX + "expert/" + name, lambda pkt, n=name: self.expert(n, pkt))
        self.create_timer(0.01, self.cycle)
        self.create_timer(1 / 60, self.proxy)
        path = runtime_path(profile.suffix)
        token = token_file(
            os.environ.get("DAGGER_GATEWAY_TOKEN_FILE", "~/.config/autolife_collector/publisher.token"),
            create=True,
        )
        tls = None
        cert, key = os.environ.get("DAGGER_GATEWAY_CERT"), os.environ.get("DAGGER_GATEWAY_KEY")
        if bool(cert) != bool(key):
            raise ValueError("configure both gateway TLS certificate and private key")
        if cert:
            tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            tls.load_cert_chain(cert, key)
        self.endpoints = Endpoints(
            self.a,
            path,
            (
                os.environ.get("DAGGER_GATEWAY_BIND", "127.0.0.1"),
                int(os.environ.get("DAGGER_GATEWAY_PORT", "8756")),
            ),
            token,
            tls,
        )
        self.get_logger().info(
            f"Command gateway {profile.suffix}: {self.endpoints.address}; local session {path}"
        )

    def sub(self, topic, handler):
        def receive(msg, info):
            stamp = info.get("source_timestamp", 0) if isinstance(info, dict) else info.source_timestamp
            if not 0 <= time.time_ns() - stamp <= 350_000_000:
                return
            try:
                packet = json.loads(msg.data)
                if isinstance(packet, dict):
                    with self.a.lock:
                        handler(packet)
            except (KeyError, ValueError, TypeError, OverflowError):
                return  # Invalid input does not refresh any watchdog.

        self.create_subscription(String, topic, receive, qos_profile_sensor_data)

    def send(self, key, packet):
        self.pub[key].publish(String(data=json.dumps(packet, separators=(",", ":"), allow_nan=False)))

    def changed(self, state):
        if not self.context.ok():
            return
        self.send("control_state", state)
        if state["mode"] == "EXPERT_ACTIVE":
            self.feedback_pub.publish(String(data=json.dumps(feedback_packet("takeover"))))

    def measured(self, packet):
        raw = {
            k: packet[
                k.replace("_target_joints_position", "_joint_state")
                if k not in GRIP
                else k.replace("_target_joints_position", "_state")
            ]["position"]
            for k in BODY | GRIP
        }
        self.a.feedback = groups(raw, BODY | GRIP, required=BODY | GRIP)
        self.a.feedback_at = self.a.now()

    def controller(self, packet):
        previous = self.a.armed
        self.a.armed = (
            packet.get("hardware_ready") is True
            and packet.get("hardware_enabled") is True
            and not packet.get("emergency_stop_latched", True)
            and packet.get("state") in ("ARMED", "HOLDING")
        )
        self.a.status_at = self.a.now()
        self.a.held = packet.get("state") == "HOLDING" or packet.get("target_source") == "measured_hold"
        if previous and not self.a.armed:
            self.a.output.clear()
            self.a.tick()

    def vr(self, packet):
        left, right = packet.get("leftController"), packet.get("rightController")
        if not isinstance(left, dict) or not isinstance(right, dict):
            return
        gl, gr = left.get("gripActive"), right.get("gripActive")
        if not all(type(v) in (bool, int) and v in (0, 1) for v in (gl, gr)):
            return

        def tracked(hand):
            for name, axes in (("position", "xyz"), ("quaternion", "xyzw")):
                pose = hand.get(name)
                if not isinstance(pose, dict) or not all(
                    type(pose.get(k)) in (int, float) and math.isfinite(pose[k]) for k in axes
                ):
                    return False
            return True

        left_ok, right_ok = tracked(left), tracked(right)
        if self.a.now() - self.a.vr_at > VR_TIMEOUT:
            self.buttons.clear()  # A release after a disconnect is not an outcome.
        self.a.grip(bool(gl or gr), tracked=bool(gl and left_ok or gr and right_ok))
        if not left_ok:
            self.buttons.pop("Y", None)
        if not right_ok:
            self.buttons.pop("B", None)
        now = self.a.now()
        for key, value in (
            ("B", right.get("bButton") if right_ok else None),
            ("Y", left.get("yButton") if left_ok else None),
        ):
            if type(value) not in (bool, int) or value not in (0, 1):
                continue
            if value:
                self.buttons.setdefault(key, (self.a.trial, now))
            elif key in self.buttons:
                trial, down = self.buttons.pop(key)
                if trial and trial == self.a.trial and not self.a.frozen and self.a.gesture is None:
                    self.a.gesture = (
                        "success" if key == "B" else ("failure" if now - down >= 1 else "discard")
                    )
                    self.a.frozen = True
                    self.a._switch("HOLD")

    def expert(self, topic, packet):
        self.a.tick()
        if (
            self.a.mode != "HUMAN"
            or not self.a.pressed
            or self.a.frozen
            or packet.get("collector_session_id") != self.a.instance
            or packet.get("authority_epoch") != self.a.epoch
        ):
            return
        self.send("selected/" + topic, packet)

    def forward(self, epoch, body, grip):
        stamp = dict(collector_session_id=self.a.instance, authority_epoch=epoch)
        self.send("selected/joint_target", body | stamp)
        self.send("selected/gripper_target", grip | stamp)

    def cycle(self):
        with self.a.lock:
            self.a.drain(self.forward)
            now = self.a.now()
            if now - self.last_heartbeat >= 0.09:
                state = self.a.state()
                self.send("control_state", state)
                self.send(
                    "web_teleop_status",
                    {
                        "hg_dagger": state,
                        "hardware_enabled": self.a.armed,
                        "dry_run": os.environ.get("DAGGER_PUBLISH") != "1",
                    },
                )
                self.pub["authority_heartbeat"].publish(String(data="hg_dagger_alive"))
                self.last_heartbeat = now

    def proxy(self):
        with self.a.lock:
            self.a.tick()
            for topic, packet in zip(
                ("collector/arm_action", "collector/gripper_action"), self.a.samples()
            ):
                self.send(topic, packet)

    def close(self):
        try:
            with self.a.lock:
                self.a.blocked = self.a.frozen = True
                if self.context.ok():
                    self.a._switch("HOLD")
        finally:
            self.endpoints.close()
