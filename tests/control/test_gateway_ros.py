"""Opt-in ROS loopback only. Synthetic robot 999; never launch a motor writer."""

import json
import os
import tempfile
import time
import unittest
from unittest.mock import patch


@unittest.skipUnless(
    os.environ.get("ROS_DOMAIN_ID") == "211"
    and os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST",
    "requires isolated localhost ROS domain 211",
)
class GatewayRosTest(unittest.TestCase):
    def test_v4_wire_contract_takeover_and_new_epoch_handback(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String
        from dagger.gateway.authority import BODY, GRIP
        from dagger.gateway.client import Publisher
        from dagger.gateway.ros_node import GatewayNode, PREFIX, V4
        from dagger.gateway.transport import LocalConnection

        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.dict(
                os.environ,
                XDG_RUNTIME_DIR=tmp,
                ROBOT_ID="999",
                ROBOT_TYPE="autolife_s2",
                DAGGER_GATEWAY_PORT="0",
                DAGGER_GATEWAY_BIND="127.0.0.1",
                DAGGER_GATEWAY_TOKEN_FILE=tmp + "/secret",
            ),
        ):
            rclpy.init()
            gw = GatewayNode()
            fake = rclpy.create_node("test_collector_synthetic_v4")
            exe = SingleThreadedExecutor()
            exe.add_node(gw)
            exe.add_node(fake)
            try:
                state_topic = "/topic_arm_whole_body_and_gripper_current_joints_status_211_999"
                pubs = {
                    t: fake.create_publisher(String, t, 10)
                    for t in (state_topic, V4 + "status", V4 + "vr_input", PREFIX + "expert/eef_target")
                }
                seen = {
                    t: []
                    for t in (
                        "authority_heartbeat",
                        "selected/joint_target",
                        "selected/eef_target",
                        "collector/arm_action",
                    )
                }

                def watch(bucket):
                    return lambda msg: bucket.append(msg.data)

                for name, bucket in seen.items():
                    fake.create_subscription(String, PREFIX + name, watch(bucket), 10)
                raw = {
                    k.replace("_target_joints_position", "_state" if k in GRIP else "_joint_state"): {
                        "position": [90.0] if k in GRIP else [0.0] * n
                    }
                    for k, n in (BODY | GRIP).items()
                }

                def send(topic, obj):
                    pubs[topic].publish(String(data=json.dumps(obj)))

                button = {
                    "leftController": {"gripActive": False, "yButton": 0},
                    "rightController": {"gripActive": False, "bButton": 0},
                }

                for controller in button.values():
                    controller.update(position=dict(x=0, y=0, z=0), quaternion=dict(x=0, y=0, z=0, w=1))

                def until(predicate):
                    limit = time.monotonic() + 2
                    while not predicate() and time.monotonic() < limit:
                        send(state_topic, raw)
                        send(
                            V4 + "status",
                            dict(
                                hardware_ready=True,
                                hardware_enabled=True,
                                emergency_stop_latched=False,
                                state="ARMED",
                            ),
                        )
                        send(V4 + "vr_input", button)
                        for _ in range(14):
                            exe.spin_once(timeout_sec=0.001)
                    self.assertTrue(predicate())

                until(lambda: gw.a.armed and gw.a.feedback and bool(seen["authority_heartbeat"]))
                self.assertEqual(seen["authority_heartbeat"][-1], "hg_dagger_alive")
                p = Publisher.connect(
                    *gw.endpoints.address, robot="211_999", source="local", token_path=tmp + "/secret"
                )
                ctrl = LocalConnection.connect("211_999")
                try:
                    ctrl.call(op="begin")
                    plan = p.plan()
                    p.submit(plan, 1, {k: [0.0] * n for k, n in BODY.items()}, {k: [90.0] for k in GRIP})
                    until(lambda: bool(seen["selected/joint_target"]))
                    button["rightController"]["gripActive"] = True
                    until(lambda: gw.a.mode == "HUMAN")
                    with self.assertRaises(ValueError):
                        p.plan()
                    old = {"collector_session_id": gw.a.instance, "authority_epoch": plan["epoch"]}
                    send(PREFIX + "expert/eef_target", old)
                    new = {**old, "authority_epoch": gw.a.epoch}
                    send(PREFIX + "expert/eef_target", new)
                    until(
                        lambda: bool(seen["selected/eef_target"])
                        and any(
                            json.loads(row)["dagger"]["control_source"] == 1
                            for row in seen["collector/arm_action"]
                        )
                    )
                    self.assertEqual(list(map(json.loads, seen["selected/eef_target"])), [new])
                    button["rightController"]["gripActive"] = False
                    until(lambda: gw.a.mode == "HOLD")
                    button["rightController"]["bButton"] = 1
                    until(lambda: "B" in gw.buttons)
                    button["rightController"]["bButton"] = 0
                    until(lambda: gw.a.gesture == "success")
                    self.assertEqual(ctrl.call(op="freeze")["gesture"], "success")
                    ctrl.call(op="end")
                    self.assertNotEqual(p.plan()["epoch"], plan["epoch"])
                finally:
                    ctrl.close()
                    p.close()
            finally:
                gw.close()
                exe.shutdown()
                fake.destroy_node()
                gw.destroy_node()
                rclpy.try_shutdown()
