"""Authority, training provenance and two real loopback client connections; no motors."""

import os
from pathlib import Path
import shutil
import ssl
import subprocess
import tempfile
import time
import unittest
from unittest.mock import patch

from dagger.gateway.authority import ARM, BODY, GRIP, Authority
from dagger.gateway.client import Publisher
from dagger.gateway.transport import LocalConnection, Endpoints, runtime_path
from dagger.gateway.credentials import token_file
from dagger.labels import DaggerLabels
from collector.schema.robot_schema import build_robot_schema


def pose():
    return {k: [0.0] * size for k, size in BODY.items()} | {k: [90.0] for k in GRIP}


class GatewayTest(unittest.TestCase):
    def setUp(self):
        self.t = 0.0
        self.stamp = 1_800_000_000_000_000_000
        self.events = []
        self.a = Authority(
            "211_999",
            clock=lambda: self.t,
            wall=lambda: self.stamp + round(self.t * 1e9),
            changed=self.events.append,
        )
        self.a.armed = True
        self.a.feedback = pose()
        self.a.status_at = self.a.feedback_at = 0.0
        self.a.claim("one", "local")
        self.seq = 0

    def command(self, plan=None):
        a = self.a
        plan = plan or a.external("one", "ticket", {})
        self.seq += 1
        return a.external(
            "one",
            "command",
            dict(
                ticket=plan["ticket"],
                epoch=plan["epoch"],
                seq=self.seq,
                units="degrees",
                body={k: a.feedback[k] for k in ARM},
                grippers={k: [90.0] for k in GRIP},
            ),
        )

    def test_takeover_fences_pending_and_returns_only_to_same_live_socket(self):
        a = self.a
        self.command()
        a.begin("rec")
        a.grip(True)
        a.drain(lambda *_: self.fail("stale policy target escaped"))
        with self.assertRaises(ValueError):
            self.command()
        a.grip(False)
        self.assertEqual((a.mode, a.taken), ("HOLD", True))
        with self.assertRaises(ValueError):
            a.claim("two", "local")
        a.grip(True)
        self.assertEqual(a.segment, 2)
        a.control("rec", "freeze")
        a.control("rec", "end")
        self.assertEqual((a.state()["mode"], a.owner), ("FAILURE_HOLD", "one"))
        self.command()
        forwarded = []
        a.drain(lambda *cmd: forwarded.append(cmd))
        self.assertEqual((len(forwarded), a.state()["mode"]), (1, "POLICY_ACTIVE"))

    def test_untracked_grip_revokes_before_tracking_returns(self):
        a = self.a
        self.command()
        a.begin("rec")
        a.grip(True, tracked=False)
        self.assertEqual((a.mode, a.taken, a.pending), ("HOLD", True, None))
        a.grip(True)
        self.assertEqual(a.mode, "HOLD")
        a.grip(False)
        a.grip(True)
        self.assertEqual(a.mode, "HUMAN")

    def test_crash_latches_hold_and_cannot_resurrect_original_or_new_publisher(self):
        a = self.a
        a.begin("rec")
        plan = a.external("one", "ticket", {})
        a.disconnect("one")
        with self.assertRaises(ValueError):
            a.claim("two", "local")
        a.close_session("rec", clean=False)
        with self.assertRaises(ValueError):
            self.command(plan)
        with self.assertRaises(ValueError):
            a.claim("two", "local")
        a.recover()
        self.assertEqual(a.mode, "HOLD")
        a.claim("two", "local")
        with self.assertRaises(ValueError):
            self.command(plan)

    def test_deadlines_watchdog_tracking_loss_and_wrong_first_pose_fail_closed(self):
        a = self.a
        p = a.external("one", "ticket", {})
        with self.assertRaisesRegex(ValueError, "rebase"):
            a.external(
                "one",
                "command",
                dict(
                    p,
                    seq=1,
                    units="degrees",
                    body={k: [30.0] * 7 for k in ARM},
                    grippers={k: [90.0] for k in GRIP},
                ),
            )
        self.t = 0.36
        a.feedback_at = a.status_at = self.t
        with self.assertRaises(ValueError):
            self.command(p)
        a.begin("rec")
        a.grip(True)
        self.t += 0.36
        a.feedback_at = a.status_at = self.t
        a.tick()
        self.assertEqual(a.mode, "HOLD")
        a.grip(True)
        self.assertEqual(a.mode, "HOLD")
        a.grip(False)
        a.grip(True)
        self.assertEqual(a.mode, "HUMAN")
        self.t += 2.1
        a.tick()
        self.assertTrue(a.blocked)
        self.assertIsNone(a.pending)

    def test_masks_use_controller_receipts_and_camera_time_not_new_authority_alone(self):
        a = self.a
        a.begin("rec")
        labels = DaggerLabels(action_names=build_robot_schema().names)

        def frame():
            arm, grip = a.samples()
            labels.ingest(arm)
            labels.ingest(grip, gripper=True)
            return labels.frame(
                (a.wall() + 2_000_000) / 1e9, {"action_body": -2, "action_gripper": -2}, 0.3
            )

        self.assertEqual(frame()["dagger.action_valid_mask"], [0] * 16)
        self.command()
        a.drain(lambda *_: None)
        for gripper, sizes in ((False, BODY), (True, GRIP)):
            a.record_output(
                dict(
                    session_id=a.instance,
                    origin_authority_epoch=a.epoch,
                    gripper=gripper,
                    timestamp_ns=a.wall(),
                    command={k: pose()[k] for k in sizes},
                )
            )
        self.assertEqual(frame()["dagger.action_train_mask"], [0] * 16)
        self.t += 0.01
        a.grip(True)
        self.assertEqual(frame()["dagger.action_train_mask"], [0] * 16)
        a.record_output(
            dict(
                session_id=a.instance,
                origin_authority_epoch=a.epoch,
                gripper=False,
                timestamp_ns=a.wall(),
                command={k: pose()[k] for k in BODY},
            )
        )
        values = frame()
        self.assertEqual(values["dagger.is_intervention"], 1)
        self.assertEqual(values["dagger.action_train_mask"], [1] * 14 + [0, 0])
        self.t += 0.01
        a.grip(False)
        self.assertEqual(frame()["dagger.action_train_mask"], [0] * 16)
        self.t += 0.6
        a.tick()
        self.assertEqual(frame()["dagger.action_valid_mask"], [0] * 16)

    def test_reference_publisher_keeps_lease_but_not_motion_alive(self):
        a = Authority("211_999")
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, XDG_RUNTIME_DIR=tmp):
            secret = Path(tmp) / "secret"
            token = token_file(secret, create=True)
            path = runtime_path(a.robot)
            with self.assertRaisesRegex(ValueError, "requires TLS"):
                Endpoints(a, path, ("0.0.0.0", 0), token)
            server = Endpoints(a, path, ("127.0.0.1", 0), token)
            try:
                pub = Publisher.connect(
                    *server.address, robot=a.robot, source="spark", token_path=secret
                )
                try:
                    time.sleep(2.1)
                    status = pub.status()
                    self.assertEqual(
                        (status["mode"], status["publisher_name"]), ("FAILURE_HOLD", "spark")
                    )
                    self.assertIsNone(a.ticket)
                    self.assertIsNone(a.pending)
                finally:
                    pub.close()
            finally:
                server.close()

    @unittest.skipUnless(shutil.which("openssl"), "openssl required for a temporary TLS certificate")
    def test_tls_requires_a_trusted_robot_certificate_and_the_publisher_secret(self):
        a = Authority("211_999")
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, XDG_RUNTIME_DIR=tmp):
            cert, key, secret = (Path(tmp) / name for name in ("cert.pem", "key.pem", "token"))
            subprocess.run(
                [
                    "openssl",
                    "req",
                    "-x509",
                    "-newkey",
                    "rsa:2048",
                    "-nodes",
                    "-days",
                    "1",
                    "-subj",
                    "/CN=localhost",
                    "-addext",
                    "subjectAltName=IP:127.0.0.1",
                    "-keyout",
                    str(key),
                    "-out",
                    str(cert),
                ],
                check=True,
                capture_output=True,
                # System OpenSSL must not load the ROS/LeRobot Python environment's ABI.
                env={
                    k: v
                    for k, v in os.environ.items()
                    if k not in ("LD_LIBRARY_PATH", "OPENSSL_CONF", "OPENSSL_MODULES")
                },
            )
            ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            ctx.load_cert_chain(cert, key)
            server = Endpoints(
                a, runtime_path(a.robot), ("127.0.0.1", 0), token_file(secret, create=True), ctx
            )
            try:
                opts = dict(robot=a.robot, source="workstation", token_path=secret, tls=True)
                with self.assertRaises(ssl.SSLCertVerificationError):
                    Publisher.connect(*server.address, **opts)
                other = Path(tmp) / "other-token"
                token_file(other, create=True)
                with self.assertRaisesRegex(ValueError, "authentication refused"):
                    Publisher.connect(
                        *server.address, **{**opts, "token_path": other}, ca_file=str(cert)
                    )
                pub = Publisher.connect(*server.address, **opts, ca_file=str(cert))
                try:
                    self.assertEqual(pub.status()["publisher_name"], "workstation")
                finally:
                    pub.close()
            finally:
                server.close()

    def test_local_session_remote_auth_and_live_socket_ownership(self):
        robot = "211_999"
        with tempfile.TemporaryDirectory() as temp, patch.dict(os.environ, XDG_RUNTIME_DIR=temp):
            key = Path(temp) / "key"
            token = token_file(key, create=True)
            self.a.disconnect("one")
            server = Endpoints(self.a, runtime_path(robot), ("127.0.0.1", 0), token)
            self.addCleanup(server.close)

            def connect(source, ident=robot):
                return Publisher.connect(*server.address, robot=ident, source=source, token_path=key)

            with self.assertRaises(ValueError):
                connect("wrong", "211_123")
            owner = connect("spark")
            self.addCleanup(owner.close)
            with self.assertRaises(ValueError):
                connect("thor")
            with self.assertRaises(ValueError):
                owner.call(op="begin")
            lease = LocalConnection.connect(robot)
            try:
                lease.call(op="begin")
                plan = owner.plan()
                with self.a.lock:
                    self.a.grip(True)
                with self.assertRaises(ValueError):
                    owner.submit(plan, 1, {k: [0.0] * 7 for k in ARM}, {k: [90.0] for k in GRIP})
                lease.call(op="freeze")
                lease.call(op="end")
                self.assertEqual(owner.status()["mode"], "FAILURE_HOLD")
                self.assertNotEqual(owner.plan()["epoch"], plan["epoch"])
                lease.call(op="begin")
            finally:
                lease.close()
            limit = time.monotonic() + 1
            while not owner.status()["blocked"] and time.monotonic() < limit:
                time.sleep(0.01)
            self.assertTrue(owner.status()["blocked"])
            self.doCleanups()
