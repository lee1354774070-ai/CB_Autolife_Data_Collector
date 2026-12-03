"""Single owner of selected targets. All times, fences and identities are robot-issued.

Only the local ROS adapter may supply feedback, Grip edges and controller output.
Network workers can replace one pending target, never publish to a motor. The
last authority check and handoff to the controller share the Grip callback lock.
"""

from __future__ import annotations

import math
import re
import secrets
import threading
import time
import uuid


BODY = {
    "left_arm_target_joints_position": 7,
    "right_arm_target_joints_position": 7,
    "neck_target_joints_position": 3,
    "leg_waist_target_joints_position": 4,
}
GRIP = {side + "_gripper_target_joints_position": 1 for side in ("left", "right")}
ARM = set(list(BODY)[:2])
WINDOW = 0.35
LEASE = 2.0
VR_TIMEOUT = 0.35


def groups(value, sizes, *, required=()):
    if not isinstance(value, dict) or not set(required) <= value.keys() <= sizes.keys():
        raise ValueError("wrong or missing named joint groups")
    for key, values in value.items():
        if (
            not isinstance(values, list)
            or len(values) != sizes[key]
            or not all(type(v) in (float, int) and math.isfinite(v) and abs(v) <= 720 for v in values)
        ):
            raise ValueError(f"expected {sizes[key]} finite joint positions in degrees: {key}")
    return {key: list(values) for key, values in value.items()}


class Authority:
    def __init__(self, robot, *, clock=time.monotonic, wall=time.time_ns, changed=lambda state: None):
        self.robot, self.now, self.wall, self.changed = robot, clock, wall, changed
        self.lock = threading.RLock()
        self.instance = uuid.uuid4().hex
        self.epoch, self.since, self.mode = self.wall(), self.wall(), "HOLD"
        self.owner = self.source = self.previous = self.session = self.trial = None
        self.taken = self.frozen = self.blocked = self.pressed = self.release_required = False
        self.tracked = False
        self.segment = 0
        self.owner_at = self.vr_at = self.session_at = self.external_at = -math.inf
        self.feedback_at = self.status_at = -math.inf
        self.armed = self.held = False
        self.feedback = {}
        self.output = {}
        self.pending = self.ticket = self.gesture = None
        self.last_seq = -1
        self.first = True

    def state(self):
        # Called by the local adapter, never trusts publisher-supplied epoch or labels.
        physical = "HOLD" if self.mode == "EXTERNAL" and self.first else self.mode
        return dict(
            robot=self.robot,
            session_id=self.instance,
            authority_epoch=self.epoch,
            mode={"HOLD": "FAILURE_HOLD", "EXTERNAL": "POLICY_ACTIVE", "HUMAN": "EXPERT_ACTIVE"}[
                physical
            ],
            owner=self.mode,
            publisher_name=self.source,
            trial_id=self.trial,
            is_intervention=int(self.taken),
            intervention_id=self.segment,
            authority_timestamp_ns=self.since,
            blocked=self.blocked,
            closing=self.frozen,
        )

    def _switch(self, mode):
        self.epoch += 1
        self.mode, self.since = mode, self.wall()
        self.pending = self.ticket = None
        self.first = True
        self.external_at = self.now()
        self.changed(self.state())

    def tick(self):
        """Run also on admission/drain; expiry does not depend on a network timer."""
        now = self.now()
        if self.session and now - self.session_at > LEASE:
            self.close_session(self.session, clean=False)
        if self.owner and now - self.owner_at > LEASE:
            self.disconnect(self.owner)
        if self.mode == "HUMAN" and now - self.vr_at > VR_TIMEOUT:
            self.release_required = True
            self.pressed = False
            self._switch("HOLD")
        if self.mode == "EXTERNAL" and not self.first and now - self.external_at > WINDOW:
            self._switch("HOLD")
        if not self.armed or now - self.status_at > 0.5 or now - self.feedback_at > 0.35:
            self.output.clear()
            if self.mode != "HOLD":
                self.release_required |= self.pressed
                self._switch("HOLD")

    def claim(self, peer, name):
        self.tick()
        if not isinstance(name, str) or not re.fullmatch(r"[\w.-]{1,64}", name, re.ASCII):
            raise ValueError("invalid source name")
        if (
            self.owner is not None
            or self.blocked
            or self.taken
            or self.frozen
            or self.session
            and self.previous is not None
        ):
            raise ValueError("external ownership unavailable")
        self.owner, self.source, self.owner_at, self.last_seq = peer, name, self.now(), -1
        if self.session:
            self.previous = peer

    def disconnect(self, peer):
        if self.owner == peer:
            self.owner = self.source = None
            self.ticket = self.pending = None
            if self.mode == "EXTERNAL":
                self._switch("HOLD")

    def external(self, peer, op, msg):
        self.tick()
        if op == "claim":
            self.claim(peer, msg.get("source"))
        if peer != self.owner:
            raise ValueError("not the owning connection")
        self.owner_at = self.now()
        if op in ("claim", "status"):
            return self.state()
        if (
            self.blocked
            or self.taken
            or self.frozen
            or not self.armed
            or self.now() - self.status_at > 0.5
            or self.now() - self.feedback_at > 0.35
        ):
            raise ValueError("external commands inhibited")
        if op == "ticket":
            if self.mode != "EXTERNAL":
                self._switch("EXTERNAL")
            self.ticket = (secrets.token_hex(12), self.now() + WINDOW)
            return dict(epoch=self.epoch, ticket=self.ticket[0], units="degrees", measured=self.feedback)
        if op != "command":
            raise ValueError("unknown publisher operation")
        seq = msg.get("seq")
        if (
            self.mode != "EXTERNAL"
            or not self.ticket
            or self.now() >= self.ticket[1]
            or self.ticket[0] != msg.get("ticket")
            or msg.get("epoch") != self.epoch
            or type(seq) is not int
            or not self.last_seq < seq < 2**63
            or msg.get("units") != "degrees"
        ):
            raise ValueError("expired, out-of-order or revoked command")
        body = groups(msg.get("body"), BODY, required=ARM)
        grip = groups(msg.get("grippers"), GRIP, required=GRIP)
        if any(not 10 <= v[0] <= 360 for v in grip.values()):
            raise ValueError("gripper target outside controller range [10,360] degrees")
        if self.first:
            for k, values in (body | grip).items():
                if k not in self.feedback or any(
                    abs(a - b) > (20 if k in GRIP else 5)
                    for a, b in zip(values, self.feedback[k], strict=True)
                ):
                    raise ValueError("first target must rebase on current measured pose")
        deadline = self.ticket[1]
        self.ticket = None
        self.last_seq, self.external_at = seq, self.now()
        self.pending = (self.epoch, deadline, body, grip)
        return dict(queued=seq, epoch=self.epoch)  # Not an actuator receipt.

    def drain(self, forward):
        self.tick()
        cmd, self.pending = self.pending, None
        if cmd and self.mode == "EXTERNAL" and self.epoch == cmd[0] and self.now() < cmd[1]:
            if self.first:
                self.first = False
                self.changed(self.state())
            forward(cmd[0], cmd[2], cmd[3])

    def begin(self, connection):
        self.tick()
        if self.session or self.blocked:
            raise ValueError("another session is active or abnormal exit needs local acknowledgement")
        self.session, self.previous, self.trial = connection, self.owner, uuid.uuid4().hex
        self.session_at = self.now()
        self.taken = self.frozen = False
        self.segment, self.gesture = 0, None
        if self.pressed and self.now() - self.vr_at <= VR_TIMEOUT:
            self.grip(True, tracked=self.tracked)
        return self.trial

    def grip(self, pressed, *, tracked=True):
        self.tick()
        self.pressed, self.tracked, self.vr_at = pressed, tracked, self.now()
        if not pressed:
            self.release_required = False
        if not self.session or self.frozen:
            return
        if pressed and not tracked:
            # A physical Grip always removes the external owner from the data
            # path. Without pose tracking it cannot authorize human motion.
            if not self.taken:
                self.segment += 1
            self.taken = self.release_required = True
            if self.mode != "HOLD":
                self._switch("HOLD")
            return
        if pressed and self.mode != "HUMAN" and not self.release_required:
            ready = (
                self.armed
                and self.now() - self.status_at <= 0.5
                and self.now() - self.feedback_at <= 0.35
            )
            self.taken = True
            self.release_required = not ready
            self.segment += 1
            self._switch("HUMAN" if ready else "HOLD")
        elif not pressed and self.mode == "HUMAN":
            self._switch("HOLD")  # Clutch release never hands back to a producer.

    def control(self, peer, op):
        self.tick()
        if op == "begin":
            return {"trial": self.begin(peer)}
        if self.session != peer:
            raise ValueError("not the recording session")
        self.session_at = self.now()
        if op == "freeze":
            self.frozen = True
            self._switch("HOLD")
        if op not in ("poll", "freeze", "end"):
            raise ValueError("unknown recording operation")
        result = dict(trial=self.trial, taken=self.taken, gesture=self.gesture)
        if op == "end":
            if not self.frozen:
                raise ValueError("freeze before handback")
            self.close_session(peer, clean=True)
        return result

    def close_session(self, peer, *, clean):
        if self.session != peer:
            return
        same = (
            self.owner is not None
            and self.owner == self.previous
            and self.now() - self.owner_at <= LEASE
        )
        self.session = self.trial = self.previous = self.gesture = None
        self.blocked, self.taken, self.frozen = not clean, False, False
        # The live old connection may plan again. Never emit a retained command.
        self._switch(
            "EXTERNAL"
            if clean
            and same
            and self.armed
            and self.now() - self.feedback_at <= 0.35
            and self.now() - self.status_at <= 0.5
            else "HOLD"
        )

    def recover(self):
        if self.session or not self.blocked or self.pressed:
            raise ValueError("recovery requires a closed session and released Grips")
        self.owner = self.source = None  # Requires an explicit new claim; recovery cannot move hardware.
        self.blocked = False
        self._switch("HOLD")

    def record_output(self, msg):
        if (
            not isinstance(msg, dict)
            or msg.get("session_id") != self.instance
            or type(msg.get("gripper")) is not bool
            or type(msg.get("origin_authority_epoch")) is not int
        ):
            return
        gripper, stamp, origin = msg["gripper"], msg.get("timestamp_ns"), msg["origin_authority_epoch"]
        if (
            type(stamp) is not int
            or not 0 <= self.wall() - stamp <= 350_000_000
            or not -1 <= origin <= self.epoch
        ):
            return
        if not isinstance(msg.get("command"), dict):
            return
        sizes = GRIP if gripper else BODY
        values = {k: v for k, v in msg.get("command", {}).items() if k in sizes}
        values = groups(values, sizes)
        for k, v in values.items():
            if stamp > self.output.get(k, (0,))[0]:
                self.output[k] = (stamp, origin, v)

    def samples(self):
        """An idle/gap row has explicit missing-action masks, never a fabricated expert target."""
        if not self.trial:
            return ()
        now = self.wall()
        label = dict(
            timestamp_ns=now,
            authority_timestamp_ns=self.since,
            authority_epoch=self.epoch,
            control_source={"POLICY_ACTIVE": 0, "EXPERT_ACTIVE": 1, "FAILURE_HOLD": 2}[
                self.state()["mode"]
            ],
            is_intervention=int(self.taken),
            intervention_id=self.segment,
            trial_id=self.trial,
        )
        packets = []
        fresh = (
            self.armed and self.now() - self.status_at <= 0.5 and self.now() - self.feedback_at <= 0.35
        )
        for gripper, sizes in ((False, BODY), (True, GRIP)):
            rows = {k: self.output.get(k) for k in sizes}
            valid = fresh and all(
                v and (0 <= now - v[0] <= 350_000_000 or (gripper or self.held) and v[0] <= now)
                for v in rows.values()
            )
            payload = {k: row[2] if valid else [0.0] * sizes[k] for k, row in rows.items()}
            epoch = (
                next(iter(rows.values()))[1] if valid and len({v[1] for v in rows.values()}) == 1 else -1
            )
            payload.update(
                timestamp_ns=now,
                original_command_timestamp_ns=min(r[0] for r in rows.values()) if valid else now,
                authority_epoch=self.epoch,
                origin_authority_epoch=epoch,
                command_valid=bool(valid),
            )
            if not gripper:
                payload["dagger"] = label
            packets.append(payload)
        return packets
