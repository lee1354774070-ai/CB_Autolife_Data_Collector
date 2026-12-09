"""One invocation records one continuous episode; owns no motor or inference process."""

import argparse
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import threading
import time
import uuid

from collector_control import SessionPaths, camera_quality_text, read_recorder_pid, send_fifo_command, wait_for_status
from recording_paths import data_root, guard_recording_paths
from .gateway.transport import LocalConnection
from .robot_profile import recorder_cpus, resolve_robot

ROOT = Path(__file__).resolve().parents[1]


class SessionLease:
    """Keep the local lease alive even during camera warmup or slow durable saves."""

    def __init__(self, conn):
        self.conn, self.lock = conn, threading.Lock()
        self.stop = threading.Event()
        self.error = self.gesture = None
        self.trial = conn.call(op="begin")["trial"]
        self.worker = threading.Thread(target=self._watch, daemon=True)
        self.worker.start()

    def call(self, op):
        with self.lock:
            if self.error:
                raise RuntimeError("gateway lease lost; no handback") from self.error
            return self.conn.call(op=op)

    def _watch(self):
        while not self.stop.wait(0.12):
            try:
                self.gesture = self.call("poll")["gesture"]
            except (EOFError, OSError, RuntimeError, ValueError) as exc:
                self.error = exc
                break

    def close(self):
        self.stop.set()
        self.conn.close()
        self.worker.join(3)


def ready(path, started):
    try:
        result = json.loads(path.read_text())
        return (
            result.get("event") == "ready"
            and result.get("success")
            and result.get("wall_time", 0) >= started
        )
    except (FileNotFoundError, ValueError):
        return False


def recording_base(args, env):
    if (
        not args.task_name
        or Path(args.task_name).name != args.task_name
        or args.task_name in (".", "..")
        or args.task_name.startswith("-")
    ):
        raise ValueError("task_name must be one directory name")
    if env.get("ACTION_MODE", "joint") != "joint" or env.get("FALLBACK_ACTION_TO_STATE", "0") != "0":
        raise ValueError("DAgger records actual joint outputs; state fallback is forbidden")
    base = data_root(env) / args.task_name
    guard_recording_paths(base, base / "dataset", base / "logs")
    return base


def record(args, env, robot, conn, base):
    paths = SessionPaths(base)
    env.update(
        COLLECTOR_MODE="keyboard",
        VR_CONTROL="0",
        SUBTASKS_JSON="[]",
        ACTION_MODE="joint",
        _COLLECTOR_DAGGER_RECORDING="1",
        ROBOT_ID=robot.robot_id,
        ROS_DOMAIN_ID=robot.domain,
        ROBOT_TYPE="autolife_s3" if robot.model == "s3_v3_1" else "autolife_s2",
    )
    env.setdefault("TASK_TEXT", args.task_text or args.task_name)
    if not env.get("HG_DAGGER_RECORDER_CPUS"):
        env["HG_DAGGER_RECORDER_CPUS"] = recorder_cpus(os.sched_getaffinity(0), robot.model)
    env.setdefault("START_HAND_PRODUCER", "0")
    cancel = threading.Event()
    for signum in (signal.SIGTERM, signal.SIGINT):
        signal.signal(signum, lambda *_: cancel.set())
    lease = SessionLease(conn)
    child = None
    try:
        started = time.time()
        child = subprocess.Popen(
            ["bash", str(ROOT / "start_lerobot_official_collect.sh"), args.task_name],
            env=env,
            stdin=subprocess.DEVNULL,
            start_new_session=True,
        )

        def check():
            if cancel.is_set() or lease.error or child.poll() is not None:
                raise RuntimeError("recorder or gateway disconnected; holding, no automatic handback")

        until = time.monotonic() + 90
        while not ready(paths.status_file, started):
            check()
            if time.monotonic() > until:
                raise TimeoutError("recorder initialization timed out")
            time.sleep(0.05)
        pid = read_recorder_pid(paths.pidfile)

        def command(name, outcome=None):
            rid = uuid.uuid4().hex
            send_fifo_command(paths.control_fifo, name, rid, outcome=outcome)
            ack = wait_for_status(paths.status_file, rid, pid, 300, cancel=cancel)
            if (
                not ack.get("success")
                or ack.get("publication_uncertain")
                or ack.get("event") not in ({name, "save_queued"} if name == "save" else {name})
            ):
                raise RuntimeError(f"{name} not confirmed: {ack.get('message')}; not retried")
            return ack

        command("start")
        print(
            "Recording. Grip takes over; release holds. B=success, short Y=discard, long Y=failure. "
            "Terminal: S or Q=save, B=success, K=failure, D=discard (then Enter).",
            flush=True,
        )
        outcome = None
        interactive = sys.stdin.isatty()
        while not outcome:
            check()
            try:
                event = json.loads((base / ".official_episode_event.json").read_text())
            except (FileNotFoundError, ValueError):
                event = {}
            if event.get("wall_time", 0) >= started:
                if event.get("event") == "episode_truncated":
                    lease.call("freeze")
                    receipt = command("save")  # Never attach success to an interrupted trial.
                    command("seal")
                    if "camera_quality" in receipt:
                        print(camera_quality_text(receipt["camera_quality"]), flush=True)
                    raise RuntimeError("camera gap: prefix saved; holding, no automatic handback")
                if event.get("event") == "episode_invalidated":
                    raise RuntimeError(f"episode invalid: {event.get('reason')}; no handback")
            outcome = lease.gesture
            if interactive and not outcome and select.select([sys.stdin], [], [], 0.08)[0]:
                line = sys.stdin.readline()
                if not line:
                    raise RuntimeError("operator terminal disconnected")
                outcome = {"s": "save", "q": "save", "b": "success", "k": "failure", "d": "discard"}.get(
                    line.strip().lower()
                )
            elif not interactive:
                time.sleep(0.05)
        snapshot = lease.call("freeze")
        metadata = (
            dict(
                trial_id=lease.trial, task_success=outcome == "success", human_takeover=snapshot["taken"]
            )
            if outcome in ("success", "failure")
            else None
        )
        receipt = command("discard" if outcome == "discard" else "save", metadata)
        command("seal")  # 'save_queued' alone is not a committed episode.
        if "camera_quality" in receipt:
            print(camera_quality_text(receipt["camera_quality"]), flush=True)
        if receipt.get("camera_quality", {}).get("truncated"):
            raise RuntimeError("camera gap: prefix saved; holding, no automatic handback")
        # Release the recorder before returning authority; interruption/unknown ACK stays HOLD.
        send_fifo_command(paths.control_fifo, "quit")
        if child.wait(timeout=330):
            raise RuntimeError("recorder shutdown was not clean; no handback")
        check_cancel = cancel.is_set() or lease.error
        if check_cancel:
            raise RuntimeError("interrupted before handback")
        lease.call("end")
        print(f"Episode {receipt.get('episode_index')} {outcome}; session closed.", flush=True)
    finally:
        lease.close()  # EOF without 'end' latches HOLD immediately.
        if child is not None and child.poll() is None:
            child.send_signal(signal.SIGTERM)
            child.wait()  # Do not kill a writer whose commit outcome is unknown.


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("task_name")
    p.add_argument("task_text", nargs="?")
    p.add_argument(
        "--check", action="store_true", help="check the resident gateway without opening a session"
    )
    args = p.parse_args(argv)
    try:
        robot = resolve_robot(os.environ)
        env = dict(os.environ)
        base = None if args.check else recording_base(args, env)
        try:
            conn = LocalConnection.connect(robot.suffix)
        except (FileNotFoundError, ConnectionRefusedError) as exc:
            raise RuntimeError("resident gateway is not running for this robot and domain") from exc
        try:
            if args.check:
                print(json.dumps(conn.call(op="check")))
            else:
                record(args, env, robot, conn, base)
        finally:
            conn.close()
    except (OSError, ValueError, RuntimeError, EOFError, subprocess.SubprocessError) as exc:
        p.exit(1, f"DAgger stopped: {exc}\n")


if __name__ == "__main__":
    main()
