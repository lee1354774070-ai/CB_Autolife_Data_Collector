"""Commission one resident V4 gateway on the robot. It outlives recording sessions."""

import argparse
import fcntl
import os
from pathlib import Path
import signal
import socket
import stat
import subprocess

from .dependencies import conflicting_processes, validate
from .gateway.transport import LocalConnection, runtime_path
from .robot_profile import resolve_robot
from .runtime_copy import prepare_copy

ROOT = Path(__file__).resolve().parents[1]


def preflight(robot):
    """Hardware-side discovery only, never stop an unrelated controller."""
    import time
    from collections import Counter
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from std_srvs.srv import SetBool
    from .dependencies import command_publishers, command_conflicts

    rclpy.init()
    node = rclpy.create_node("collector_gateway_preflight")
    try:
        topics = command_publishers(robot.suffix)
        counts = Counter()

        def on_command(topic):
            def receive(_message):
                counts[topic] += 1

            return receive

        for topic in topics:
            node.create_subscription(String, topic, on_command(topic), qos_profile_sensor_data)
        until = time.monotonic() + 4
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        pubs = {
            topic: [
                p.node_namespace.rstrip("/") + "/" + p.node_name
                for p in node.get_publishers_info_by_topic(topic)
            ]
            for topic in topics
        }
        conflicts = command_conflicts(pubs, counts, suffix=robot.suffix)
        if any(conflicts.values()):
            raise RuntimeError(f"hardware command bypass or busy controller: {conflicts}")
        if not node.create_client(SetBool, robot.lease_service).wait_for_service(timeout_sec=2):
            raise RuntimeError("guarded hardware lease service unavailable")
        for part in ("whole_body", "gripper"):
            name = f"/topic_arm_{part}_target_joints_position_{robot.suffix}"
            if not any(
                p.node_name.startswith("node_mod_motor_")
                for p in node.get_subscriptions_info_by_topic(name)
            ):
                raise RuntimeError(f"missing motor consumer: {name}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    opts = p.add_mutually_exclusive_group()
    opts.add_argument(
        "--publish",
        action="store_true",
        help="allow a subsequent local guarded hardware enable; does not enable it",
    )
    opts.add_argument("--check", action="store_true", help="read-only hardware preflight; start nothing")
    opts.add_argument(
        "--recover",
        action="store_true",
        help="acknowledge an abnormal session on this host; stays in hold",
    )
    args = p.parse_args(argv)
    locks = []
    try:
        robot = resolve_robot(os.environ)
        if args.recover:
            conn = LocalConnection.connect(robot.suffix)
            try:
                print(conn.call(op="recover"))
            finally:
                conn.close()
            return
        env = dict(
            os.environ,
            ROBOT_ID=robot.robot_id,
            ROS_DOMAIN_ID=robot.domain,
            DAGGER_PUBLISH="1" if args.publish else "0",
        )
        dependency = Path(env.get("DAGGER_DEPENDENCY_ROOT", ROOT / "vendor"))
        validate(dependency)
        robot.validate_description(dependency / "openarmx_teleop_vr_306_v4", env)
        for path in (robot.lock_file, f"/tmp/collector_dagger_domain_{robot.domain}.lock"):
            if not args.check:
                fd = os.open(path, os.O_NOFOLLOW | os.O_RDWR | os.O_CREAT, 0o600)
                locks.append(fd)
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if conflicting_processes():
            raise RuntimeError("another control stack is running; it was not stopped")
        preflight(robot)
        if args.check:
            print("Read-only controller preflight passed. No motion or recording.")
            return
        path = runtime_path(robot.suffix)
        if os.path.lexists(path):
            st = path.lstat()
            if not stat.S_ISSOCK(st.st_mode) or st.st_uid != os.getuid():
                raise RuntimeError(f"unexpected local IPC path: {path}")
            with socket.socket(socket.AF_UNIX) as probe:
                probe.settimeout(0.5)
                try:
                    probe.connect(str(path))
                except ConnectionRefusedError:
                    path.unlink()  # Exclusive host locks and owned stale socket.
                else:
                    raise RuntimeError("resident gateway already running")
        env["DAGGER_V4_RUNTIME_ROOT"] = str(prepare_copy(dependency, ROOT / ".runtime"))
        child = subprocess.Popen(
            ["ros2", "launch", str(ROOT / "dagger/v4/stack.launch.py")], env=env, start_new_session=True
        )

        def stop(*_):
            if child.poll() is None:
                child.send_signal(signal.SIGINT)

        for sig in (signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, stop)
        try:
            if child.wait():
                raise RuntimeError("resident stack exited with an error")
        finally:
            stop()
            child.wait()
    except (OSError, ValueError, RuntimeError, ImportError, subprocess.SubprocessError) as exc:
        p.exit(1, f"Gateway stopped: {exc}\n")
    finally:
        for fd in locks:
            os.close(fd)


if __name__ == "__main__":
    main()
