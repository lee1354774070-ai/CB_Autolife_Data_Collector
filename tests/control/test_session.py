"""The session talks to a real FIFO subprocess and Unix lease, not to motor services."""

from argparse import Namespace
import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from dagger.gateway.authority import Authority
from dagger.gateway.transport import LocalConnection, Endpoints, runtime_path
from dagger.robot_profile import resolve_robot
from dagger.session import record, recording_base


RECORDER = """
import json, os, sys, time
from pathlib import Path
root=Path(sys.argv[1]); root.mkdir()
fifo=root/'.official_recording_control'
os.mkfifo(fifo); fd=os.open(fifo,os.O_RDWR)
(root/'.official_recording_pids').write_text('recorder '+str(os.getpid()))
status=root/'.official_recording_status.json'
def ack(name, rid=None, success=True):
    tmp=status.with_suffix('.tmp')
    tmp.write_text(json.dumps(dict(event=name,success=success,request_id=rid,wall_time=time.time(),episode_index=0)))
    tmp.replace(status)
ack('ready')
for line in os.fdopen(fd):
    pieces=line.rstrip().split(' ',2); name=pieces[0]
    with (root/'observed').open('a') as log: print(line.rstrip(),file=log,flush=True)
    if name=='quit': break
    if name=='seal':
        time.sleep(.25)
        ack(name,pieces[1],os.getenv('TEST_FAIL')!='1')
    else: ack('save_queued' if name=='save' else name,pieces[1])
"""


class SessionTest(unittest.TestCase):
    def test_only_durable_acknowledgement_releases_authority(self):
        for fail, truncated in ((True,False),(False,False),(False,True)):
            with (
                self.subTest(fail=fail,truncated=truncated),
                tempfile.TemporaryDirectory() as tmp,
                patch.dict(os.environ, XDG_RUNTIME_DIR=tmp),
            ):
                env = dict(
                    os.environ,
                    ROBOT_ID="999",
                    ROS_DOMAIN_ID="211",
                    ROBOT_TYPE="autolife_s2",
                    OUTPUT_BASE_DIR=tmp,
                    HG_DAGGER_RECORDER_CPUS="0",
                    TEST_FAIL=str(int(fail)),
                )
                robot = resolve_robot(env)
                a = Authority(robot.suffix)
                srv = Endpoints(a, runtime_path(robot.suffix), ("127.0.0.1", 0), "u" * 40)
                conn = LocalConnection.connect(robot.suffix)
                args = Namespace(task_name="example", task_text="test")
                base = recording_base(args, env)
                popen = subprocess.Popen

                def spawn(cmd, **kw):
                    self.assertEqual(cmd[-1], args.task_name)
                    self.assertEqual(kw["env"]["_COLLECTOR_DAGGER_RECORDING"], "1")
                    return popen([sys.executable, "-c", RECORDER, str(base)], **kw)

                observed = []

                def operator():
                    stop = time.monotonic() + 5
                    while time.monotonic() < stop:
                        try:
                            lines = (base / "observed").read_text()
                        except FileNotFoundError:
                            lines = ""
                        if "start " in lines:
                            if truncated:
                                event=base/".official_episode_event.json"
                                if not event.exists():
                                    event.write_text(json.dumps(dict(event="episode_truncated",wall_time=time.time())))
                            else:
                                with a.lock:
                                    a.gesture = "success"
                        if "seal " in lines:
                            with a.lock:
                                observed.append((a.session is not None, a.frozen, a.mode))
                            return
                        time.sleep(0.01)

                t = threading.Thread(target=operator)
                t.start()
                handlers = {n: signal.getsignal(n) for n in (signal.SIGTERM, signal.SIGINT)}
                try:
                    with patch("dagger.session.subprocess.Popen", side_effect=spawn):
                        if truncated:
                            with self.assertRaisesRegex(RuntimeError, "prefix saved; holding"):
                                record(args, env, robot, conn, base)
                        elif fail:
                            with self.assertRaisesRegex(RuntimeError, "seal not confirmed"):
                                record(args, env, robot, conn, base)
                        else:
                            record(args, env, robot, conn, base)
                    t.join(5)
                    self.assertEqual(observed, [(True, True, "HOLD")])
                    self.assertEqual(a.blocked, fail or truncated)
                    lines = (base / "observed").read_text().splitlines()
                    self.assertEqual(
                        [line.split()[0] for line in lines],
                        ["start", "save", "seal"] + ([] if fail or truncated else ["quit"]),
                    )
                    if truncated:
                        self.assertNotIn('task_success',lines[1])
                    else:
                        self.assertIn('"task_success":true', lines[1])
                finally:
                    conn.close()
                    srv.close()
                    t.join(5)
                    for n, handler in handlers.items():
                        signal.signal(n, handler)
