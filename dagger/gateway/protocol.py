"""Authenticated command wire format shared with non-ROS workstations."""

import json
import socket

LIMIT = 8192
VERSION = 1


def encode(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False).encode() + b"\n"


def read_message(stream):
    raw = stream.readline(LIMIT + 1)
    if not raw:
        raise EOFError
    if len(raw) > LIMIT or not raw.endswith(b"\n"):
        raise ValueError("message too large or incomplete")
    msg = json.loads(raw)
    if not isinstance(msg, dict):
        raise ValueError("expected an object")
    return msg


class Connection:
    """One persistent socket and one outstanding request. Never reconnect/replay implicitly."""

    def __init__(self, sock, robot, token=None):
        self.sock = sock
        self.reader = sock.makefile("rb")
        try:
            self.call(version=VERSION, robot=robot, token=token)
        except BaseException:
            self.close()
            raise

    def call(self, **msg):
        data = encode(msg)
        try:
            self.sock.sendall(data)
            result = read_message(self.reader)
        except (OSError, EOFError, ValueError):
            # There is no valid request/reply pairing after an uncertain read.
            Connection.close(self)
            raise
        if "ok" not in result:
            raise ValueError(result.get("error", "gateway rejected request"))
        return result["ok"]

    def close(self):
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.reader.close()
        self.sock.close()
