"""Bounded JSON-lines transport. Session management is local Unix IPC only."""

import hmac
import ipaddress
import os
from pathlib import Path
import socket
import socketserver
import stat
import threading
import uuid


from .protocol import VERSION, Connection, encode, read_message


def runtime_path(robot):
    parent = Path(os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}")
    if not parent.is_dir():
        parent = Path("/tmp") / f"autolife-{os.getuid()}"
        parent.mkdir(mode=0o700, exist_ok=True)
    st = parent.lstat()
    if not stat.S_ISDIR(st.st_mode) or st.st_uid != os.getuid() or st.st_mode & 0o077:
        raise ValueError("gateway runtime directory must be private and owned by this user")
    return parent / f"collector-gateway-{robot}.sock"


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        a = self.server.authority
        local, peer = self.server.local, uuid.uuid4().hex
        self.request.settimeout(3.0)
        with self.server.clients_lock:
            if self.server.stopping.is_set():
                return
            self.server.clients.add(self.request)
        try:
            hello = read_message(self.rfile)
            if (
                hello.get("version") != VERSION
                or hello.get("robot") != a.robot
                or (
                    not local
                    and (
                        not isinstance(hello.get("token"), str)
                        or not hello["token"].isascii()
                        or not hmac.compare_digest(hello["token"], self.server.token)
                    )
                )
            ):
                self.wfile.write(encode({"error": "identity, version or authentication refused"}))
                return
            self.wfile.write(encode({"ok": {"robot": a.robot, "version": VERSION}}))
            while True:
                msg = read_message(self.rfile)
                op = msg.get("op")
                try:
                    with a.lock:
                        if self.server.stopping.is_set():
                            return
                        if local and op == "check":
                            a.tick()
                            result = dict(a.state(), armed=a.armed, publisher=a.owner is not None)
                        elif local and op == "recover":
                            a.recover()
                            result = a.state()
                        elif local:
                            result = a.control(peer, op)
                        else:
                            result = a.external(peer, op, msg)
                    response = {"ok": result}
                except (ValueError, TypeError, OverflowError) as exc:
                    response = {"error": str(exc)}
                self.wfile.write(encode(response))  # Never hold the control lock for network I/O.
        except (OSError, EOFError, ValueError, UnicodeError, RecursionError):
            pass
        finally:
            with self.server.clients_lock:
                self.server.clients.discard(self.request)
            with a.lock:
                if local and a.session == peer:
                    a.close_session(peer, clean=False)
                elif not local:
                    a.disconnect(peer)


class Bounded(socketserver.ThreadingMixIn):
    daemon_threads = True

    def process_request(self, sock, address):
        if not self.slots.acquire(blocking=False):
            self.shutdown_request(sock)
            return
        try:
            super().process_request(sock, address)
        except BaseException:
            self.slots.release()
            raise

    def process_request_thread(self, sock, address):
        try:
            if self.tls:
                sock.settimeout(2.0)
                sock = self.tls.wrap_socket(sock, server_side=True)
            super().process_request_thread(sock, address)
        except OSError:
            sock.close()
        finally:
            self.slots.release()


class TCP(Bounded, socketserver.TCPServer):
    allow_reuse_address = True


class Local(Bounded, socketserver.UnixStreamServer):
    pass


class Endpoints:
    def __init__(self, authority, path, address, token, tls=None):
        if not ipaddress.ip_address(address[0]).is_loopback and tls is None:
            raise ValueError("LAN listening requires TLS; otherwise use SSH port forwarding")
        self.path = Path(path)
        self.servers = []
        tcp = TCP(address, Handler)
        try:
            local = Local(str(path), Handler)
        except BaseException:
            tcp.server_close()
            raise
        os.chmod(path, 0o600)
        for srv, is_local in ((tcp, False), (local, True)):
            srv.clients, srv.clients_lock = set(), threading.Lock()
            srv.stopping = threading.Event()
            srv.authority, srv.local, srv.token = authority, is_local, token
            srv.slots, srv.tls = threading.BoundedSemaphore(8), None if is_local else tls
            threading.Thread(
                target=srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True
            ).start()
            self.servers.append(srv)
        self.address = tcp.server_address

    def close(self):
        for srv in self.servers:
            with srv.clients_lock:
                srv.stopping.set()
                for client in tuple(srv.clients):
                    try:
                        client.shutdown(socket.SHUT_RDWR)
                    except OSError:
                        pass
        for srv in self.servers:
            srv.shutdown()
            srv.server_close()
        self.path.unlink(missing_ok=True)


class LocalConnection(Connection):
    """Only the robot account may create, complete or recover recording sessions."""

    @classmethod
    def connect(cls, robot):
        sock = socket.socket(socket.AF_UNIX)
        try:
            sock.settimeout(2.0)
            sock.connect(str(runtime_path(robot)))
            return cls(sock, robot)
        except BaseException:
            sock.close()
            raise
