"""Model-independent reference publisher: Python stdlib only; no ROS or Torch."""

import socket
import ssl
import threading

from .credentials import token_file
from .protocol import Connection


class Publisher(Connection):
    def __init__(self, sock, robot, token):
        self._io_lock = threading.Lock()
        self._stop = threading.Event()
        self._keeper = None
        super().__init__(sock, robot, token)

    def call(self, **msg):
        with self._io_lock:
            return super().call(**msg)

    def _keepalive(self):
        # Renew the connection only. No ticket, trajectory, or motion watchdog
        # is refreshed while the planner is busy or a human is correcting.
        while not self._stop.wait(0.5):
            try:
                self.status()
            except (OSError, EOFError, ValueError):
                self.close()
                return

    def close(self):
        self._stop.set()
        super().close()
        if self._keeper and self._keeper is not threading.current_thread():
            self._keeper.join(2)

    @classmethod
    def connect(cls, host, port, *, robot, source, token_path, tls=False, ca_file=None):
        token = token_file(token_path)
        sock = socket.create_connection((host, port), timeout=2.0)
        try:
            if tls:
                sock = ssl.create_default_context(cafile=ca_file).wrap_socket(sock, server_hostname=host)
            else:
                import ipaddress

                if not ipaddress.ip_address(sock.getpeername()[0]).is_loopback:
                    raise ValueError("use TLS for LAN or SSH forwarding to localhost")
            conn = cls(sock, robot, token)
            try:
                conn.call(op="claim", source=source)
                conn._keeper = threading.Thread(target=conn._keepalive, daemon=True)
                conn._keeper.start()
            except BaseException:
                conn.close()
                raise
            return conn
        except BaseException:
            sock.close()
            raise

    def status(self):
        return self.call(op="status")

    def plan(self):
        return self.call(op="ticket")

    def submit(self, plan, seq, body, grippers):
        return self.call(
            op="command",
            ticket=plan["ticket"],
            epoch=plan["epoch"],
            units="degrees",
            seq=seq,
            body=body,
            grippers=grippers,
        )
