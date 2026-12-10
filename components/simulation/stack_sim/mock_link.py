"""What the mock ground links share: a TCP port the dashboard opens.

The dashboard reaches every simulated link over TCP (`tcp://host:port`), so the simulator may run
on another computer. Two programs serve those ports, split the way the real hardware is:

  ground_link.py   the SiK multipoint pair and the RTK base. Needs pymavlink.
  payload_esp.py   the payload's ESP32-S3 and its ground receiver. Needs rclpy.

This module holds what both need, so neither has to import the other's dependency.
"""
import select
import socket
import threading


class Served:
    """A TCP port the dashboard opens. One client at a time: a new one replaces the old, because
    pressing Connect again must not leave a dead reader holding the port."""

    def __init__(self, bind, port, name, say=print):
        self.name, self.say, self.lock = name, say, threading.Lock()
        self.sock, self.peer = None, ""
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((bind, port))
        self.srv.listen(1)
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            try:
                s, a = self.srv.accept()
            except OSError:
                return
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self.lock:
                old, self.sock, self.peer = self.sock, s, f"{a[0]}:{a[1]}"
            if old is not None:
                try:
                    old.close()
                except OSError:
                    pass
            self.say(f"{self.name}: {self.peer} connected")

    def drop(self, s):
        with self.lock:
            if self.sock is s:
                self.sock, self.peer = None, ""
        try:
            s.close()
        except OSError:
            pass
        self.say(f"{self.name}: client gone")

    def send(self, b):
        with self.lock:
            s = self.sock
        if s is None:
            return False
        try:
            s.sendall(b)
            return True
        except OSError:
            self.drop(s)
            return False

    def recv(self, n=4096):
        """What the client sent, or b"". b"" also means there is no client."""
        with self.lock:
            s = self.sock
        if s is None:
            return b""
        try:
            if not select.select([s], [], [], 0)[0]:
                return b""
            d = s.recv(n)
        except OSError:
            self.drop(s)
            return b""
        if not d:
            self.drop(s)
        return d
