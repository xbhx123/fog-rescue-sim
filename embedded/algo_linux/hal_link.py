"""Link HAL: identical binary protocol over TCP (SIL) or POSIX serial/socat PTY (HIL/real car)."""

from __future__ import annotations

import os
import select
import socket
import termios
from abc import ABC, abstractmethod


class LinkHAL(ABC):
    @abstractmethod
    def connect(self) -> None: ...

    @abstractmethod
    def read_nonblock(self, max_bytes: int = 512) -> bytes: ...

    @abstractmethod
    def write_all(self, data: bytes) -> None: ...

    @abstractmethod
    def close(self) -> None: ...


class TcpLinkHAL(LinkHAL):
    """TCP client connecting to ctrl_rtos_sim (`--link tcp://127.0.0.1:9100`)."""

    def __init__(self, host: str = "127.0.0.1", port: int = 9100) -> None:
        self.host = host
        self.port = port
        self._sock: socket.socket | None = None

    def connect(self) -> None:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(3.0)
        s.connect((self.host, self.port))
        s.setblocking(False)
        self._sock = s

    def read_nonblock(self, max_bytes: int = 512) -> bytes:
        if self._sock is None:
            return b""
        try:
            data = self._sock.recv(max_bytes)
            return data
        except BlockingIOError:
            return b""
        except OSError:
            return b""

    def write_all(self, data: bytes) -> None:
        if self._sock is None or not data:
            return
        try:
            self._sock.sendall(data)
        except BlockingIOError:
            pass

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None


class SerialLinkHAL(LinkHAL):
    """Raw POSIX termios serial link (works with /dev/ttyUSB* or `socat` virtual PTY, zero pyserial dep)."""

    def __init__(self, device: str, baud: int = 115200) -> None:
        self.device = device
        self.baud = baud
        self._fd: int | None = None

    def connect(self) -> None:
        fd = os.open(self.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(fd)
        # Raw 8N1 mode
        attrs[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP |
                      termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON)
        attrs[1] &= ~termios.OPOST
        attrs[2] &= ~(termios.CSIZE | termios.PARENB)
        attrs[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
        attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
        baud_const = getattr(termios, f"B{self.baud}", termios.B115200)
        attrs[4] = baud_const
        attrs[5] = baud_const
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        self._fd = fd

    def read_nonblock(self, max_bytes: int = 512) -> bytes:
        if self._fd is None:
            return b""
        r, _, _ = select.select([self._fd], [], [], 0.0)
        if not r:
            return b""
        try:
            return os.read(self._fd, max_bytes)
        except BlockingIOError:
            return b""

    def write_all(self, data: bytes) -> None:
        if self._fd is None or not data:
            return
        os.write(self._fd, data)

    def close(self) -> None:
        if self._fd is not None:
            try:
                os.close(self._fd)
            finally:
                self._fd = None


def create_link(uri: str) -> LinkHAL:
    if uri.startswith("serial://"):
        return SerialLinkHAL(uri[len("serial://"):])
    hp = uri[len("tcp://"):] if uri.startswith("tcp://") else uri
    host, port_s = hp.rsplit(":", 1)
    return TcpLinkHAL(host=host, port=int(port_s))
