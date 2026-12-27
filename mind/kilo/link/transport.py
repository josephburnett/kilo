"""The body link's bytes on a raw fd (ptys): the virtual bodies' end.

Interface (structural)::

    transport.read(n: int) -> bytes   up to n bytes; blocks at most ~20-50 ms and
                                      returns b"" on timeout; raises OSError when
                                      the device is gone
    transport.write(data: bytes) -> None   raises OSError on failure
    transport.close() -> None
"""

from __future__ import annotations

import os
import select
import tty
from typing import Protocol

READ_TIMEOUT_S = 0.02


class Transport(Protocol):
    def read(self, n: int) -> bytes: ...

    def write(self, data: bytes) -> None: ...

    def close(self) -> None: ...



class FdTransport:
    """A raw file descriptor, e.g. a pty end. Used for the virtual body.

    Writes are non-blocking: when nobody drains the other end, bytes are
    dropped (like a UART with nobody listening) instead of wedging the writer.
    """

    def __init__(self, fd: int, owns_fd: bool = True):
        self.fd = fd
        self._owns = owns_fd
        os.set_blocking(fd, False)

    @classmethod
    def open(cls, path: str) -> "FdTransport":
        fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
        try:
            tty.setraw(fd)
        except Exception:
            pass
        return cls(fd)

    def read(self, n: int) -> bytes:
        r, _, _ = select.select([self.fd], [], [], READ_TIMEOUT_S)
        if not r:
            return b""
        try:
            data = os.read(self.fd, n)
        except BlockingIOError:
            return b""
        if not data:
            raise OSError("EOF on fd")
        return data

    def write(self, data: bytes) -> None:
        try:
            os.write(self.fd, data)
        except BlockingIOError:
            pass  # buffer full: drop

    def close(self) -> None:
        if self._owns:
            try:
                os.close(self.fd)
            except OSError:
                pass
