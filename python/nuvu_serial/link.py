"""Camera Link serial through an EDT frame grabber (libpdv), beside a grabber that owns the DMA.

The serial line and the image DMA are separate on an EDT channel, so a frame grabber such as
edttake can take the images while this module talks to the camera through its own handle. It
never sets up image buffers on the channel.
"""
from __future__ import annotations

import ctypes
import fcntl
import threading
import time
from pathlib import Path
from types import TracebackType
from typing import Final, Protocol, Self, TextIO

from .protocol import ProtocolError, Reply, has_status, is_complete, parse_reply

DEFAULT_LIBRARY: Final = "/opt/EDTpdv/libpdv.so"
DEVICE_NAME: Final = b"pdv"
# A read returns as soon as this many bytes are waiting, then takes all that are
WAIT_COUNT: Final = 1
MS_PER_S: Final = 1000
# Folder shared by every process on the host, even under a service's PrivateTmp
LOCK_DIRECTORY: Final = Path("/run/lock")
# Leftover bytes are drained before each command, for at most this long: a noisy line must
# not stall every command
DRAIN_READ_S: Final = 0.02
DRAIN_LIMIT_S: Final = 0.2


class SerialPort(Protocol):
    """A serial line to the camera: libpdv on hardware, a simulator in tests."""

    def write(self, command: str) -> None:
        """Send command; the port adds the line terminator."""

    def read(self, timeout_s: float) -> bytes:
        """Return the bytes that arrive within timeout_s, possibly none."""

    def close(self) -> None:
        """Release the port."""


class PdvSerialPort:
    """The serial line of one EDT channel, through libpdv."""

    def __init__(self, board: int, channel: int, library: str = DEFAULT_LIBRARY) -> None:
        """Open the channel's serial line.

        :raises OSError: if libpdv does not load or the channel does not open
        """
        self._lib = ctypes.CDLL(library)
        self._lib.pdv_open_channel.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_int]
        self._lib.pdv_open_channel.restype = ctypes.c_void_p
        self._lib.pdv_serial_command.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
        self._lib.pdv_serial_command.restype = ctypes.c_int
        self._lib.pdv_serial_wait.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
        self._lib.pdv_serial_wait.restype = ctypes.c_int
        self._lib.pdv_serial_read.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        self._lib.pdv_serial_read.restype = ctypes.c_int
        self._lib.pdv_close.argtypes = [ctypes.c_void_p]
        self._lib.pdv_close.restype = ctypes.c_int
        self._device = self._lib.pdv_open_channel(DEVICE_NAME, board, channel)
        if not self._device:
            raise OSError(f"cannot open EDT board {board}, channel {channel}")

    def write(self, command: str) -> None:
        """Send command; libpdv adds the config's serial terminator.

        :raises OSError: if libpdv refuses it
        """
        if self._lib.pdv_serial_command(self._device, command.encode("latin1")) != 0:
            raise OSError(f"libpdv could not send {command!r}")

    def read(self, timeout_s: float) -> bytes:
        """Return the bytes that arrive within timeout_s, possibly none."""
        available = self._lib.pdv_serial_wait(self._device, int(timeout_s * MS_PER_S), WAIT_COUNT)
        if available <= 0:
            return b""
        # libpdv writes a terminating NUL after the bytes it reads
        buffer = ctypes.create_string_buffer(available + 1)
        count = self._lib.pdv_serial_read(self._device, buffer, available)
        return buffer.raw[:max(count, 0)]

    def close(self) -> None:
        """Close the channel handle."""
        if self._device:
            self._lib.pdv_close(self._device)
            self._device = None


class ChannelLock:
    """An advisory lock on one EDT channel's serial line, shared by every program that uses it.

    Two programs talking to the camera at once interleave commands and replies. The daemon
    holds this lock while connected; bench tools take it before opening the camera.
    """

    def __init__(self, board: int, channel: int, directory: Path = LOCK_DIRECTORY) -> None:
        self.path = directory / f"nuvu_pdv{board}_{channel}.lock"
        self._handle: TextIO | None = None

    def acquire(self) -> None:
        """Take the lock without waiting.

        :raises OSError: if another process holds it, naming the lock file
        """
        if self._handle is not None:
            return
        # Kept open for as long as the lock is held; release() closes it
        handle = self.path.open("a", encoding="utf-8")  # pylint: disable=consider-using-with
        try:
            fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            handle.close()
            raise OSError(f"another program is using the camera's serial line ({self.path})"
                          ) from error
        self._handle = handle

    def release(self) -> None:
        """Release the lock if held."""
        if self._handle is not None:
            self._handle.close()
            self._handle = None

    def __enter__(self) -> Self:
        self.acquire()
        return self

    def __exit__(self, kind: type[BaseException] | None, error: BaseException | None,
                 trace: TracebackType | None) -> None:
        self.release()


class SerialLink:
    """Sends one command at a time and returns its verified reply."""

    def __init__(self, port: SerialPort) -> None:
        self._port = port
        self._lock = threading.Lock()

    def send(self, command: str, timeout_s: float) -> Reply:
        """Send command and wait up to timeout_s for its whole reply.

        :raises ProtocolError: if no complete reply arrives in time, or it fails its checksum
        """
        with self._lock:
            self._drain()
            self._port.write(command)
            data = b""
            deadline = time.monotonic() + timeout_s
            while not is_complete(data):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise ProtocolError(f"no complete reply to {command!r} within {timeout_s} s"
                                        f" (got {data[-80:]!r})")
                data += self._port.read(remaining)
            return parse_reply(data)

    def send_unchecked(self, command: str, wait_s: float) -> bytes:
        """Send a command whose reply carries no checksum, such as echo 0.

        Return what arrives up to its status line, or within wait_s if none does.
        """
        with self._lock:
            self._drain()
            self._port.write(command)
            data = b""
            deadline = time.monotonic() + wait_s
            while not has_status(data) and (remaining := deadline - time.monotonic()) > 0:
                data += self._port.read(remaining)
            return data

    def close(self) -> None:
        """Close the port."""
        self._port.close()

    def _drain(self) -> None:
        # A reply that arrived late, or a checksum line's own line end, belongs to no command
        deadline = time.monotonic() + DRAIN_LIMIT_S
        while self._port.read(DRAIN_READ_S) and time.monotonic() < deadline:
            pass
