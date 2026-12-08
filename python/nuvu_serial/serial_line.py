"""The camera's serial shell (CCCPv3) over an EDT frame grabber's Camera Link serial line.

A reply is the lines the camera sends after a command, each ending in CR LF, then OK or ERROR,
then a checksum line: four hex digits of the 16-bit sum of every reply byte before it. A
readout mode load first prints progress characters ('o', '.'); they count towards the checksum.

The serial line and the image DMA are separate on an EDT channel, so a frame grabber program
(edttake) can take the images while this module talks to the camera through its own handle.
"""
from __future__ import annotations

import ctypes
import fcntl
import re
import struct
import threading
import time
from collections.abc import Callable, Sequence
from pathlib import Path
from types import TracebackType
from typing import Final, Protocol, Self, TextIO

DEFAULT_LIBRARY: Final = "/opt/EDTpdv/libpdv.so"
# Shared by every process on the host, even under a service's PrivateTmp
LOCK_DIRECTORY: Final = Path("/run/lock")
ENCODING: Final = "latin1"
LINE_END: Final = b"\r\n"
# An upload is a text header, this separator, then the values as little-endian 16-bit words,
# as the Nuvu SDK's sendPartialSeqVars builds it. The header's line ends tell the camera that
# binary data follows; nothing is sent after the values
UPLOAD_SEPARATOR: Final = b"\n\n\0"
CHECKSUM_MASK: Final = 0xFFFF
# Leftover bytes, such as the CR LF after a checksum, are drained before each command for at
# most DRAIN_LIMIT_S, so that a noisy line cannot stall every command. Two bytes take 0.2 ms
# at 115200 baud
DRAIN_READ_S: Final = 0.005
DRAIN_LIMIT_S: Final = 0.2
MS_PER_S: Final = 1000

_REPLY_END = re.compile(rb"(OK|ERROR)\r\n([0-9a-fA-F]{4})")
_PROGRESS = re.compile(r"^[o.]+(?=[A-Z]|$)")


class ProtocolError(RuntimeError):
    """A reply that is cut short, fails its checksum, or says ERROR."""


class SerialPort(Protocol):
    """A serial line to the camera: libpdv on hardware, a simulator in tests."""

    def write(self, command: str) -> None:
        """Send command; the port adds the line terminator."""

    def write_bytes(self, data: bytes) -> None:
        """Send data exactly as given, with no terminator."""

    def read(self, timeout_s: float) -> bytes:
        """Return the bytes that arrive within timeout_s, possibly none."""

    def close(self) -> None:
        """Release the port."""


def checksum(data: bytes) -> int:
    """Return the camera's checksum of data."""
    return sum(data) & CHECKSUM_MASK


def parse_reply(data: bytes) -> list[str]:
    """Return the non-empty lines of a complete reply.

    :raises ProtocolError: if data has no status line, its checksum does not match, or the
        camera answered ERROR
    """
    end = _REPLY_END.search(data)
    if end is None:
        raise ProtocolError(f"no complete reply (got {data[-80:]!r})")
    sent = int(end.group(2), 16)
    if checksum(data[:end.start(2)]) != sent:
        raise ProtocolError(f"reply checksum {checksum(data[:end.start(2)]):04x}, "
                            f"camera sent {sent:04x}")
    text = data[:end.start(1)].decode(ENCODING)
    lines = [line for line in (_PROGRESS.sub("", line) for line in text.split("\r\n")) if line]
    if end.group(1) == b"ERROR":
        raise ProtocolError(f"camera answered ERROR: {' / '.join(lines)}")
    return lines


def encode_upload(command: str, start: int, values: Sequence[int]) -> bytes:
    """Return the bytes that upload values to the camera's table from index start.

    :raises ValueError: if a value does not fit in 16 bits
    """
    try:
        words = struct.pack(f"<{len(values)}H", *values)
    except struct.error as error:
        raise ValueError(f"{command} values {tuple(values)}: {error}") from None
    header = f"{command} {len(values)} {start}".encode(ENCODING)
    return header + UPLOAD_SEPARATOR + words


def encode_reply(lines: list[str] | tuple[str, ...], ok: bool = True) -> bytes:
    """Return a reply as the camera sends it, for the simulator and tests."""
    body = b"".join(line.encode(ENCODING) + LINE_END for line in lines)
    body += b"OK\r\n" if ok else b"ERROR\r\n"
    return body + f"{checksum(body):04x}".encode(ENCODING) + LINE_END


class SerialLine:
    """Sends one command at a time and returns its verified reply."""

    def __init__(self, port: SerialPort) -> None:
        self._port = port
        self._lock = threading.Lock()

    def ask(self, command: str, timeout_s: float) -> list[str]:
        """Send command and return its reply lines.

        :raises ProtocolError: if no complete, valid OK reply arrives within timeout_s
        """
        return self._ask(command, lambda: self._port.write(command), timeout_s)

    def upload(self, command: str, start: int, values: Sequence[int],
               timeout_s: float) -> list[str]:
        """Upload values to the camera's table from index start and return the reply lines.

        :raises ValueError: if a value does not fit in 16 bits
        :raises ProtocolError: if no complete, valid OK reply arrives within timeout_s
        """
        data = encode_upload(command, start, values)
        label = f"{command} {len(values)} {start}"
        return self._ask(label, lambda: self._port.write_bytes(data), timeout_s)

    def send(self, command: str, wait_s: float) -> None:
        """Send a command whose reply has no checksum (echo 0) and discard its reply."""
        with self._lock:
            self._exchange(lambda: self._port.write(command), wait_s,
                           lambda data: data.rstrip().endswith(b"OK"))

    def close(self) -> None:
        """Close the port."""
        self._port.close()

    def _ask(self, label: str, write: Callable[[], None], timeout_s: float) -> list[str]:
        with self._lock:
            data = self._exchange(write, timeout_s, _REPLY_END.search)
        try:
            return parse_reply(data)
        except ProtocolError as error:
            raise ProtocolError(f"{label!r}: {error}") from None

    def _exchange(self, write: Callable[[], None], timeout_s: float,
                  complete: Callable[[bytes], object]) -> bytes:
        self._drain()
        write()
        data = b""
        deadline = time.monotonic() + timeout_s
        while not complete(data) and (remaining := deadline - time.monotonic()) > 0:
            data += self._port.read(remaining)
        return data

    def _drain(self) -> None:
        # A reply that arrived late belongs to no command
        deadline = time.monotonic() + DRAIN_LIMIT_S
        while self._port.read(DRAIN_READ_S) and time.monotonic() < deadline:
            pass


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
        self._lib.pdv_serial_binary_command.argtypes = [ctypes.c_void_p, ctypes.c_char_p,
                                                        ctypes.c_int]
        self._lib.pdv_serial_binary_command.restype = ctypes.c_int
        self._lib.pdv_serial_wait.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
        self._lib.pdv_serial_wait.restype = ctypes.c_int
        self._lib.pdv_serial_read.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        self._lib.pdv_serial_read.restype = ctypes.c_int
        self._lib.pdv_serial_get_numbytes.argtypes = [ctypes.c_void_p]
        self._lib.pdv_serial_get_numbytes.restype = ctypes.c_int
        self._lib.pdv_close.argtypes = [ctypes.c_void_p]
        self._lib.pdv_close.restype = ctypes.c_int
        self._device = self._lib.pdv_open_channel(b"pdv", board, channel)
        if not self._device:
            raise OSError(f"cannot open EDT board {board}, channel {channel}")

    def write(self, command: str) -> None:
        """Send command; libpdv adds the EDT config's serial terminator.

        :raises OSError: if libpdv refuses it
        """
        if self._lib.pdv_serial_command(self._device, command.encode(ENCODING)) != 0:
            raise OSError(f"libpdv could not send {command!r}")

    def write_bytes(self, data: bytes) -> None:
        """Send data exactly as given; libpdv adds no terminator.

        :raises OSError: if libpdv refuses it
        """
        if self._lib.pdv_serial_binary_command(self._device, data, len(data)) != 0:
            raise OSError(f"libpdv could not send {data[:24]!r}")

    def read(self, timeout_s: float) -> bytes:
        """Return the bytes that arrive within timeout_s, possibly none."""
        # libpdv takes a 0 ms timeout as its 1000 ms default, so wait at least 1 ms. The wait
        # returns once a byte is waiting; its count may be capped, so ask how many there are
        timeout_ms = max(1, round(timeout_s * MS_PER_S))
        waited = self._lib.pdv_serial_wait(self._device, timeout_ms, 1)
        if waited <= 0:
            return b""
        available = max(waited, self._lib.pdv_serial_get_numbytes(self._device))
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
