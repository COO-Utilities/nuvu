"""The camera's serial command shell (CCCPv3), as seen on an HNü 128 with firmware 3.1.72.

A reply is every byte the camera sends after a command: optional progress characters, lines
ending in CR LF, a status line (OK or ERROR), then a checksum line of four hex digits. The
checksum is the 16-bit sum of every reply byte before it, progress characters included.
"""
from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Final

LINE_END: Final = b"\r\n"
OK: Final = "OK"
ERROR: Final = "ERROR"
CHECKSUM_MASK: Final = 0xFFFF
CHECKSUM_DIGITS: Final = 4
ENCODING: Final = "latin1"

# The status line, then the checksum of everything before it
_END = re.compile(rb"(OK|ERROR)\r\n([0-9a-fA-F]{4})")
_STATUS = re.compile(rb"(OK|ERROR)\r\n")


class ProtocolError(RuntimeError):
    """A reply that is cut short, garbled, or fails its checksum."""


@dataclass(frozen=True)
class Reply:
    """One camera reply: its lines before the status line, and whether it said OK."""

    lines: tuple[str, ...]
    ok: bool

    def first(self) -> str:
        """Return the first line with text in it.

        :raises ProtocolError: if the reply has no text
        """
        for line in self.lines:
            if line.strip():
                return line.strip()
        raise ProtocolError("reply has no value")

    def fields(self) -> dict[str, str]:
        """Return the 'key: value' lines as a mapping; other lines are left out."""
        pairs = (line.split(":", 1) for line in self.lines if ":" in line)
        return {key.strip(): value.strip() for key, value in pairs}


def checksum(data: bytes) -> int:
    """Return the camera's checksum of data."""
    return sum(data) & CHECKSUM_MASK


def is_complete(data: bytes) -> bool:
    """True once data holds a status line and its checksum."""
    return _END.search(data) is not None


def has_status(data: bytes) -> bool:
    """True once data holds a status line, with or without a checksum after it."""
    return _STATUS.search(data) is not None


def parse_reply(data: bytes) -> Reply:
    """Parse and verify one complete reply.

    :raises ProtocolError: if data has no status line, or its checksum does not match
    """
    end = _END.search(data)
    if end is None:
        raise ProtocolError(f"reply has no status line: {data[-80:]!r}")
    body = data[:end.start(2)]
    expected = int(end.group(2), 16)
    if checksum(body) != expected:
        raise ProtocolError(f"reply checksum {checksum(body):04x}, camera sent {expected:04x}")
    text = data[:end.start(1)].decode(ENCODING)
    lines = tuple(_strip_progress(line) for line in text.split("\r\n"))
    return Reply(lines=tuple(line for line in lines if line), ok=end.group(1) == b"OK")


def encode_reply(lines: list[str] | tuple[str, ...], ok: bool = True) -> bytes:
    """Return a reply as the camera sends it, for simulators and tests."""
    body = b"".join(line.encode(ENCODING) + LINE_END for line in lines)
    body += (OK if ok else ERROR).encode(ENCODING) + LINE_END
    return body + f"{checksum(body):0{CHECKSUM_DIGITS}x}".encode(ENCODING) + LINE_END


def _strip_progress(line: str) -> str:
    # A readout mode load prints 'o' and '.' while it works, then its first line
    return re.sub(r"^[o.]+(?=[A-Z]|$)", "", line)
