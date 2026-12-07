"""Test the serial link and the channel lock without a frame grabber."""
import pytest

from nuvu_serial.link import ChannelLock, SerialLink
from nuvu_serial.protocol import ProtocolError, encode_reply

SHORT_TIMEOUT_S = 0.05


class ScriptedPort:
    """A SerialPort that returns queued chunks, one per read."""

    def __init__(self, *chunks: bytes) -> None:
        self.chunks = list(chunks)
        self.written: list[str] = []
        self.closed = False

    def write(self, command: str) -> None:
        """Record command."""
        self.written.append(command)

    def read(self, timeout_s: float) -> bytes:  # pylint: disable=unused-argument
        """Return the next chunk, or nothing."""
        return self.chunks.pop(0) if self.chunks else b""

    def close(self) -> None:
        """Mark the port closed."""
        self.closed = True

    def queue(self, *chunks: bytes) -> None:
        """Queue chunks for reads after the next write."""
        self.chunks.extend(chunks)


class ReplyingPort(ScriptedPort):
    """A ScriptedPort that queues its replies only when written to, like a camera."""

    def __init__(self, *replies: bytes) -> None:
        super().__init__()
        self.replies = list(replies)

    def write(self, command: str) -> None:
        """Record command and queue its reply in two pieces."""
        super().write(command)
        reply = self.replies.pop(0)
        self.queue(reply[:3], reply[3:])


def test_send_assembles_a_reply_split_across_reads():
    """Reads are joined until the checksum arrives."""
    port = ReplyingPort(encode_reply(["1: -44.990"]))
    reply = SerialLink(port).send("rtsp 1", timeout_s=1.0)
    assert port.written == ["rtsp 1"]
    assert reply.first() == "1: -44.990"


def test_send_drains_leftovers_first():
    """Bytes waiting before a command, e.g. a late reply, are not taken as its reply."""
    port = ReplyingPort(encode_reply(["0.000000"]))
    port.queue(encode_reply(["stale"]))
    assert SerialLink(port).send("se", timeout_s=1.0).first() == "0.000000"


def test_send_times_out_on_a_partial_reply():
    """A reply that never completes raises, showing what arrived."""
    port = ScriptedPort()
    link = SerialLink(port)
    port.write = lambda command: port.queue(b"0.0000")  # type: ignore[method-assign]
    with pytest.raises(ProtocolError, match="no complete reply"):
        link.send("se", timeout_s=SHORT_TIMEOUT_S)


def test_send_unchecked_stops_at_the_status_line():
    """echo 0 has no checksum; its reply ends at OK."""
    port = ReplyingPort(b"Echo is now off\r\nOK\r\n")
    data = SerialLink(port).send_unchecked("echo 0", wait_s=10.0)
    assert data == b"Echo is now off\r\nOK\r\n"


def test_send_unchecked_gives_up_after_wait():
    """A command with no answer returns what arrived once wait_s is over."""
    port = ScriptedPort()
    assert SerialLink(port).send_unchecked("msg pong", wait_s=SHORT_TIMEOUT_S) == b""


def test_close_closes_the_port():
    """Closing the link closes its port."""
    port = ScriptedPort()
    SerialLink(port).close()
    assert port.closed


def test_channel_lock_is_exclusive(tmp_path):
    """A second holder of the same channel is refused until the first releases it."""
    first, second = ChannelLock(0, 0, tmp_path), ChannelLock(0, 0, tmp_path)
    with first:
        with pytest.raises(OSError, match="another program"):
            second.acquire()
        # Another channel is independent
        with ChannelLock(0, 1, tmp_path):
            pass
    second.acquire()
    second.release()
    assert first.path.name == "nuvu_pdv0_0.lock"


def test_channel_lock_acquire_is_idempotent(tmp_path):
    """Acquiring a held lock again is a no-op."""
    lock = ChannelLock(1, 0, tmp_path)
    lock.acquire()
    lock.acquire()
    lock.release()
    lock.release()
