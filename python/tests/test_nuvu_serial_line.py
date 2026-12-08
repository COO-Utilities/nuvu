"""Test the serial reply format, the serial line and the channel lock without hardware."""
import pytest

from nuvu_serial.serial_line import (
    ChannelLock,
    PdvSerialPort,
    ProtocolError,
    SerialLine,
    checksum,
    encode_reply,
    encode_upload,
    parse_reply,
)

SHORT_TIMEOUT_S = 0.05

# (command, reply lines, checksum the camera sent), copied from the SDK's serial log of
# 2026-12-04; each reply ended in OK
LOGGED_REPLIES = [
    ("se", ["0.000000"], 0x0246),
    ("abort", [], 0x00B1),
    ("rtsp 1", ["1: -44.990"], 0x02B8),
    ("tsp 1 -60", ["1: -60.000"], 0x02A4),
    ("sb 4 0", ["4: 0 (25.609 V)"], 0x03A1),
    ("stm", ["0 1"], 0x0149),
    ("ssm", ["-2"], 0x0127),
    ("rsrt", ["1.949183"], 0x0269),
    ("cdsoffset", ["CDS offset: 5800"], 0x0570),
    ("ss", ["Inf: 3", "St: blank (0, 0.00000)", "T: 10.40, 24.00, 26.12, 38.67, 20.92",
            "GPS: npt", "Err: 0"], 0x133A),
    ("ls", ["0: Config 0", "1: EM_10MHz_10MHz 0", "2: EM_10MHz_5MHz 0", "3: EM_10MHz_2MHz 0",
            "4: EM_20MHz_10MHz 0", "5: EM_20MHz_5MHz 0", "6: EM_20MHz_2MHz 0"], 0x2220),
    ("version", ["", "Serial number: SN06283454", "Product number: HA0128A1VUC000S",
                 "Firmware version: 3.1.72 (hnu)", "Hardware version: 3.6.0",
                 "FPGA version: 3.1.163 (0x4c9efde4)", "Power supply version: 3.2.0"], 0x36AA),
    # Progress characters ("o.") count towards the checksum
    ("ld 0", ["o.", "Echo is now off", "RosApiVersion: 1.0.0", "CCDType: CCD60",
              "CCDPartNumber: CCD60-01-1-H38", "CCDSerialNumber: 12012-05-05",
              "InitialSetTempCCD: -44.99", "DefaultSetTempCCD: -60", "CCDSizeX: 136",
              "CCDSizeY: 130", "SetTempCCDCmd: tsp 1 %f", "GetSetTempCCDCmd: rtsp 1",
              "TempCCDRange: -120, 35", "GetTempCCDCmd: rt 1", "GetTempCtrlCmd: rt 0", "",
              "Serial number: SN06283454", "Product number: HA0128A1VUC000S",
              "Firmware version: 3.1.72 (hnu)", "Hardware version: 3.6.0",
              "FPGA version: 3.1.163 (0x4c9efde4)", "Power supply version: 3.2.0", ""], 0x91C9),
]


@pytest.mark.parametrize(("command", "lines", "sent"), LOGGED_REPLIES,
                         ids=[reply[0] for reply in LOGGED_REPLIES])
def test_checksum_matches_the_camera(command, lines, sent):
    """The checksum the camera sent is the 16-bit sum of the reply bytes before it."""
    del command
    data = encode_reply(lines)
    assert data.endswith(f"{sent:04x}\r\n".encode())
    assert parse_reply(data) == [line for line in lines if line.strip("o.")]


def test_error_reply_raises():
    """The camera's refusal (seg on a warm CCD, logged checksum 0483) is an error."""
    data = encode_reply(["emgain: "], ok=False)
    assert data.endswith(b"0483\r\n")
    with pytest.raises(ProtocolError, match="ERROR: emgain"):
        parse_reply(data)


def test_checksum_wraps_at_16_bits():
    """The sum keeps only its low 16 bits."""
    assert checksum(b"\xff" * 300) == (255 * 300) & 0xFFFF


def test_parse_strips_readout_mode_progress():
    """A mode load's progress characters do not reach the reply lines."""
    assert parse_reply(encode_reply(["ooooo.....", "ooEMSetRawGainCmd: sb 4 %d"])) == [
        "EMSetRawGainCmd: sb 4 %d"]


def test_parse_refuses_a_bad_checksum():
    """A corrupted byte fails the checksum."""
    data = bytearray(encode_reply(["0.000000"]))
    data[0] = ord("1")
    with pytest.raises(ProtocolError, match="checksum"):
        parse_reply(bytes(data))


def test_parse_refuses_an_incomplete_reply():
    """A reply cut short before its checksum is an error."""
    with pytest.raises(ProtocolError, match="no complete reply"):
        parse_reply(b"0.000000\r\nOK\r\n")


class ScriptedPort:
    """A SerialPort that answers each command with queued replies, split across reads."""

    def __init__(self, *replies: bytes) -> None:
        self.replies = list(replies)
        self.chunks: list[bytes] = []
        self.written: list[str | bytes] = []
        self.closed = False

    def write(self, command: str) -> None:
        """Record command and queue its reply in two pieces."""
        self.written.append(command)
        self._queue_reply()

    def write_bytes(self, data: bytes) -> None:
        """Record data and queue its reply in two pieces."""
        self.written.append(data)
        self._queue_reply()

    def _queue_reply(self) -> None:
        if self.replies:
            reply = self.replies.pop(0)
            self.chunks += [reply[:3], reply[3:]]

    def read(self, timeout_s: float) -> bytes:  # pylint: disable=unused-argument
        """Return the next chunk, or nothing."""
        return self.chunks.pop(0) if self.chunks else b""

    def close(self) -> None:
        """Mark the port closed."""
        self.closed = True


def test_ask_assembles_a_reply_split_across_reads():
    """Reads are joined until the checksum arrives."""
    port = ScriptedPort(encode_reply(["1: -44.990"]))
    assert SerialLine(port).ask("rtsp 1", timeout_s=1.0) == ["1: -44.990"]
    assert port.written == ["rtsp 1"]


def test_ask_drains_leftovers_first():
    """Bytes waiting before a command, e.g. a late reply, are not taken as its reply."""
    port = ScriptedPort(encode_reply(["0.000000"]))
    port.chunks.append(encode_reply(["stale"]))
    assert SerialLine(port).ask("se", timeout_s=1.0) == ["0.000000"]


def test_ask_times_out_on_a_partial_reply():
    """A reply that never completes raises, naming the command."""
    port = ScriptedPort(b"0.0000")
    with pytest.raises(ProtocolError, match="'se': no complete reply"):
        SerialLine(port).ask("se", timeout_s=SHORT_TIMEOUT_S)


def test_send_stops_at_ok():
    """echo 0 has no checksum; its reply ends at OK."""
    port = ScriptedPort(b"Echo is now off\r\nOK\r\n")
    SerialLine(port).send("echo 0", wait_s=10.0)
    assert port.written == ["echo 0"] and not port.chunks


def test_upload_bytes_are_the_sdks():
    """Header, two line feeds, a NUL, then little-endian 16-bit values, as libnuvu builds them."""
    assert encode_upload("ssva", 3, (4, 128)) == b"ssva 2 3\n\n\x00\x04\x00\x80\x00"


@pytest.mark.parametrize("value", [-1, 65536])
def test_upload_refuses_values_beyond_16_bits(value):
    """A value the camera's 16-bit table cannot hold is refused before anything is sent."""
    with pytest.raises(ValueError, match="ssva values"):
        encode_upload("ssva", 3, (4, value))


def test_upload_sends_bytes_and_checks_the_reply():
    """An upload goes out as raw bytes and its reply is checked like any other."""
    port = ScriptedPort(encode_reply([]), encode_reply([], ok=False))
    line = SerialLine(port)
    assert not line.upload("ssva", 3, (7, 128), timeout_s=1.0)
    assert port.written == [encode_upload("ssva", 3, (7, 128))]
    with pytest.raises(ProtocolError, match="'ssva 2 3': camera answered ERROR"):
        line.upload("ssva", 3, (7, 128), timeout_s=1.0)


def test_close_closes_the_port():
    """Closing the line closes its port."""
    port = ScriptedPort()
    SerialLine(port).close()
    assert port.closed


def test_channel_lock_is_exclusive(tmp_path):
    """A second holder of the same channel is refused until the first releases it."""
    first, second = ChannelLock(0, 0, tmp_path), ChannelLock(0, 0, tmp_path)
    with first:
        with pytest.raises(OSError, match="another program"):
            second.acquire()
        with ChannelLock(0, 1, tmp_path):
            pass
    second.acquire()
    second.release()
    assert first.path.name == "nuvu_pdv0_0.lock"


class FakePdvLib:
    """Stands in for libpdv: bytes waiting on the line, and the calls made."""
    # pylint: disable=missing-function-docstring

    def __init__(self, waiting: bytes, wait_cap: int) -> None:
        self.waiting = waiting
        self.wait_cap = wait_cap
        self.waits: list[int] = []
        self.binary: list[tuple[bytes, int]] = []

    def pdv_serial_wait(self, device, msecs, count):  # pylint: disable=unused-argument
        self.waits.append(msecs)
        return min(len(self.waiting), self.wait_cap)

    def pdv_serial_get_numbytes(self, device):  # pylint: disable=unused-argument
        return len(self.waiting)

    def pdv_serial_binary_command(self, device, data, size):  # pylint: disable=unused-argument
        self.binary.append((data, size))
        return 0

    def pdv_serial_read(self, device, buffer, size):  # pylint: disable=unused-argument
        data, self.waiting = self.waiting[:size], self.waiting[size:]
        buffer.value = data
        return len(data)


def fake_pdv_port(lib: FakePdvLib) -> PdvSerialPort:
    """A PdvSerialPort on a fake library, skipping the real open."""
    port = PdvSerialPort.__new__(PdvSerialPort)
    port._lib, port._device = lib, 1  # pylint: disable=protected-access
    return port


def test_pdv_read_never_asks_for_the_default_timeout():
    """libpdv takes 0 ms as its 1000 ms default, so short waits ask for 1 ms."""
    lib = FakePdvLib(b"", wait_cap=1)
    port = fake_pdv_port(lib)
    for timeout_s in (0.0, 0.0004, 0.005):
        assert port.read(timeout_s) == b""
    assert lib.waits == [1, 1, 5]


def test_pdv_read_takes_every_waiting_byte():
    """A wait count capped at one byte still reads all that is waiting."""
    reply = encode_reply(["0.000000"])
    port = fake_pdv_port(FakePdvLib(reply, wait_cap=1))
    assert port.read(1.0) == reply


def test_pdv_binary_write_sends_every_byte():
    """The NUL inside an upload is sent: libpdv gets the full length, not a C string."""
    lib = FakePdvLib(b"", wait_cap=1)
    data = encode_upload("ssva", 3, (4, 128))
    fake_pdv_port(lib).write_bytes(data)
    assert lib.binary == [(data, len(data))]
