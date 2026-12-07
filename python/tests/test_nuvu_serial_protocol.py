"""Test the serial reply format against replies the HNü 128 sent on 2026-12-04."""
import pytest

from nuvu_serial.protocol import (
    ProtocolError,
    checksum,
    encode_reply,
    has_status,
    is_complete,
    parse_reply,
)

# (command, reply lines, OK, checksum the camera sent), copied from the SDK's serial log
LOGGED_REPLIES = [
    ("se", ["0.000000"], True, 0x0246),
    ("abort", [], True, 0x00B1),
    ("rtsp 1", ["1: -44.990"], True, 0x02B8),
    ("tsp 1 -60", ["1: -60.000"], True, 0x02A4),
    ("sb 4 0", ["4: 0 (25.609 V)"], True, 0x03A1),
    ("stm", ["0 1"], True, 0x0149),
    ("ssm", ["-2"], True, 0x0127),
    ("rsrt", ["1.949183"], True, 0x0269),
    ("cdsoffset", ["CDS offset: 5800"], True, 0x0570),
    ("seg 1", ["emgain: "], False, 0x0483),
    ("ss", ["Inf: 3", "St: blank (0, 0.00000)", "T: 10.40, 24.00, 26.12, 38.67, 20.92",
            "GPS: npt", "Err: 0"], True, 0x133A),
    ("ls", ["0: Config 0", "1: EM_10MHz_10MHz 0", "2: EM_10MHz_5MHz 0", "3: EM_10MHz_2MHz 0",
            "4: EM_20MHz_10MHz 0", "5: EM_20MHz_5MHz 0", "6: EM_20MHz_2MHz 0"], True, 0x2220),
    ("version", ["", "Serial number: SN06283454", "Product number: HA0128A1VUC000S",
                 "Firmware version: 3.1.72 (hnu)", "Hardware version: 3.6.0",
                 "FPGA version: 3.1.163 (0x4c9efde4)", "Power supply version: 3.2.0"],
     True, 0x36AA),
    # Progress characters ("o.") count towards the checksum
    ("ld 0", ["o.", "Echo is now off", "RosApiVersion: 1.0.0", "CCDType: CCD60",
              "CCDPartNumber: CCD60-01-1-H38", "CCDSerialNumber: 12012-05-05",
              "InitialSetTempCCD: -44.99", "DefaultSetTempCCD: -60", "CCDSizeX: 136",
              "CCDSizeY: 130", "SetTempCCDCmd: tsp 1 %f", "GetSetTempCCDCmd: rtsp 1",
              "TempCCDRange: -120, 35", "GetTempCCDCmd: rt 1", "GetTempCtrlCmd: rt 0", "",
              "Serial number: SN06283454", "Product number: HA0128A1VUC000S",
              "Firmware version: 3.1.72 (hnu)", "Hardware version: 3.6.0",
              "FPGA version: 3.1.163 (0x4c9efde4)", "Power supply version: 3.2.0", ""],
     True, 0x91C9),
]


@pytest.mark.parametrize(("command", "lines", "ok", "sent"), LOGGED_REPLIES,
                         ids=[reply[0] for reply in LOGGED_REPLIES])
def test_checksum_matches_the_camera(command, lines, ok, sent):
    """The checksum the camera sent is the 16-bit sum of the reply bytes before it."""
    del command
    data = encode_reply(lines, ok)
    assert data.endswith(f"{sent:04x}\r\n".encode())
    reply = parse_reply(data)
    assert reply.ok is ok
    assert reply.lines == tuple(line for line in lines if line.strip("o."))


def test_checksum_wraps_at_16_bits():
    """The sum keeps only its low 16 bits."""
    assert checksum(b"\xff" * 300) == (255 * 300) & 0xFFFF


def test_parse_reads_fields_and_first_value():
    """Replies read as 'key: value' fields or as their first line."""
    reply = parse_reply(encode_reply(["", "Serial number: SN1", "Product number: P"]))
    assert reply.first() == "Serial number: SN1"
    assert reply.fields() == {"Serial number": "SN1", "Product number": "P"}


def test_parse_strips_readout_mode_progress():
    """A mode load's progress characters do not reach the reply lines."""
    reply = parse_reply(encode_reply(["ooooo.....", "ooHorizontalRegisterLineDelay: 4"]))
    assert reply.lines == ("HorizontalRegisterLineDelay: 4",)


def test_parse_refuses_a_bad_checksum():
    """A corrupted byte fails the checksum."""
    data = bytearray(encode_reply(["0.000000"]))
    data[0] = ord("1")
    with pytest.raises(ProtocolError, match="checksum"):
        parse_reply(bytes(data))


def test_parse_refuses_a_reply_without_status():
    """A reply cut short before its status line is an error."""
    with pytest.raises(ProtocolError, match="status line"):
        parse_reply(b"0.000000\r\n")


def test_completeness_needs_the_checksum():
    """A reply is complete only once its checksum has arrived; its status line comes first."""
    data = encode_reply(["0.000000"])
    status_end = data.index(b"OK\r\n") + len(b"OK\r\n")
    assert has_status(data[:status_end]) and not is_complete(data[:status_end])
    assert is_complete(data)
    assert not has_status(b"0.000000\r\n")


def test_empty_reply_has_no_value():
    """A reply with no text has no first value."""
    with pytest.raises(ProtocolError):
        parse_reply(encode_reply([])).first()
