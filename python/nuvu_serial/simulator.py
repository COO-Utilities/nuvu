"""A simulated HNü 128 serial shell for tests, answering as the real camera did on 2026-12-04.

Replies are copied from the camera's replies in the round 1 SDK logs, except the calibrated EM
gain reply when cold and the continuous start, not yet seen on this camera.
"""
from __future__ import annotations

import re
import struct
from collections.abc import Callable
from typing import Final

from .serial_line import ENCODING, UPLOAD_SEPARATOR, encode_reply

SERIAL_NUMBER: Final = "SN06283454"
PRODUCT_NUMBER: Final = "HA0128A1VUC000S"
READOUT_MODES: Final = ("Config", "EM_10MHz_10MHz", "EM_10MHz_5MHz", "EM_10MHz_2MHz",
                        "EM_20MHz_10MHz", "EM_20MHz_5MHz", "EM_20MHz_2MHz")
# Readout time after ld 1 and the SDK's sequencer uploads that follow it, and without them
READOUT_TIME_MS: Final = 1.907712
LOADED_READOUT_TIME_MS: Final = 1.949183
# Sequencer variables after ld 1, as dsv listed them (every other variable is 0)
SEQUENCER_SIZE: Final = 256
LOADED_SEQUENCER: Final = {0: 130, 4: 136, 10: 1, 13: 134, 14: 2, 17: 20, 18: 100}
_UPLOAD_HEADER = re.compile(rb"ssva (\d+) (\d+)")
CALIBRATION_WARMEST_C: Final = -30.0
DEFAULT_OFFSET: Final = 5800
VERSION_LINES: Final = ("", f"Serial number: {SERIAL_NUMBER}",
                        f"Product number: {PRODUCT_NUMBER}", "Firmware version: 3.1.72 (hnu)",
                        "Hardware version: 3.6.0", "FPGA version: 3.1.163 (0x4c9efde4)",
                        "Power supply version: 3.2.0")
SETUP_LINES: Final = ("o.", "Echo is now off", "RosApiVersion: 1.0.0", "CCDType: CCD60",
                      "TempCCDRange: -120, 35", "", *VERSION_LINES[1:], "")
MODE_LINES: Final = ("o" * 31 + "." * 40, "EMSetRawGainCmd: sb 4 %d",
                     "EmGainCalibrationTemperatureRange: -80.00, -30.00")

Reply = tuple[list[str], bool]


class SimulatedCamera:
    """A SerialPort that answers like the camera; tests read and change its attributes.

    sent keeps the commands written; pending holds the bytes the next read returns.
    """
    # pylint: disable=too-many-instance-attributes

    def __init__(self) -> None:
        # CCD, controller, power supply, FPGA, heatsink, as on power-up in round 1
        self.temperatures = [10.4, 24.0, 26.12, 38.67, 20.92]
        self.target = -44.99
        self.exposure = self.waiting = 0.0
        self.shutter = -2
        self.trigger = "0 1"
        self.em_raw = 0
        self.em_gain = 1
        # Raw EM gain register a mode load leaves; the camera's own value is not known
        self.loaded_em_raw = 0
        # False keeps the raw register as it is through sb, like a write that did not take
        self.em_raw_writable = True
        self.analog_gain = 1
        self.analog_offset = DEFAULT_OFFSET
        self.acquiring = False
        self.sequencer = _loaded_sequencer()
        self.sent: list[str] = []
        self.pending = b""
        self.closed = False
        self._handlers: dict[str, Callable[[list[str]], Reply]] = {
            "version": lambda _: (list(VERSION_LINES), True),
            "ls": lambda _: ([f"{n}: {name} 0" for n, name in enumerate(READOUT_MODES)], True),
            "ss": self._status,
            "ld": self._load,
            "se": lambda args: self._number("exposure", args),
            "sw": lambda args: self._number("waiting", args),
            "rsrt": lambda _: ([f"{self._readout_time():.6f}"], True),
            # Sent as text, without its values, the camera refuses it (2026-12-08)
            "ssva": lambda _: ([], False),
            "dsv": lambda _: ([f"{n}: {value}" for n, value in enumerate(self.sequencer)], True),
            "rtsp": lambda _: ([f"1: {self.target:.3f}"], True),
            "tsp": self._set_target,
            "ssm": self._shutter,
            "stm": self._trigger,
            "rb": lambda _: ([f"4: {self.em_raw} (25.609 V)"], True),
            "sb": self._set_raw_gain,
            "seg": self._calibrated_gain,
            "cdsgain": lambda args: self._labelled("analog_gain", "Gain 1", args),
            "cdsoffset": lambda args: self._labelled("analog_offset", "CDS offset", args),
            "re": self._start,
            "abort": self._abort,
        }

    def write(self, command: str) -> None:
        """Take a command and queue the camera's reply."""
        self.sent.append(command)
        name, *args = command.split()
        if name == "echo":
            # The camera sends no checksum when it switches echo
            self.pending += "Echo is now off\r\nOK\r\n".encode(ENCODING)
            return
        handler = self._handlers.get(name)
        self.pending += encode_reply(*handler(args)) if handler else encode_reply([], ok=False)

    def write_bytes(self, data: bytes) -> None:
        """Take a sequencer upload, "ssva <count> <start>" with its values, and queue the reply.

        sent records it as its text header followed by the values, e.g. 'ssva 2 3 [4, 128]'.
        """
        header, _, words = data.partition(UPLOAD_SEPARATOR)
        match = _UPLOAD_HEADER.fullmatch(header)
        count, start = (int(group) for group in match.groups()) if match else (0, 0)
        if not match or len(words) != 2 * count or start + count > SEQUENCER_SIZE:
            self.sent.append(repr(data))
            self.pending += encode_reply([], ok=False)
            return
        values = list(struct.unpack(f"<{count}H", words))
        self.sent.append(f"{header.decode(ENCODING)} {values}")
        self.sequencer[start:start + count] = values
        self.pending += encode_reply([], ok=True)

    def read(self, timeout_s: float) -> bytes:  # pylint: disable=unused-argument
        """Return everything the camera has sent and not yet been read."""
        data, self.pending = self.pending, b""
        return data

    def close(self) -> None:
        """Mark the port closed."""
        self.closed = True

    def _status(self, _: list[str]) -> Reply:
        state = "acquiring (1, 0.00000)" if self.acquiring else "blank (0, 0.00000)"
        temperatures = ", ".join(f"{value:.2f}" for value in self.temperatures)
        return ["Inf: 3", f"St: {state}", f"T: {temperatures}", "GPS: npt", "Err: 0"], True

    def _load(self, args: list[str]) -> Reply:
        mode = int(args[0])
        if mode == 0:
            return list(SETUP_LINES), True
        if self.acquiring or not 0 < mode < len(READOUT_MODES):
            return [], False
        self.em_raw, self.em_gain = self.loaded_em_raw, 1
        self.analog_gain, self.analog_offset = 1, DEFAULT_OFFSET
        self.sequencer = _loaded_sequencer()
        return list(MODE_LINES), True

    def _readout_time(self) -> float:
        return LOADED_READOUT_TIME_MS if self.sequencer == _loaded_sequencer() else READOUT_TIME_MS

    def _number(self, attribute: str, args: list[str]) -> Reply:
        if args:
            setattr(self, attribute, float(args[0]))
        return [f"{getattr(self, attribute):.6f}"], True

    def _set_target(self, args: list[str]) -> Reply:
        self.target = float(args[1])
        return [f"1: {self.target:.3f}"], True

    def _shutter(self, args: list[str]) -> Reply:
        if args:
            self.shutter = int(args[0])
        return [str(self.shutter)], True

    def _trigger(self, args: list[str]) -> Reply:
        if args:
            self.trigger = " ".join(args)
        return [self.trigger], True

    def _set_raw_gain(self, args: list[str]) -> Reply:
        if self.em_raw_writable:
            self.em_raw = int(args[1])
        return [f"4: {self.em_raw} (25.609 V)"], True

    def _calibrated_gain(self, args: list[str]) -> Reply:
        # Warm, the camera answers the query but refuses every write, even seg 1
        if args and self.temperatures[0] > CALIBRATION_WARMEST_C:
            return ["emgain: "], False
        if args:
            # The camera's own gain-to-register mapping is not known; any value above 0 does
            self.em_gain = self.em_raw = int(args[0])
        gain = f"{self.em_gain:.1f}"
        return [f"emgain: {gain}, {gain}, {gain}, {gain}"], True

    def _labelled(self, attribute: str, label: str, args: list[str]) -> Reply:
        if args:
            setattr(self, attribute, int(args[0]))
        return [f"{label}: {getattr(self, attribute)}"], True

    def _start(self, args: list[str]) -> Reply:
        self.acquiring = args != ["0"]
        return [], True

    def _abort(self, _: list[str]) -> Reply:
        self.acquiring = False
        return [], True


def _loaded_sequencer() -> list[int]:
    return [LOADED_SEQUENCER.get(n, 0) for n in range(SEQUENCER_SIZE)]
