"""A simulated HNü 128 serial shell for tests, answering as the real camera did on 2026-12-04.

Reply texts are copied from the camera's replies in the round 1 SDK logs, except the
calibrated EM gain query (camstack's format) and the continuous start, which this camera has
not yet been seen to answer.
"""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Final

from .protocol import ENCODING, LINE_END, encode_reply

SERIAL_NUMBER: Final = "SN06283454"
PRODUCT_NUMBER: Final = "HA0128A1VUC000S"
READOUT_MODES: Final = ("Config", "EM_10MHz_10MHz", "EM_10MHz_5MHz", "EM_10MHz_2MHz",
                        "EM_20MHz_10MHz", "EM_20MHz_5MHz", "EM_20MHz_2MHz")
# Readout time (ms) of mode 1 on 2026-12-04; the other modes are scaled by their clocks
READOUT_TIME_MS: Final = 1.949183
CALIBRATION_WARMEST_C: Final = -30.0
PROMPT: Final = "CCCPv3::hnu$ "
VERSION_LINES: Final = ("", f"Serial number: {SERIAL_NUMBER}",
                        f"Product number: {PRODUCT_NUMBER}", "Firmware version: 3.1.72 (hnu)",
                        "Hardware version: 3.6.0", "FPGA version: 3.1.163 (0x4c9efde4)",
                        "Power supply version: 3.2.0")
CONFIGURATION_LINES: Final = ("RosApiVersion: 1.0.0", "CCDType: CCD60",
                              "CCDPartNumber: CCD60-01-1-H38", "CCDSizeX: 136",
                              "CCDSizeY: 130", "SetTempCCDCmd: tsp 1 %f",
                              "GetSetTempCCDCmd: rtsp 1", "TempCCDRange: -120, 35")
MODE_LINES: Final = ("EMSetRawGainCmd: sb 4 %d", "EMGetRawGainCmd: rb 4",
                     "EMRawGainRange: 0, 12100", "AnalogicSetGainCmd: cdsgain %d",
                     "AnalogicGetGainCmd: cdsgain", "AnalogicGainRange: 1, 8",
                     "AnalogicSetOffsetCmd: cdsoffset %d", "AnalogicGetOffsetCmd: cdsoffset",
                     "AnalogicOffsetRange: -32768, 32768",
                     "EmGainCalibrationTemperatureRange: -80.00, -30.00")
DEFAULT_OFFSET: Final = 5800


@dataclass
class CameraState:
    """What the simulated camera holds; tests read and change it directly."""
    # pylint: disable=too-many-instance-attributes

    # CCD, controller, power supply, FPGA, heatsink (round 1, D1 at +45 s)
    temperatures: list[float] = field(default_factory=lambda: [10.4, 24.0, 26.12, 38.67, 20.92])
    target: float = -44.99
    exposure: float = 0.0
    waiting: float = 0.0
    shutter: int = -2
    trigger: tuple[int, int] = (0, 1)
    em_raw: int = 0
    em_calibrated: int = 1
    analog_gain: int = 1
    analog_offset: int = DEFAULT_OFFSET
    mode: int | None = None
    acquiring: bool = False
    echo: bool = True
    serial_number: str = SERIAL_NUMBER


class SimulatedCamera:
    """A SerialPort that answers like the camera; every command sent is kept in sent."""

    def __init__(self, state: CameraState | None = None) -> None:
        self.state = state or CameraState()
        self.sent: list[str] = []
        self.closed = False
        # Bytes the next read returns; tests may corrupt them before they are read
        self.pending = b""
        self._handlers: dict[str, Callable[[list[str]], tuple[list[str], bool]]] = {
            "version": lambda _: (list(VERSION_LINES), True),
            "ls": lambda _: ([f"{n}: {name} 0" for n, name in enumerate(READOUT_MODES)], True),
            "ss": self._status,
            "ld": self._load,
            "se": lambda args: self._number("exposure", args),
            "sw": lambda args: self._number("waiting", args),
            "rsrt": lambda _: ([f"{self._readout_time():.6f}"], True),
            "rtsp": lambda _: ([f"1: {self.state.target:.3f}"], True),
            "tsp": self._set_target,
            "ssm": self._shutter,
            "stm": self._trigger,
            "rb": lambda _: ([f"4: {self.state.em_raw} (25.609 V)"], True),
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
        echoed = f"{command}\r\n".encode(ENCODING) if self.state.echo else b""
        if name == "echo":
            self.state.echo = args == ["1"]
            word = "on" if self.state.echo else "off"
            # The camera sends no checksum when it switches echo
            self.pending += echoed + f"Echo is now {word}\r\nOK".encode(ENCODING) + LINE_END
            return
        handler = self._handlers.get(name)
        lines, ok = handler(args) if handler else ([], False)
        prompt = PROMPT.encode(ENCODING) if self.state.echo else b""
        self.pending += echoed + encode_reply(lines, ok) + prompt

    def read(self, timeout_s: float) -> bytes:  # pylint: disable=unused-argument
        """Return everything the camera has sent and not yet been read."""
        data, self.pending = self.pending, b""
        return data

    def close(self) -> None:
        """Mark the port closed."""
        self.closed = True

    def _status(self, _: list[str]) -> tuple[list[str], bool]:
        state = "acquiring (1, 0.00000)" if self.state.acquiring else "blank (0, 0.00000)"
        temperatures = ", ".join(f"{value:.2f}" for value in self.state.temperatures)
        return ["Inf: 3", f"St: {state}", f"T: {temperatures}", "GPS: npt", "Err: 0"], True

    def _load(self, args: list[str]) -> tuple[list[str], bool]:
        mode = int(args[0]) if args else 0
        if mode == 0:
            return ["o.", "Echo is now off", *CONFIGURATION_LINES, "", *VERSION_LINES[1:], ""], True
        if self.state.acquiring or not 0 < mode < len(READOUT_MODES):
            return [], False
        self.state.mode = mode
        self.state.em_raw, self.state.em_calibrated = 0, 1
        self.state.analog_gain, self.state.analog_offset = 1, DEFAULT_OFFSET
        return ["o" * 31 + "." * 40, "HorizontalRegisterLineDelay: 4", *MODE_LINES], True

    def _readout_time(self) -> float:
        name = READOUT_MODES[self.state.mode or 1]
        horizontal_mhz = int(name.split("_")[1].removesuffix("MHz"))
        return READOUT_TIME_MS * 10 / horizontal_mhz

    def _number(self, attribute: str, args: list[str]) -> tuple[list[str], bool]:
        if args:
            setattr(self.state, attribute, float(args[0]))
        return [f"{getattr(self.state, attribute):.6f}"], True

    def _set_target(self, args: list[str]) -> tuple[list[str], bool]:
        self.state.target = float(args[1])
        return [f"1: {self.state.target:.3f}"], True

    def _shutter(self, args: list[str]) -> tuple[list[str], bool]:
        if args:
            self.state.shutter = int(args[0])
        return [str(self.state.shutter)], True

    def _trigger(self, args: list[str]) -> tuple[list[str], bool]:
        if args:
            self.state.trigger = (int(args[0]), int(args[1]))
        return [f"{self.state.trigger[0]} {self.state.trigger[1]}"], True

    def _set_raw_gain(self, args: list[str]) -> tuple[list[str], bool]:
        self.state.em_raw = int(args[1])
        if self.state.em_raw == 0:
            self.state.em_calibrated = 1
        return [f"4: {self.state.em_raw} (25.609 V)"], True

    def _calibrated_gain(self, args: list[str]) -> tuple[list[str], bool]:
        if self.state.temperatures[0] > CALIBRATION_WARMEST_C:
            return ["emgain: "], False
        if args:
            self.state.em_calibrated = int(args[0])
            # Some register value above zero; the camera's own mapping is not known
            self.state.em_raw = self.state.em_calibrated
        return [f"emgain: {self.state.em_calibrated:.2f}, {self.state.em_raw}"], True

    def _labelled(self, attribute: str, label: str, args: list[str]) -> tuple[list[str], bool]:
        if args:
            setattr(self.state, attribute, int(args[0]))
        return [f"{label}: {getattr(self.state, attribute)}"], True

    def _start(self, args: list[str]) -> tuple[list[str], bool]:
        self.state.acquiring = args != ["0"]
        return [], True

    def _abort(self, _: list[str]) -> tuple[list[str], bool]:
        self.state.acquiring = False
        return [], True
