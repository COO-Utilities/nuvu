"""Nuvu HNü camera control over Camera Link serial, without the Nuvu SDK.

The camera is driven through its own command shell (see serial_line) while another program
(edttake) takes the images. Times are in milliseconds and temperatures in Celsius.

Every command here was sent to this camera by the Nuvu SDK on 2026-12-04, with the reply shown
beside it, unless its comment says otherwise.
"""
from __future__ import annotations

from collections.abc import Callable
from enum import IntEnum
from pathlib import Path
from typing import Final

from hardware_device_base import HardwareSensorBase

from .serial_line import (
    DEFAULT_LIBRARY,
    LOCK_DIRECTORY,
    ChannelLock,
    PdvSerialPort,
    ProtocolError,
    SerialLine,
    SerialPort,
)

DEFAULT_LOGFILE: Final = __name__.rsplit(".", 1)[-1]
# Nuvu's preferred readout mode, valid on every camera (SDK examples)
DEFAULT_READOUT_MODE: Final = 1
DEFAULT_TIMEOUT_S: Final = 2.0
# ld 1 took 15.3 s on the first load after power-up and 5.1 s after that (2026-12-04)
READOUT_MODE_TIMEOUT_S: Final = 30.0
ECHO_WAIT_S: Final = 0.5
# Sequencer variable uploads (start index, values) the SDK sends after every readout mode
# load, each as "ssva <count> <start>" plus binary values. They set the 128 x 134 line readout
# and the 1.907712 ms readout time (524.2 Hz) of every frame taken so far; without them the
# camera reads 136 x 136 lines in 1.949183 ms. By the names ld 1 gives the indices: 3 flush X
# begin, 4 read X, 9 flush X end, 10 clean X lines, 12 flush Y begin, 13 read Y, 14 overscan
SEQUENCER_UPLOAD_COMMAND: Final = "ssva"
READOUT_SETUP: Final = ((3, (4, 128, 0, 0, 0, 0, 3, 1, 0, 0, 128, 6)),
                        (3, (7, 128, 0, 0, 0, 0, 0)))
# camstack's continuous start; not yet seen on this camera
START_COMMAND: Final = "re -1"
# Nuvu: stay below 1000 unless photon counting (HNü manual 4.3)
EM_GAIN_LIMIT: Final = 1000
EM_GAIN_MINIMUM: Final = 1
# Warmest CCD temperature at which the camera accepts calibrated EM gain (its reply to ld 1)
EM_GAIN_MAX_CCD_TEMP: Final = -30.0
# The SDK's warm-up target on this camera
WARMUP_TARGET_TEMP: Final = -55.0
# The camera's state word in ss while it is not reading out
IDLE_STATE: Final = "blank"
MS_PER_S: Final = 1000.0

# Settings that need the readout and the grabber stopped while they change
RESTART_SETTINGS: Final = frozenset({"readout_mode", "trigger_mode", "analog_gain",
                                     "analog_offset"})
# What the grabber receives for every EM readout mode at 1x1 after READOUT_SETUP, as the SDK
# reported it
FRAME_BUFFER_BYTES_LINES: Final = (256, 134)
FRAME_DATA_REGION: Final = (0, 4, 128, 130)  # x offset, y offset, width, height in pixels
PIXEL_DEPTH: Final = 16


class Temperature(IntEnum):
    """Camera components, in the order ss lists their temperatures."""

    CCD = 0
    CONTROLLER = 1
    POWER_SUPPLY = 2
    FPGA = 3
    HEATSINK = 4


class ShutterMode(IntEnum):
    """Shutter modes as the camera numbers them."""

    OPEN = 2
    CLOSE = -2
    AUTO = 0


class TriggerMode(IntEnum):
    """Trigger modes as the camera numbers them (camstack; same numbers as the SDK's)."""

    EXT_HIGH_LOW_EXP = -2
    EXT_HIGH_LOW = -1
    INTERNAL = 0
    EXT_LOW_HIGH = 1
    EXT_LOW_HIGH_EXP = 2


class NuvuSerialCamera(HardwareSensorBase):
    """A Nuvu HNü camera controlled over Camera Link serial; another program takes images."""
    # pylint: disable=too-many-instance-attributes,too-many-public-methods

    def __init__(self, log: bool = True,  # pylint: disable=too-many-arguments
                 logfile: str = DEFAULT_LOGFILE, *, expected_serial: str | None = None,
                 board: int = 0, channel: int = 0, readout_mode: int = DEFAULT_READOUT_MODE,
                 library: str = DEFAULT_LIBRARY, timeout_s: float = DEFAULT_TIMEOUT_S,
                 em_gain_limit: int = EM_GAIN_LIMIT, em_gain_requires_cold: bool = True,
                 em_gain_max_ccd_temp: float = EM_GAIN_MAX_CCD_TEMP,
                 warmup_target_temp: float = WARMUP_TARGET_TEMP,
                 port_factory: Callable[[int, int], SerialPort] | None = None,
                 lock_directory: Path = LOCK_DIRECTORY) -> None:
        """Set up the driver; nothing is sent until connect().

        :param expected_serial: serial number connect() requires; any camera if None
        :param board: EDT board index
        :param channel: Camera Link channel on the board
        :param readout_mode: readout mode connect() loads
        :param em_gain_limit: highest calibrated EM gain set_em_gain() accepts
        :param em_gain_requires_cold: refuse EM gain above its minimum on a warm CCD
        :param em_gain_max_ccd_temp: warmest CCD temperature that counts as cold
        :param warmup_target_temp: target prepare_shutdown() sets
        :param port_factory: opens the serial line for (board, channel); libpdv by default
        """
        super().__init__(log, logfile)
        self.expected_serial = expected_serial
        self.board = board
        self.channel = channel
        self.readout_mode = readout_mode
        self.library = library
        self.timeout_s = timeout_s
        self.em_gain_limit = em_gain_limit
        self._em_gain_requires_cold = True
        self.em_gain_requires_cold = em_gain_requires_cold
        self.em_gain_max_ccd_temp = em_gain_max_ccd_temp
        self.warmup_target_temp = warmup_target_temp
        self._port_factory = port_factory or self._open_pdv
        self._channel_lock = ChannelLock(board, channel, lock_directory)
        self._line: SerialLine | None = None
        self._last_reply: list[str] = []
        self._loaded_mode: int | None = None
        # The camera's replies to version and ld 0, read at connect
        self.versions: dict[str, str] = {}
        self.configuration: dict[str, str] = {}

    @property
    def em_gain_requires_cold(self) -> bool:
        """True while set_em_gain() refuses EM gain above its minimum on a warm CCD."""
        return self._em_gain_requires_cold

    @em_gain_requires_cold.setter
    def em_gain_requires_cold(self, enabled: bool) -> None:
        # Log every change so the log shows when the safety was off
        if enabled == self._em_gain_requires_cold:
            return
        self._em_gain_requires_cold = enabled
        if enabled:
            self.report_info("EM gain cold guard on")
        else:
            self.report_warning("EM gain cold guard OFF: EM gain can be raised on a warm CCD")

    # Connection

    def connect(self) -> None:  # pylint: disable=arguments-differ
        """Take the channel lock, open the serial line and check the camera.

        The EDT board must already be set up (initcam) with a config whose serial_term ends
        commands with LF CR, as Nuvu's nc_16cl.cfg does. Writes nothing that changes the
        camera's temperature. Stops a running readout and loads the configured readout mode.
        On any failure the driver stays disconnected; if the expected camera answered, it is
        first left stopped, EM gain register 0 and shutter closed.
        """
        if self.is_connected():
            self.report_warning("Already connected")
            return
        try:
            self._channel_lock.acquire()
            self._line = SerialLine(self._port_factory(self.board, self.channel))
            # The camera echoes commands until told not to; this answer has no checksum
            self._line.send("echo 0", ECHO_WAIT_S)
        except (OSError, RuntimeError) as error:
            self._release(f"Connect failed: {error}")
            return
        self._set_connected(True)
        if not self._identify():
            self._release("Connect failed: see the errors above")
            return
        if not self._set_up():
            # The camera answers, so it can still be made safe before the line closes
            self._make_safe()
            self._release("Connect failed: see the errors above")
            return
        self.report_info(f"Connected to {self.get_model()} {self.get_serial_number()}")

    def _identify(self) -> bool:
        # version: "Serial number: SN06283454", "Product number: HA0128A1VUC000S", ...
        self.versions = _fields(self._ask("version"))
        if not self.versions:
            return False
        serial = self.get_serial_number()
        if self.expected_serial is not None and serial != self.expected_serial:
            self.report_error(f"camera {serial} is not the expected {self.expected_serial}")
            return False
        return True

    def _set_up(self) -> bool:
        # ld 0: the camera's setup, "CCDType: CCD60", "TempCCDRange: -120, 35", ...
        self.configuration = _fields(self._ask("ld 0", READOUT_MODE_TIMEOUT_S))
        if not self.configuration:
            return False
        # The camera refuses a mode load while reading out; an unknown state counts as reading
        if self.is_acquiring() is not False and not self.abort():
            return False
        return self.set_readout_mode(self.readout_mode)

    def disconnect(self) -> None:
        """Stop any readout, close the serial line and release the channel.

        This does not warm up the detector; see prepare_shutdown().
        """
        if not self.is_connected():
            self.report_warning("Already disconnected from device")
            return
        if self.is_acquiring() is not False:
            self.abort()
        self._release("Disconnected from camera", error=False)

    def _release(self, message: str, error: bool = True) -> None:
        if self._line is not None:
            self._line.close()
            self._line = None
        self._channel_lock.release()
        self._set_connected(False)
        self._loaded_mode = None
        if error:
            self.report_error(message)
        else:
            self.report_info(message)

    def _open_pdv(self, board: int, channel: int) -> SerialPort:
        return PdvSerialPort(board, channel, self.library)

    # Commands

    def _ask(self, command: str, timeout_s: float | None = None) -> list[str] | None:
        """Send command and return its reply lines, or None (reported) if it failed."""
        if self._line is None:
            self.report_error("Camera is not connected")
            return None
        try:
            lines = self._line.ask(command, timeout_s or self.timeout_s)
        except (OSError, ProtocolError) as error:
            self.report_error(str(error))
            return None
        self.report_debug(f"{command!r} -> {' / '.join(lines)}")
        self._last_reply = lines
        return lines

    def _ask_number(self, command: str) -> float | None:
        """Send a query and read the number its reply starts with.

        Replies read like '0.000000', '-2', '1: -44.990', '4: 0 (25.609 V)' or
        'emgain: 100.00, ...'.
        """
        lines = self._ask(command)
        if lines is None:
            return None
        try:
            return float(lines[0].split(":", 1)[-1].split()[0].rstrip(","))
        except (IndexError, ValueError):
            self.report_error(f"unexpected reply to {command!r}: {lines!r}")
            return None

    def _send_command(self, command: str,  # pylint: disable=arguments-differ
                      timeout_s: float | None = None) -> bool:
        """Send command; True if the camera answered OK with a valid checksum."""
        return self._ask(command, timeout_s) is not None

    def _read_reply(self) -> str:
        """Return the lines of the last reply, joined."""
        return "\n".join(self._last_reply)

    # Identity

    def get_serial_number(self) -> str | None:
        """Camera serial number, read at connect."""
        return self.versions.get("Serial number")

    def get_model(self) -> str | None:
        """Camera product number, e.g. 'HA0128A1VUC000S'."""
        return self.versions.get("Product number")

    def get_firmware_version(self) -> str | None:
        """Firmware version, e.g. '3.1.72 (hnu)'."""
        return self.versions.get("Firmware version")

    def get_detector_type(self) -> str | None:
        """Detector type, e.g. 'CCD60'."""
        return self.configuration.get("CCDType")

    # Temperatures

    def get_temperature(self, component: Temperature = Temperature.CCD) -> float | None:
        """Temperature of one component."""
        temperatures = self.get_temperatures()
        return None if temperatures is None else temperatures[component]

    def get_temperatures(self) -> dict[Temperature, float] | None:
        """Temperature of every component, from one status query."""
        # ss: "T: 10.40, 24.00, 26.12, 38.67, 20.92" in Temperature's order
        values = _fields(self._ask("ss")).get("T", "").split(",")
        try:
            if len(values) < len(Temperature):
                raise ValueError(f"{len(values)} values")
            return {component: float(values[component]) for component in Temperature}
        except ValueError as error:
            self.report_error(f"no temperatures in the status ({error})")
            return None

    def get_target_temperature(self) -> float | None:
        """Detector target temperature."""
        return self._ask_number("rtsp 1")  # "1: -44.990"

    def set_target_temperature(self, temp_c: float) -> bool:
        """Set the detector target temperature; the camera ramps to it."""
        return self._send_command(f"tsp 1 {temp_c:g}")  # "1: -60.000"

    def prepare_shutdown(self) -> bool:
        """Stop the readout, switch EM gain off, close the shutter and aim at a warm target.

        Returns once the target is set; the caller watches the CCD warm.
        Every step is tried even if one fails.
        """
        results = [self._make_safe(), self.set_target_temperature(self.warmup_target_temp)]
        return all(results)

    def _make_safe(self) -> bool:
        """Stop the readout, zero the EM gain register and close the shutter, each tried."""
        results = [self.abort(), self.set_em_gain(EM_GAIN_MINIMUM),
                   self.set_shutter_mode(ShutterMode.CLOSE)]
        return all(results)

    # Readout

    def get_readout_modes(self) -> dict[int, str]:
        """Readout modes by number, e.g. {1: 'EM_10MHz_10MHz'}; mode 0 is the camera's setup."""
        # ls: "0: Config 0", "1: EM_10MHz_10MHz 0", ...
        listed = _fields(self._ask("ls"))
        return {int(number): entry.split()[0] for number, entry in listed.items()
                if number.isdigit() and int(number) >= 1}

    def get_readout_mode(self) -> int | None:
        """The readout mode this driver last loaded; the camera cannot be asked."""
        return self._loaded_mode

    def set_readout_mode(self, mode: int) -> bool:
        """Load a readout mode, apply READOUT_SETUP and zero the EM gain register.

        Refused while reading out. Resets analog gain and offset. Fails if the EM gain register
        does not read back 0. Takes 5 s, 15 s on the first load after power-up.
        """
        # ld <mode> prints progress, then the mode's sequencer variables and commands. A
        # refused load leaves the camera in its old mode
        if not self._send_command(f"ld {mode:d}", READOUT_MODE_TIMEOUT_S):
            return False
        # Loaded but not set up: the readout is not the one the frame constants describe
        self._loaded_mode = None
        if not all(self._upload(start, values) for start, values in READOUT_SETUP):
            return False
        if not self._sequencer_matches(READOUT_SETUP):
            return False
        # A load applies the mode's own EM gain, which is not known to be the minimum
        if not self._zero_em_gain():
            return False
        self._loaded_mode = mode
        return True

    def _zero_em_gain(self) -> bool:
        """Zero the raw EM gain register and check that it reads back 0."""
        if not self.set_em_gain(EM_GAIN_MINIMUM):
            return False
        # The raw register, not the calibrated gain, which the camera does not support warm
        raw = self._ask_number("rb 4")
        if raw is None or int(raw) != 0:
            self.report_error(f"EM gain register reads {raw} after zeroing it, not 0")
            return False
        return True

    def _upload(self, start: int, values: tuple[int, ...]) -> bool:
        """Upload sequencer variables; True if the camera answered OK with a valid checksum."""
        if self._line is None:
            self.report_error("Camera is not connected")
            return False
        label = f"{SEQUENCER_UPLOAD_COMMAND} {len(values)} {start}"
        try:
            self._line.upload(SEQUENCER_UPLOAD_COMMAND, start, values, self.timeout_s)
        except (OSError, ProtocolError) as error:
            self.report_error(str(error))
            return False
        self.report_debug(f"{label!r} {values} -> OK")
        return True

    def _sequencer_matches(self, uploads: tuple[tuple[int, tuple[int, ...]], ...]) -> bool:
        """Read the sequencer variables back and check that the uploads, in order, took."""
        expected: dict[int, int] = {}
        for start, values in uploads:
            expected.update(zip(range(start, start + len(values)), values))
        # dsv: "0: 130", "1: 0", ... one line per variable
        listed = _fields(self._ask("dsv"))
        wrong = {index: listed.get(str(index)) for index, value in expected.items()
                 if listed.get(str(index)) != str(value)}
        if wrong:
            self.report_error(f"sequencer variables differ from the upload: read {wrong}, "
                              f"expected {expected}")
            return False
        return True

    def get_readout_time(self) -> float | None:
        """Readout time for the current settings."""
        return self._ask_number("rsrt")  # "1.949183"

    def get_exposure_time(self) -> float | None:
        """Exposure time."""
        return self._ask_number("se")  # "0.000000"

    def set_exposure_time(self, exposure_ms: float) -> bool:
        """Set the exposure time."""
        return self._send_command(f"se {exposure_ms:g}")

    def get_waiting_time(self) -> float | None:
        """Waiting time between frames."""
        return self._ask_number("sw")  # "0.000000"

    def set_waiting_time(self, waiting_ms: float) -> bool:
        """Set the waiting time between frames."""
        return self._send_command(f"sw {waiting_ms:g}")

    def get_framerate_nominal(self) -> float | None:
        """Frame rate in Hz the current settings give with the internal trigger.

        The frame-transfer CCD exposes the next frame while it reads out the last, so the
        period is the longer of the readout and the exposure plus waiting time.
        """
        exposure, waiting = self.get_exposure_time(), self.get_waiting_time()
        readout = self.get_readout_time()
        if exposure is None or waiting is None or readout is None:
            return None
        period_ms = max(readout, exposure + waiting)
        return MS_PER_S / period_ms if period_ms > 0 else None

    def get_trigger_mode(self) -> TriggerMode | None:
        """Trigger mode."""
        lines = self._ask("stm")  # "0 1": mode, images per trigger
        try:
            return None if lines is None else TriggerMode(int(lines[0].split()[0]))
        except (IndexError, ValueError):
            self.report_error(f"unexpected trigger mode reply {lines!r}")
            return None

    def set_trigger_mode(self, mode: TriggerMode, images_per_trigger: int = 1) -> bool:
        """Set the trigger mode."""
        return self._send_command(f"stm {int(mode)} {images_per_trigger:d}")

    def get_shutter_mode(self) -> ShutterMode | None:
        """Shutter mode."""
        value = self._ask_number("ssm")  # "-2"
        try:
            return None if value is None else ShutterMode(int(value))
        except ValueError:
            self.report_error(f"unexpected shutter mode {value}")
            return None

    def set_shutter_mode(self, mode: ShutterMode) -> bool:
        """Set the shutter mode."""
        return self._send_command(f"ssm {int(mode)}")

    # Acquisition

    def is_acquiring(self) -> bool | None:
        """True while the camera reads out, None if its status is unreadable.

        Any state but idle counts as reading out, so callers stop the readout when in doubt.
        """
        # ss: "St: blank (0, 0.00000)" while idle
        state = _fields(self._ask("ss")).get("St", "").split(" ", 1)[0]
        if not state:
            self.report_error("no state in the camera's status")
            return None
        return state != IDLE_STATE

    def start(self) -> bool:
        """Start a continuous readout; the grabber takes the frames."""
        return self._send_command(START_COMMAND)

    def abort(self) -> bool:
        """Stop the readout, as the SDK does: no more images, then abort."""
        return all([self._send_command("re 0"), self._send_command("abort")])

    # Gains

    def get_em_gain(self) -> int | None:
        """Calibrated EM gain; the minimum while the raw gain register is 0.

        The raw register is read first because the camera refuses calibrated gain queries on a
        warm CCD.
        """
        raw = self._ask_number("rb 4")  # "4: 0 (25.609 V)"
        if raw is None:
            return None
        if int(raw) == 0:
            return EM_GAIN_MINIMUM
        # seg: "emgain: 1.0, 1.0, 1.0, 1.0" (warm, 2026-12-04; not yet seen above 1)
        gain = self._ask_number("seg")
        return None if gain is None else round(gain)

    def set_em_gain(self, gain: int) -> bool:
        """Set the calibrated EM gain; the minimum zeroes the raw register instead.

        Refused above em_gain_limit, and above the minimum while the CCD is warmer than
        em_gain_max_ccd_temp unless em_gain_requires_cold is False. The minimum is always
        allowed: the raw register takes 0 warm or cold, where the calibrated command fails warm.
        """
        if gain <= EM_GAIN_MINIMUM:
            return self._send_command("sb 4 0")  # "4: 0 (25.609 V)"
        if gain > self.em_gain_limit:
            self.report_error(f"EM gain {gain} is above the limit {self.em_gain_limit}")
            return False
        if self.em_gain_requires_cold and not self._cold_enough_for_em_gain(gain):
            return False
        # seg <gain>: the camera answers ERROR outside its calibration range (-80 to -30 C)
        return self._send_command(f"seg {gain:d}")

    def _cold_enough_for_em_gain(self, gain: int) -> bool:
        ccd_temp = self.get_temperature(Temperature.CCD)
        if ccd_temp is not None and ccd_temp <= self.em_gain_max_ccd_temp:
            return True
        self.report_error(f"EM gain {gain} refused: CCD temperature {ccd_temp} C is above "
                          f"{self.em_gain_max_ccd_temp} C (set em_gain_requires_cold to "
                          "False to allow it)")
        return False

    def get_analog_gain(self) -> int | None:
        """Analog gain."""
        value = self._ask_number("cdsgain")  # "Gain 1: 1"
        return None if value is None else int(value)

    def set_analog_gain(self, gain: int) -> bool:
        """Set the analog gain."""
        return self._send_command(f"cdsgain {gain:d}")  # announced by the camera's ld 1

    def get_analog_offset(self) -> int | None:
        """Analog offset."""
        value = self._ask_number("cdsoffset")  # "CDS offset: 5800"
        return None if value is None else int(value)

    def set_analog_offset(self, offset: int) -> bool:
        """Set the analog offset."""
        return self._send_command(f"cdsoffset {offset:d}")  # announced by the camera's ld 1

    # Telemetry

    def get_atomic_value(self, item: str = "") -> float | int | None:
        """Return one telemetry value: a component's temperature ('ccd_temp') or 'em_gain'."""
        if item == "em_gain":
            return self.get_em_gain()
        component = item.removesuffix("_temp").upper()
        if item.endswith("_temp") and component in Temperature.__members__:
            return self.get_temperature(Temperature[component])
        self.report_error(f"Unknown item '{item}'")
        return None


def _fields(lines: list[str] | None) -> dict[str, str]:
    """Return a reply's 'key: value' lines as a mapping; other lines are left out."""
    pairs = (line.split(":", 1) for line in lines or () if ":" in line)
    return {key.strip(): value.strip() for key, value in pairs}
