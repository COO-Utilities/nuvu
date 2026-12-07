"""Driver for a Nuvu HNü camera over Camera Link serial, without the Nuvu SDK.

The camera is controlled with its own command shell through the EDT grabber's serial line,
while another program (edttake) takes the images. The method names, units and guards follow
nuvu.NuvuCamera, so a daemon can use either; this one never reads images.

Times are in milliseconds and temperatures in Celsius.
"""
from __future__ import annotations

import subprocess
import tomllib
from collections.abc import Callable, Mapping
from enum import Enum, IntEnum
from pathlib import Path
from typing import Any, Final

from hardware_device_base import HardwareSensorBase

from .link import (
    DEFAULT_LIBRARY,
    LOCK_DIRECTORY,
    ChannelLock,
    PdvSerialPort,
    SerialLink,
    SerialPort,
)
from .protocol import ProtocolError, Reply
from .table import CommandTable, load_table

DEFAULT_LOGFILE: Final = __name__.rsplit(".", 1)[-1]
DEFAULT_INITCAM: Final = "/opt/EDTpdv/initcam"
# Nuvu's preferred readout mode, valid on every camera (SDK examples)
DEFAULT_READOUT_MODE: Final = 1
DEFAULT_TIMEOUT_S: Final = 2.0
# Loading a readout mode reprograms the sequencer; the SDK's took about 0.5 s
READOUT_MODE_TIMEOUT_S: Final = 10.0
INITCAM_TIMEOUT_S: Final = 30.0
# echo 0 answers without a checksum, so its reply is only waited for
ECHO_WAIT_S: Final = 0.5
# Nuvu: stay below 1000 unless photon counting (HNü manual 4.3)
EM_GAIN_LIMIT: Final = 1000
# Calibrated EM gain range the SDK reported for this camera (2026-12-04)
EM_GAIN_RANGE: Final = (1, 5000)
EM_GAIN_MINIMUM: Final = EM_GAIN_RANGE[0]
# Raw EM gain register value that multiplies nothing; valid at any temperature
EM_GAIN_RAW_OFF: Final = 0
# Warmest CCD temperature at which the camera accepts calibrated EM gain (its reply to ld)
EM_GAIN_MAX_CCD_TEMP: Final = -30.0
# Below this the detector must not warm up on its own (HNü manual)
SAFE_SHUTDOWN_TEMP: Final = -60.0
# The SDK's warm-up target on this camera
WARMUP_TARGET_TEMP: Final = -55.0
# The camera's state word in ss while it is not reading out
IDLE_STATES: Final = frozenset({"blank"})
MS_PER_S: Final = 1000.0

CONFIG_KEYS: Final[Mapping[str, Mapping[str, tuple[str, tuple[type, ...]]]]] = {
    "camera": {
        "serial_number": ("expected_serial", (str,)),
        "board": ("board", (int,)),
        "channel": ("channel", (int,)),
        "readout_mode": ("readout_mode", (int,)),
    },
    "serial": {
        "library": ("library", (str,)),
        "edt_config": ("edt_config", (str,)),
        "initcam": ("initcam", (str,)),
        "timeout_s": ("timeout_s", (int, float)),
    },
    "em_gain": {
        "limit": ("em_gain_limit", (int,)),
        "requires_cold": ("em_gain_requires_cold", (bool,)),
        "max_ccd_temp": ("em_gain_max_ccd_temp", (int, float)),
    },
    "temperature": {
        "safe_shutdown": ("safe_shutdown_temp", (int, float)),
        "warmup_target": ("warmup_target_temp", (int, float)),
    },
}


class Temperature(IntEnum):
    """Camera components, in the order the status reply lists their temperatures."""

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


class VersionType(Enum):
    """Versions the camera reports, by the label of their line in its version reply."""

    FIRMWARE = "Firmware version"
    FPGA = "FPGA version"
    HARDWARE = "Hardware version"
    POWER_SUPPLY = "Power supply version"


PortFactory = Callable[[int, int], SerialPort]


class NuvuSerialCamera(HardwareSensorBase):
    """A Nuvu HNü camera controlled over Camera Link serial; another program takes images."""
    # pylint: disable=too-many-instance-attributes, too-many-public-methods

    def __init__(self, log: bool = True,  # pylint: disable=too-many-arguments,too-many-locals
                 logfile: str = DEFAULT_LOGFILE, *,
                 expected_serial: str | None = None, board: int = 0, channel: int = 0,
                 readout_mode: int = DEFAULT_READOUT_MODE, library: str = DEFAULT_LIBRARY,
                 edt_config: str | None = None, initcam: str = DEFAULT_INITCAM,
                 timeout_s: float = DEFAULT_TIMEOUT_S, em_gain_limit: int = EM_GAIN_LIMIT,
                 em_gain_requires_cold: bool = True,
                 em_gain_max_ccd_temp: float = EM_GAIN_MAX_CCD_TEMP,
                 safe_shutdown_temp: float = SAFE_SHUTDOWN_TEMP,
                 warmup_target_temp: float = WARMUP_TARGET_TEMP,
                 port_factory: PortFactory | None = None,
                 lock_directory: Path = LOCK_DIRECTORY) -> None:
        """Set up the driver; nothing is sent until connect().

        :param expected_serial: serial number connect() requires; any camera if None
        :param board: EDT board index
        :param channel: Camera Link channel on the board
        :param readout_mode: readout mode connect() loads
        :param library: libpdv path
        :param edt_config: EDT config file initcam loads before the serial line opens; None
            keeps the board as it is
        :param timeout_s: reply timeout for ordinary commands
        :param em_gain_limit: highest calibrated EM gain set_em_gain() accepts
        :param em_gain_requires_cold: refuse EM gain above its minimum on a warm CCD
        :param em_gain_max_ccd_temp: warmest CCD temperature in C that counts as cold
        :param safe_shutdown_temp: CCD temperature in C from which the camera may be powered off
        :param warmup_target_temp: target prepare_shutdown() sets
        :param port_factory: opens the serial line for (board, channel); libpdv by default
        :param lock_directory: where the channel lock lives
        """
        super().__init__(log, logfile)
        self.expected_serial = expected_serial
        self.board = board
        self.channel = channel
        self.readout_mode = readout_mode
        self.library = library
        self.edt_config = edt_config
        self.initcam = initcam
        self.timeout_s = timeout_s
        self.em_gain_limit = em_gain_limit
        self._em_gain_requires_cold = True
        self.em_gain_requires_cold = em_gain_requires_cold
        self.em_gain_max_ccd_temp = em_gain_max_ccd_temp
        self.safe_shutdown_temp = safe_shutdown_temp
        self.warmup_target_temp = warmup_target_temp
        self.table: CommandTable = load_table()
        self._port_factory = port_factory or self._open_pdv
        self._channel_lock = ChannelLock(board, channel, lock_directory)
        self._link: SerialLink | None = None
        self._last_reply: Reply | None = None
        self.serial_number: str | None = None
        self.model: str | None = None
        self._versions: dict[str, str] = {}
        self._configuration: dict[str, str] = {}
        self._loaded_mode: int | None = None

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

    @classmethod
    def from_config(cls, path: str | Path, log: bool = True, logfile: str = DEFAULT_LOGFILE,
                    **overrides: Any) -> NuvuSerialCamera:
        """Create a driver from a TOML config file (see configs/serial_example.toml).

        :raises OSError: if the file cannot be read
        :raises ValueError: if it is not valid TOML, or has an unknown key or a wrong type
        """
        with Path(path).open("rb") as file:
            document = tomllib.load(file)
        return cls.from_settings(document, log, logfile, source=str(path), **overrides)

    @classmethod
    def from_settings(cls, settings: Mapping[str, object], log: bool = True,
                      logfile: str = DEFAULT_LOGFILE, *, source: str = "settings",
                      **overrides: Any) -> NuvuSerialCamera:
        """Create a driver from settings shaped like CONFIG_KEYS, e.g. a daemon config section.

        :param overrides: constructor arguments that are not settings, e.g. port_factory
        :raises ValueError: on an unknown section or key, or a wrong type
        """
        return cls(log, logfile, **_config_arguments(settings, source), **overrides)

    # Connection

    def connect(self) -> None:  # pylint: disable=arguments-differ
        """Take the channel lock, set up the board, open the serial line and check the camera.

        Writes nothing that changes the camera's temperature. Loads the configured readout
        mode, stopping a running acquisition first. On any failure the driver stays
        disconnected and releases the channel.
        """
        if self.is_connected():
            self.report_warning("Already connected")
            return
        try:
            self._channel_lock.acquire()
            self._run_initcam()
            self._link = SerialLink(self._port_factory(self.board, self.channel))
        except (OSError, RuntimeError) as error:
            self._release(f"Connect failed: {error}")
            return
        self._set_connected(True)
        if not self._identify():
            self._release("Connect failed: see the errors above")
            return
        self.report_info(f"Connected to {self.model} {self.serial_number}")

    def _identify(self) -> bool:
        """Turn off echo, read the camera's identity and configuration, load the readout mode."""
        self._send_unchecked(self.table.commands["echo_off"])
        version = self._query(self.table.commands["version"])
        if version is None:
            return False
        self._versions = version.fields()
        self.serial_number = self._versions.get("Serial number")
        self.model = self._versions.get("Product number")
        if self.expected_serial is not None and self.serial_number != self.expected_serial:
            self.report_error(f"camera {self.serial_number} is not the expected "
                              f"{self.expected_serial}")
            return False
        configuration = self._query(self.table.commands["configuration"],
                                    timeout_s=READOUT_MODE_TIMEOUT_S)
        if configuration is None:
            return False
        self._configuration = configuration.fields()
        # The camera refuses a readout mode load while it reads out; an unknown state counts
        # as reading out
        if self.is_acquiring() is not False and not self.abort():
            return False
        return self.set_readout_mode(self.readout_mode)

    def disconnect(self) -> None:
        """Abort any acquisition, close the serial line and release the channel.

        This does not warm up the detector; see prepare_shutdown().
        """
        if not self.is_connected():
            self.report_warning("Already disconnected from device")
            return
        if self.is_acquiring() is not False:
            self.abort()
        self._release("Disconnected from camera", error=False)

    def _release(self, message: str, error: bool = True) -> None:
        if self._link is not None:
            self._link.close()
            self._link = None
        self._channel_lock.release()
        self._set_connected(False)
        self.initialized = False
        self._loaded_mode = None
        if error:
            self.report_error(message)
        else:
            self.report_info(message)

    def _run_initcam(self) -> None:
        if self.edt_config is None:
            return
        command = [self.initcam, "-u", str(self.board), "-c", str(self.channel),
                   "-f", self.edt_config]
        try:
            result = subprocess.run(command, capture_output=True, text=True, check=False,
                                    timeout=INITCAM_TIMEOUT_S)
        except subprocess.TimeoutExpired as error:
            raise RuntimeError(f"initcam did not finish in {INITCAM_TIMEOUT_S} s") from error
        if result.returncode != 0:
            raise RuntimeError(f"initcam failed ({result.returncode}): "
                               f"{(result.stderr or result.stdout).strip()[-200:]}")

    def _open_pdv(self, board: int, channel: int) -> SerialPort:
        return PdvSerialPort(board, channel, self.library)

    # Commands

    def _send_command(self, command: str,  # pylint: disable=arguments-differ
                      timeout_s: float | None = None) -> bool:
        """Send command; True if the camera answered OK with a valid checksum."""
        return self._query(command, timeout_s=timeout_s) is not None

    def _read_reply(self) -> str | None:
        """Return the lines of the last reply, joined, or None if there was none."""
        if self._last_reply is None:
            return None
        return "\n".join(self._last_reply.lines)

    def _query(self, command: str, timeout_s: float | None = None) -> Reply | None:
        """Send command and return its reply, or None (reported) if it failed."""
        if self._link is None or not self.is_connected():
            self.report_error("Camera is not connected")
            return None
        try:
            reply = self._link.send(command, timeout_s or self.timeout_s)
        except (OSError, ProtocolError) as error:
            self.report_error(f"{command!r} failed: {error}")
            return None
        self._last_reply = reply
        if not reply.ok:
            self.report_error(f"camera refused {command!r}: {' / '.join(reply.lines)}")
            return None
        self.report_debug(f"{command!r} -> {' / '.join(reply.lines)}")
        return reply

    def _send_unchecked(self, command: str) -> None:
        if self._link is not None:
            self._link.send_unchecked(command, ECHO_WAIT_S)

    def _get(self, name: str) -> Reply | None:
        setting = self.table.setting(name)
        if setting.get is None:
            raise ValueError(f"the table has no command to read {name}")
        return self._query(setting.get)

    def _set(self, name: str, timeout_s: float | None = None, **values: object) -> Reply | None:
        setting = self.table.setting(name)
        if setting.set is None:
            self.report_error(f"{name} cannot be set over serial")
            return None
        return self._query(setting.set.format(**values), timeout_s=timeout_s)

    def _get_number(self, name: str) -> float | None:
        reply = self._get(name)
        return None if reply is None else _read_number(reply, self)

    # Identity

    def get_serial_number(self) -> str | None:
        """Camera serial number, from the version reply read at connect."""
        return self.serial_number

    def get_model(self) -> str | None:
        """Camera product number, e.g. 'HA0128A1VUC000S'."""
        return self.model

    def get_detector_type(self) -> str | None:
        """Detector type, e.g. 'CCD60'."""
        return self._configuration.get("CCDType")

    def get_version(self, version_type: VersionType = VersionType.FIRMWARE) -> str | None:
        """Firmware, FPGA, hardware or power supply version."""
        return self._versions.get(version_type.value)

    # Temperatures

    def get_temperature(self, component: Temperature = Temperature.CCD) -> float | None:
        """Temperature in C of one component, from the camera's status."""
        status = self._query(self.table.commands["status"])
        if status is None:
            return None
        try:
            return float(status.fields()["T"].split(",")[int(component)])
        except (KeyError, IndexError, ValueError):
            self.report_error(f"status reply has no {component.name.lower()} temperature")
            return None

    def get_target_temperature(self) -> float | None:
        """Detector target temperature in C."""
        return self._get_number("target_temperature")

    def set_target_temperature(self, temp_c: float) -> bool:
        """Set the detector target temperature in C; the camera ramps to it."""
        return self._set("target_temperature", value=temp_c) is not None

    def get_safe_shutdown_temperature(self) -> float:
        """Detector temperature in C at or above which the camera may be powered off."""
        return self.safe_shutdown_temp

    def prepare_shutdown(self, blocking: bool = False) -> bool:
        """Stop acquiring, bring EM gain to its minimum, close the shutter, aim at a warm target.

        Returns once the target is set; the caller watches the CCD reach
        get_safe_shutdown_temperature().
        :param blocking: not supported; the camera warms at its own rate
        """
        if blocking:
            raise ValueError("prepare_shutdown cannot block over serial; watch the CCD instead")
        steps = (self.abort, lambda: self.set_em_gain(EM_GAIN_MINIMUM),
                 lambda: self.set_shutter_mode(ShutterMode.CLOSE),
                 lambda: self.set_target_temperature(self.warmup_target_temp))
        results = [step() for step in steps]
        return all(results)

    # Readout

    def get_readout_modes(self) -> list[dict[str, str | int]]:
        """Readout modes numbered from 1, as the camera lists them (mode 0 is its setup)."""
        reply = self._query(self.table.commands["readout_modes"])
        if reply is None:
            return []
        modes: list[dict[str, str | int]] = []
        for number_text, name in reply.fields().items():
            number = int(number_text)
            if number >= 1:
                modes.append(_readout_mode_info(number, name.split()[0]))
        return modes

    def get_readout_mode(self) -> dict[str, str | int] | None:
        """The readout mode this driver last loaded, or None before one is loaded."""
        if self._loaded_mode is None:
            return None
        names = {mode["mode"]: mode for mode in self.get_readout_modes()}
        return names.get(self._loaded_mode)

    def set_readout_mode(self, mode: int) -> bool:
        """Load a readout mode; resets EM gain, analog gain and offset. Not while acquiring."""
        if self._set("readout_mode", timeout_s=READOUT_MODE_TIMEOUT_S, value=mode) is None:
            return False
        self._loaded_mode = mode
        return True

    def get_readout_time(self) -> float | None:
        """Readout time in ms for the current settings."""
        return self._get_number("readout_time")

    def get_exposure_time(self) -> float | None:
        """Exposure time in ms."""
        return self._get_number("exposure_time")

    def set_exposure_time(self, exposure_ms: float) -> bool:
        """Set the exposure time in ms."""
        return self._set("exposure_time", value=exposure_ms) is not None

    def get_waiting_time(self) -> float | None:
        """Waiting time between frames in ms."""
        return self._get_number("waiting_time")

    def set_waiting_time(self, waiting_ms: float) -> bool:
        """Set the waiting time between frames in ms."""
        return self._set("waiting_time", value=waiting_ms) is not None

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

    def get_trigger_mode(self) -> tuple[str, int] | None:
        """Trigger mode name and images per trigger."""
        reply = self._get("trigger_mode")
        if reply is None:
            return None
        try:
            mode, images = (int(part) for part in reply.first().split()[:2])
            return TriggerMode(mode).name, images
        except ValueError:
            self.report_error(f"unexpected trigger mode reply {reply.lines!r}")
            return None

    def set_trigger_mode(self, mode: TriggerMode | str, images_per_trigger: int = 1) -> bool:
        """Set the trigger mode, by member or name, e.g. 'internal' or 'ext_low_high'."""
        member = _to_enum(TriggerMode, mode)
        return self._set("trigger_mode", mode=int(member), images=images_per_trigger) is not None

    def get_shutter_mode(self) -> str | None:
        """Shutter mode name: 'OPEN', 'CLOSE' or 'AUTO'."""
        value = self._get_number("shutter_mode")
        try:
            return None if value is None else ShutterMode(int(value)).name
        except ValueError:
            self.report_error(f"unexpected shutter mode {value}")
            return None

    def set_shutter_mode(self, mode: ShutterMode | str) -> bool:
        """Set the shutter mode: 'open', 'close' or 'auto'."""
        member = _to_enum(ShutterMode, mode)
        return self._set("shutter_mode", value=int(member)) is not None

    def get_binning(self) -> tuple[int, int]:
        """On-chip binning; always 1x1 over serial (see set_binning())."""
        return 1, 1

    def set_binning(self, bin_x: int, bin_y: int) -> bool:
        """Refuse: binning needs sequencer registers only Nuvu documents."""
        self.report_error(f"binning {bin_x}x{bin_y} refused: binning over serial is not "
                          "supported until Nuvu documents its sequencer registers")
        return False

    # Frames

    def get_frame_grabber_buffer_size(self) -> tuple[int, int]:
        """Grabber buffer (width in bytes, height in lines) for the readout at 1x1."""
        return self.table.frame.buffer_bytes_lines

    def get_frame_grabber_data_region(self) -> tuple[int, int, int, int]:
        """Image data inside the grabber buffer as (x offset, y offset, width, height)."""
        return self.table.frame.data_region

    def get_readout_pixel_depth(self) -> int:
        """Bits per pixel the camera sends to the grabber."""
        return self.table.frame.pixel_depth

    def is_serial_only(self) -> bool:
        """Always True: this driver never takes the images."""
        return True

    def is_acquiring(self) -> bool | None:
        """True while the camera reads out, None if its status is unreadable.

        Any state other than idle counts as reading out, so callers that stop an acquisition
        stop it when in doubt.
        """
        status = self._query(self.table.commands["status"])
        if status is None:
            return None
        state = status.fields().get("St", "").split(" ", 1)[0]
        if not state:
            self.report_error(f"status reply has no state: {status.lines!r}")
            return None
        return state not in IDLE_STATES

    def start(self) -> bool:
        """Start a continuous readout; the grabber takes the frames."""
        return self._send_command(self.table.commands["start_continuous"])

    def abort(self) -> bool:
        """Stop the readout."""
        return self._send_command(self.table.commands["abort"])

    # Gains

    def is_em_gain_available(self) -> bool:
        """Always True: the minimum is set through the raw register, valid at any temperature."""
        return True

    def get_em_gain_range(self) -> tuple[int, int]:
        """(min, max) calibrated EM gain."""
        return EM_GAIN_RANGE

    def get_em_gain(self) -> int | None:
        """Calibrated EM gain; the minimum whenever the raw register multiplies nothing.

        Reading the raw register first works on a warm CCD, where the camera refuses
        calibrated gain queries.
        """
        raw = self._get_number("em_gain_raw")
        if raw is None:
            return None
        if int(raw) == EM_GAIN_RAW_OFF:
            return EM_GAIN_MINIMUM
        reply = self._get("em_gain")
        if reply is None:
            return None
        try:
            return round(float(reply.fields()["emgain"].split(",")[0]))
        except (KeyError, ValueError):
            self.report_error(f"unexpected EM gain reply {reply.lines!r}")
            return None

    def set_em_gain(self, gain: int) -> bool:
        """Set the calibrated EM gain; the minimum switches multiplication off instead.

        Refused above em_gain_limit, and above the minimum while the CCD is warmer than
        em_gain_max_ccd_temp unless em_gain_requires_cold is False. The minimum is always
        allowed and works warm or cold.
        """
        if gain <= EM_GAIN_MINIMUM:
            return self._set("em_gain_raw", value=EM_GAIN_RAW_OFF) is not None
        if gain > self.em_gain_limit:
            self.report_error(f"EM gain {gain} is above the limit {self.em_gain_limit}")
            return False
        if self.em_gain_requires_cold and not self._cold_enough_for_em_gain(gain):
            return False
        return self._set("em_gain", value=gain) is not None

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
        return self._get_labelled_int("analog_gain")

    def set_analog_gain(self, gain: int) -> bool:
        """Set the analog gain."""
        return self._set("analog_gain", value=gain) is not None

    def get_analog_offset(self) -> int | None:
        """Analog offset."""
        return self._get_labelled_int("analog_offset")

    def set_analog_offset(self, offset: int) -> bool:
        """Set the analog offset."""
        return self._set("analog_offset", value=offset) is not None

    def _get_labelled_int(self, name: str) -> int | None:
        reply = self._get(name)
        if reply is None:
            return None
        try:
            return int(reply.first().rsplit(":", 1)[1])
        except (IndexError, ValueError):
            self.report_error(f"unexpected {name} reply {reply.lines!r}")
            return None

    # Telemetry

    def get_atomic_value(self, item: str = "") -> float | int | str | None:
        """Return one telemetry value; item is a key of telemetry_items()."""
        getter = self.telemetry_items().get(item)
        if getter is None:
            self.report_error(f"Unknown item '{item}'")
            return None
        return getter()

    def telemetry_items(self) -> dict[str, Callable[[], float | int | str | None]]:
        """Map of item names accepted by get_atomic_value() to getters."""
        items: dict[str, Callable[[], float | int | str | None]] = {
            f"{component.name.lower()}_temp": _temperature_getter(self, component)
            for component in Temperature}
        items.update({"target_temp": self.get_target_temperature,
                      "exposure_time": self.get_exposure_time,
                      "waiting_time": self.get_waiting_time,
                      "readout_time": self.get_readout_time,
                      "em_gain": self.get_em_gain,
                      "analog_gain": self.get_analog_gain,
                      "analog_offset": self.get_analog_offset})
        return items


def _temperature_getter(camera: NuvuSerialCamera,
                        component: Temperature) -> Callable[[], float | None]:
    return lambda: camera.get_temperature(component)


def _read_number(reply: Reply, camera: NuvuSerialCamera) -> float | None:
    """Read a reply's value: '0.000000', '-2', '1: -44.990' or '4: 0 (25.609 V)'."""
    text = reply.first()
    if ":" in text:
        text = text.split(":", 1)[1]
    try:
        return float(text.split()[0])
    except (IndexError, ValueError):
        camera.report_error(f"unexpected reply {reply.lines!r}")
        return None


def _readout_mode_info(number: int, name: str) -> dict[str, str | int]:
    """A readout mode as nuvu.NuvuCamera reports it, from a name such as 'EM_10MHz_5MHz'."""
    parts = name.split("_")
    frequencies = [int(part.removesuffix("MHz")) * 1_000_000 for part in parts[1:3]
                   if part.endswith("MHz") and part.removesuffix("MHz").isdigit()]
    horizontal, vertical = (frequencies + [0, 0])[:2]
    return {"mode": number, "ampli": parts[0], "ampli_name": name,
            "horiz_freq": horizontal, "vert_freq": vertical}


def _config_arguments(document: Mapping[str, object], source: str) -> dict[str, Any]:
    """Constructor arguments from a parsed config, refusing unknown keys and wrong types."""
    arguments: dict[str, Any] = {}
    for section, table in document.items():
        keys = CONFIG_KEYS.get(section)
        if keys is None or not isinstance(table, Mapping):
            raise ValueError(f"{source}: unknown section [{section}]; "
                             f"expected {', '.join(CONFIG_KEYS)}")
        for key, value in table.items():
            if key not in keys:
                raise ValueError(f"{source}: unknown key {section}.{key}; "
                                 f"expected {', '.join(keys)}")
            argument, types = keys[key]
            # bool is an int in Python, so only bool keys may take true or false
            if isinstance(value, bool) != (bool in types) or not isinstance(value, types):
                names = " or ".join(kind.__name__ for kind in types)
                raise ValueError(f"{source}: {section}.{key} must be {names}, got {value!r}")
            arguments[argument] = value
    return arguments


def _to_enum[EnumT: IntEnum](enum_cls: type[EnumT], value: EnumT | int | str) -> EnumT:
    """Accept an enum member, its value or its case-insensitive name."""
    if isinstance(value, str):
        try:
            return enum_cls[value.upper()]
        except KeyError:
            names = ", ".join(member.name.lower() for member in enum_cls)
            raise ValueError(f"unknown {enum_cls.__name__} {value!r}; "
                             f"expected one of {names}") from None
    return enum_cls(value)
