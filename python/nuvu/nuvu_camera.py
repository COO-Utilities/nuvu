"""
nuvu_camera.py

Low-level driver for Nuvu Cameras EMCCD cameras (e.g. HNu 128) built on the
Nuvu SDK (libnuvu) through ctypes.

Units follow the SDK: times are in milliseconds and temperatures in Celsius.
"""
from __future__ import annotations

import ctypes
import os
import tomllib
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path
from typing import TYPE_CHECKING, Any, Final

import numpy as np
from hardware_device_base import HardwareSensorBase

from .errors import NC_SUCCESS, error_name
from .sdk import (
    NC_AUTO_CHANNEL,
    NC_AUTO_UNIT,
    Ampli,
    CameraLinkMode,
    DetectorType,
    Features,
    GrabberUse,
    SerialOnlyArguments,
    ShutterMode,
    Temperature,
    TriggerMode,
    VersionType,
    load_library,
)

if TYPE_CHECKING:
    from ctypes import _SimpleCData

# Extra time (ms) added to exposure + waiting + readout for the read timeout,
# as in the SDK examples.
TIMEOUT_MARGIN_MS: Final = 1000

# Nuvu's preferred readout mode, valid on every camera (SDK examples)
DEFAULT_READOUT_MODE: Final = 1

# Nuvu: stay below 1000 unless photon counting (HNü manual 4.3)
EM_GAIN_LIMIT: Final = 1000

# Warmest CCD temperature at which the SDK accepts calibrated EM gain on this unit
# (-80 to -30 C, measured 2026-11-03)
EM_GAIN_MAX_CCD_TEMP: Final = -30.0

# EDT board buffer size restrictions for serial-only mode. The SDK applies the board's own
# restrictions whatever is passed (known issue 3.7 in the SDK 4.13.0 guide)
EDT_PIXEL_COUNT_MULTIPLE: Final = 8
EDT_WIDTH_MULTIPLE: Final = 2
EDT_HEIGHT_MULTIPLE: Final = 1

DEFAULT_LOGFILE: Final = __name__.rsplit(".", 1)[-1]

# The only way to tell the SDK where to write its own logs (default ~/.nuvu/Logs)
SDK_LOG_DIR_ENV: Final = "NUVU_SDK_LOG_DIR"

# Config file section -> key -> (constructor argument, accepted value types)
CONFIG_KEYS: Final[Mapping[str, Mapping[str, tuple[str, tuple[type, ...]]]]] = {
    "camera": {
        "serial_number": ("expected_serial", (str,)),
        "unit": ("unit", (int,)),
        "channel": ("channel", (int,)),
        "nbr_buffers": ("nbr_buffers", (int,)),
    },
    "em_gain": {
        "limit": ("em_gain_limit", (int,)),
        "allow_raw": ("allow_raw_em_gain", (bool,)),
        "requires_cold": ("em_gain_requires_cold", (bool,)),
        "max_ccd_temp": ("em_gain_max_ccd_temp", (int, float)),
    },
    "sdk": {
        "log_dir": ("sdk_log_dir", (str,)),
    },
}


@dataclass(frozen=True)
class Frame:
    """ One image read from the camera and the images skipped before it. """

    image: np.ndarray
    skipped: int


class NuvuCamera(HardwareSensorBase):
    """ Driver for a Nuvu camera, using the Nuvu SDK. """
    # pylint: disable=too-many-instance-attributes, too-many-public-methods

    def __init__(self, log: bool = True,  # pylint: disable=too-many-arguments
                 logfile: str = DEFAULT_LOGFILE,
                 lib_path: str | None = None, nbr_buffers: int = 4, *,
                 expected_serial: str | None = None,
                 unit: int = NC_AUTO_UNIT, channel: int = NC_AUTO_CHANNEL,
                 em_gain_limit: int = EM_GAIN_LIMIT, allow_raw_em_gain: bool = False,
                 em_gain_requires_cold: bool = True,
                 em_gain_max_ccd_temp: float = EM_GAIN_MAX_CCD_TEMP,
                 sdk_log_dir: str | None = None):
        """ Initialize the camera driver.
        :param log: If True, log to file
        :param logfile: name of log file (defaults to nuvu_camera.log)
        :param lib_path: path to libnuvu.so (defaults to $NUVU_LIB or /opt/NuvuCameras/lib)
        :param nbr_buffers: number of SDK loop buffers for acquisition (4 recommended)
        :param expected_serial: serial number connect() requires; any camera if None
        :param unit: board type (+ board index) connect() uses by default; auto-detect
        :param channel: board channel connect() uses by default; auto-detect
        :param em_gain_limit: highest calibrated EM gain set_em_gain() accepts
        :param allow_raw_em_gain: accept raw (uncalibrated) EM gain in set_em_gain()
        :param em_gain_requires_cold: refuse EM gain above its minimum while the CCD is
            warmer than em_gain_max_ccd_temp
        :param em_gain_max_ccd_temp: warmest CCD temperature in C that counts as cold
        :param sdk_log_dir: folder for the SDK's own logs, created if missing; relative to
            the working directory. None leaves the SDK's default, ~/.nuvu/Logs
        """
        super().__init__(log, logfile)
        self.lib_path = lib_path
        self.nbr_buffers = nbr_buffers
        self._lib: ctypes.CDLL | None = None
        self._cam = ctypes.c_void_p()
        self._last_rc = NC_SUCCESS

        self.expected_serial = expected_serial
        self.unit = unit
        self.channel = channel
        self.serial_number: str | None = None
        self.model: str | None = None
        # recompute the read timeout when exposure, waiting time or readout mode change
        self.auto_timeout = True
        self.em_gain_limit = em_gain_limit
        self.allow_raw_em_gain = allow_raw_em_gain
        self._em_gain_requires_cold = True
        self.em_gain_requires_cold = em_gain_requires_cold
        self.em_gain_max_ccd_temp = em_gain_max_ccd_temp
        self.sdk_log_dir = sdk_log_dir

    @property
    def em_gain_requires_cold(self) -> bool:
        """ True while set_em_gain() refuses EM gain above its minimum on a warm CCD. """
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
                    lib_path: str | None = None) -> NuvuCamera:
        """ Create a driver from a TOML config file (see configs/example.toml).

        Missing keys keep the constructor defaults.
        :raises OSError: if the file cannot be read
        :raises ValueError: if it is not valid TOML, or has an unknown key or a wrong type
        """
        with open(path, "rb") as file:
            document = tomllib.load(file)
        return cls.from_settings(document, log, logfile, lib_path, source=str(path))

    @classmethod
    def from_settings(cls, settings: Mapping[str, object],  # pylint: disable=too-many-arguments
                      log: bool = True, logfile: str = DEFAULT_LOGFILE,
                      lib_path: str | None = None, *, source: str = "settings") -> NuvuCamera:
        """ Create a driver from settings shaped like the config file's sections.

        For settings that are already parsed, such as a section of a daemon's YAML config.
        Missing keys keep the constructor defaults.
        :param source: where the settings came from, named in error messages
        :raises ValueError: on an unknown section or key, or a wrong type
        """
        return cls(log, logfile, lib_path, **_config_arguments(settings, source))

    def connect(self, unit: int | None = None,  # pylint: disable=W0221
                channel: int | None = None) -> None:
        """ Open the camera and select the default readout mode.

        If the serial number is not expected_serial or no readout mode can be selected, the
        camera is closed again and the driver stays disconnected.
        :param unit: board type (+ board index), see sdk.CommType; defaults to self.unit
        :param channel: channel on the board; defaults to self.channel
        """
        unit = self.unit if unit is None else unit
        channel = self.channel if channel is None else channel
        if self.is_connected():
            self.report_warning("Already connected")
            return
        if not self._load_library():
            return
        cam = ctypes.c_void_p()
        rc = self._call("ncCamOpen", unit, channel, self.nbr_buffers, ctypes.byref(cam))
        if rc != NC_SUCCESS:
            self._set_connected(False)
            return
        self._cam = cam
        self.unit = unit
        self.channel = channel
        self._set_connected(True)
        self.serial_number = self.get_serial_number()
        if self.expected_serial is not None and self.serial_number != self.expected_serial:
            self._close_failed_connect(f"camera {self.serial_number} is not the expected "
                                       f"{self.expected_serial}")
            return
        self.model = self.get_model()
        # The SDK opens with no readout mode, and some camera queries then crash it
        if not self._select_default_readout_mode():
            self._close_failed_connect(f"could not select readout mode {DEFAULT_READOUT_MODE}")
            return
        self.report_info(f"Connected to {self.model} {self.serial_number}")

    def _select_default_readout_mode(self) -> bool:
        """ Select DEFAULT_READOUT_MODE, stopping a running acquisition once if it refuses. """
        if self.set_readout_mode(DEFAULT_READOUT_MODE):
            return True
        # The SDK refuses a mode change during an acquisition, and a camera left acquiring
        # must still be reachable so a recovery session can make it safe
        self.report_warning("Readout mode refused; aborting any acquisition and retrying once")
        return self.abort() and self.set_readout_mode(DEFAULT_READOUT_MODE)

    def _close_failed_connect(self, reason: str) -> None:
        """ Close a camera opened by connect() that must not stay open. """
        self.report_error(f"Connect failed: {reason}; closing the camera")
        # ncCamClose directly: disconnect() queries the camera, and queries before a
        # readout mode is selected can crash the SDK
        self._call("ncCamClose", self._cam)
        self._cam = ctypes.c_void_p()
        self._set_connected(False)

    def disconnect(self) -> None:
        """ Abort any acquisition and close the camera.

        This does not warm up the detector; call prepare_shutdown() before
        powering off the camera.
        """
        if not self.is_connected():
            self.report_warning("Already disconnected from device")
            return
        # Abort when the state is unknown (None) too
        if self.is_acquiring() is not False:
            self.abort()
        self._call("ncCamClose", self._cam)
        self._cam = ctypes.c_void_p()
        self._set_connected(False)
        self.initialized = False
        self.report_info("Disconnected from camera")

    def initialize(self, readout_mode: int = DEFAULT_READOUT_MODE) -> bool:  # pylint: disable=W0221
        """ Load a readout mode and set up the read timeout.
        :param readout_mode: readout mode number (1 is the preferred mode, see get_readout_modes())
        :return: True if successful
        """
        if not self.set_readout_mode(readout_mode):
            self.initialized = False
            return False
        self.initialized = True
        self.report_info(f"Initialized with readout mode {readout_mode}: {self.get_readout_mode()}")
        return True

    def get_atomic_value(self, item: str = "") -> float | int | str | None:
        """ Return a single telemetry value.
        :param item: one of the keys of telemetry_items()
        """
        getter = self.telemetry_items().get(item)
        if getter is None:
            self.report_error(f"Unknown item '{item}'")
            return None
        return getter()

    def telemetry_items(self) -> dict[str, Callable[[], float | int | str | None]]:
        """ Map of item names accepted by get_atomic_value() to getters. """
        return {
            "ccd_temp": lambda: self.get_temperature("ccd"),
            "controller_temp": lambda: self.get_temperature("controller"),
            "power_supply_temp": lambda: self.get_temperature("power_supply"),
            "fpga_temp": lambda: self.get_temperature("fpga"),
            "heatsink_temp": lambda: self.get_temperature("heatsink"),
            "target_temp": self.get_target_temperature,
            "exposure_time": self.get_exposure_time,
            "waiting_time": self.get_waiting_time,
            "readout_time": self.get_readout_time,
            "framerate": self.get_framerate,
            "em_gain": lambda: self.get_em_gain() if self.is_em_gain_available() else None,
            "analog_gain": self.get_analog_gain,
            "analog_offset": self.get_analog_offset,
        }

    def _send_command(self, command: str, *args: object,  # pylint: disable=W0221
                      report: bool = True, lock: bool = True) -> bool:
        """ Call SDK function 'command' on the open camera handle.

        Example: self._send_command("ncCamSetExposureTime", 10.0)
        :param command: libnuvu function name; the camera handle is passed as first argument
        :param args: remaining arguments to the function
        :param report: see _call()
        :param lock: see _call()
        :return: True if the SDK returned NC_SUCCESS
        """
        if not self.is_connected():
            self.report_error("Camera is not connected")
            return False
        return self._call(command, self._cam, *args, report=report, lock=lock) == NC_SUCCESS

    def _read_reply(self) -> str | None:
        """ Return the result of the last SDK call, e.g. 'NC_SUCCESS' or 'NC_ERROR_GRAB_TIMEOUT'.

        The SDK returns values through output arguments, so there is no reply
        stream to read; the getters read the output arguments directly.
        """
        return error_name(self._last_rc)

    def _load_library(self) -> bool:
        """ Load libnuvu if not already loaded, with its log folder set up. """
        if not self._prepare_sdk_log_dir():
            return False
        if self._lib is not None:
            return True
        try:
            self._lib = load_library(self.lib_path)
        except OSError as e:
            self.report_error(str(e))
            return False
        return True

    def _prepare_sdk_log_dir(self) -> bool:
        """ Create sdk_log_dir and point the SDK's logs at it, if one is set. """
        if self.sdk_log_dir is None:
            return True
        directory = Path(self.sdk_log_dir).resolve()
        try:
            directory.mkdir(parents=True, exist_ok=True)
        except OSError as e:
            self.report_error(f"Cannot create the SDK log folder {directory}: {e}")
            return False
        # The SDK reads the folder from the environment on every open but never creates it.
        # Under a service that cannot write the home folder, its default makes every open
        # fail with NC_ERROR_FAILED_TO_MAKE_DIR
        os.environ[SDK_LOG_DIR_ENV] = str(directory)
        return True

    def _call(self, name: str, *args: object, report: bool = True, lock: bool = True) -> int:
        """ Call an SDK function and record its return code.
        :param name: libnuvu function name
        :param report: report a non-zero return code as an error
        :param lock: hold self.lock during the call; blocking calls (image reads,
            shutdown warm-up) don't, so telemetry can be polled meanwhile
        :return: SDK return code
        """
        func = getattr(self._lib, name)
        rc: int
        if lock:
            with self.lock:
                rc = func(*args)
        else:
            rc = func(*args)
        self._last_rc = rc
        if rc != NC_SUCCESS and report:
            self.report_error(f"{name} failed: {error_name(rc)} ({rc})", rc)
        else:
            self.report_debug(f"{name} -> {error_name(rc)}")
        return rc

    def _query[Value](self, command: str, *args: object,
                      out: type[_SimpleCData[Value]]) -> Value | None:
        """ Call an SDK getter whose last argument is an output pointer.
        :param out: ctypes type of the output argument, e.g. ctypes.c_int
        :return: the output value, or None on error
        """
        value = out()
        if not self._send_command(command, *args, ctypes.byref(value)):
            return None
        return value.value

    def _query_pair[Value](self, command: str, *args: object,
                           out: type[_SimpleCData[Value]]) -> tuple[Value, Value] | None:
        """ Call an SDK getter whose last two arguments are output pointers of one type. """
        first, second = out(), out()
        if not self._send_command(command, *args, ctypes.byref(first), ctypes.byref(second)):
            return None
        return first.value, second.value

    def _param_available(self, feature: Features, setting: int = 0) -> bool:
        """ True if the camera supports 'feature' in the current readout mode. """
        return self._send_command("ncCamParamAvailable", int(feature), setting, report=False)

    def list_cameras(self) -> list[dict[str, str | int]]:
        """ List the cameras visible to the SDK (does not need a connection). """
        if not self._load_library():
            return []
        ctrl_list = ctypes.c_void_p()
        if self._call("ncControllerListOpen", ctypes.byref(ctrl_list)) != NC_SUCCESS:
            return []
        cameras: list[dict[str, str | int]] = []
        try:
            size = ctypes.c_int()
            self._call("ncControllerListGetSize", ctrl_list, ctypes.byref(size))
            for i in range(size.value):
                serial = ctypes.create_string_buffer(64)
                model = ctypes.create_string_buffer(64)
                interface = ctypes.create_string_buffer(128)
                unit, channel = ctypes.c_int(), ctypes.c_int()
                width, height = ctypes.c_int(), ctypes.c_int()
                self._call("ncControllerListGetSerial", ctrl_list, i, serial, 64)
                self._call("ncControllerListGetModel", ctrl_list, i, model, 64)
                self._call("ncControllerListGetPortUnit", ctrl_list, i, ctypes.byref(unit))
                self._call("ncControllerListGetPortChannel", ctrl_list, i, ctypes.byref(channel))
                self._call("ncControllerListGetPortInterface", ctrl_list, i, interface, 128)
                self._call("ncControllerListGetDetectorSize", ctrl_list, i,
                           ctypes.byref(width), ctypes.byref(height))
                cameras.append({"serial": serial.value.decode(), "model": model.value.decode(),
                                "unit": unit.value, "channel": channel.value,
                                "interface": interface.value.decode(),
                                "width": width.value, "height": height.value})
        finally:
            self._call("ncControllerListFree", ctrl_list)
        return cameras

    def get_serial_number(self) -> str | None:
        """ Camera serial number. """
        buf = ctypes.create_string_buffer(64)
        if not self._send_command("ncCamGetSerialNumber", buf):
            return None
        return buf.value.decode()

    def get_model(self) -> str | None:
        """ Camera model, e.g. 'HNu128'. """
        buf = ctypes.create_string_buffer(64)
        if not self._send_command("ncCamGetModel", buf, 64):
            return None
        return buf.value.decode()

    def get_detector_type(self) -> str | None:
        """ Detector type, e.g. 'CCD60'. """
        value = self._query("ncCamGetDetectorType", out=ctypes.c_int)
        return None if value is None else DetectorType(value).name

    def get_version(self, version_type: VersionType | str = VersionType.FIRMWARE
                    ) -> str | None:
        """ Software, firmware, FPGA or hardware version. """
        version_type = _to_enum(VersionType, version_type)
        buf = ctypes.create_string_buffer(64)
        if not self._send_command("ncCamGetVersion", int(version_type), buf, 64):
            return None
        return buf.value.decode()

    def get_readout_modes(self) -> list[dict[str, str | int]]:
        """ List all readout modes (numbered from 1). """
        count = self._query("ncCamGetNbrReadoutModes", out=ctypes.c_int)
        modes = []
        for number in range(1, (count or 0) + 1):
            mode = self._readout_mode_info("ncCamGetReadoutMode", number)
            if mode is not None:
                modes.append(mode)
        return modes

    def get_readout_mode(self) -> dict[str, str | int] | None:
        """ Current readout mode: number, amplifier and vertical/horizontal frequencies (Hz). """
        return self._readout_mode_info("ncCamGetCurrentReadoutMode")

    def _readout_mode_info(self, command: str, number: int | None = None
                           ) -> dict[str, str | int] | None:
        """ Shared body of get_readout_mode() and get_readout_modes(). """
        mode, ampli = ctypes.c_int(number or 0), ctypes.c_int()
        ampli_str = ctypes.create_string_buffer(64)
        vert, horiz = ctypes.c_int(), ctypes.c_int()
        first = (number,) if number is not None else (ctypes.byref(mode),)
        if not self._send_command(command, *first, ctypes.byref(ampli), ampli_str,
                                  ctypes.byref(vert), ctypes.byref(horiz)):
            return None
        info: dict[str, str | int] = {"mode": mode.value, "ampli": Ampli(ampli.value).name,
                                      "ampli_name": ampli_str.value.decode(),
                                      "vert_freq": vert.value, "horiz_freq": horiz.value}
        return info

    def set_readout_mode(self, mode: int) -> bool:
        """ Load a readout mode.

        This resets EM gain, analog gain/offset, ROI, binning and crop mode, and
        fails while an acquisition is in progress (call abort() first).
        """
        if not self._send_command("ncCamSetReadoutMode", mode):
            return False
        self._update_timeout()
        return True

    def get_readout_time(self) -> float | None:
        """ Readout time in ms for the current settings. """
        return self._query("ncCamGetReadoutTime", out=ctypes.c_double)

    def get_framerate(self) -> float | None:
        """ Measured frame rate in Hz; 0 when not acquiring. """
        return self._query("ncCamGetFramerate", out=ctypes.c_double)

    def get_framerate_nominal(self, camera_request: bool = False) -> float | None:
        """ Frame rate in Hz the current settings give in internal trigger mode. """
        return self._query("ncCamGetFramerateNominal", int(camera_request),
                           out=ctypes.c_double)

    def set_exposure_time(self, exposure_ms: float) -> bool:
        """ Set the exposure time in ms. """
        if not self._send_command("ncCamSetExposureTime", exposure_ms):
            return False
        self._update_timeout()
        return True

    def get_exposure_time(self, camera_request: bool = False) -> float | None:
        """ Exposure time in ms.
        :param camera_request: query the camera instead of the value cached by the SDK
        """
        return self._query("ncCamGetExposureTime", int(camera_request), out=ctypes.c_double)

    def set_waiting_time(self, waiting_ms: float) -> bool:
        """ Set the waiting time between frames in ms. """
        if not self._send_command("ncCamSetWaitingTime", waiting_ms):
            return False
        self._update_timeout()
        return True

    def get_waiting_time(self, camera_request: bool = False) -> float | None:
        """ Waiting time between frames in ms. """
        return self._query("ncCamGetWaitingTime", int(camera_request), out=ctypes.c_double)

    def set_timeout(self, timeout_ms: int) -> bool:
        """ Set the image read timeout in ms and stop updating it automatically. """
        self.auto_timeout = False
        return self._send_command("ncCamSetTimeout", int(timeout_ms))

    def get_timeout(self) -> int | None:
        """ Image read timeout in ms. """
        return self._query("ncCamGetTimeout", out=ctypes.c_int)

    def use_auto_timeout(self) -> bool:
        """ Turn the automatic read timeout back on and apply it now. """
        self.auto_timeout = True
        return self._update_timeout()

    def _update_timeout(self) -> bool:
        """ Set the read timeout to exposure + waiting + readout time + margin. """
        if not self.auto_timeout:
            return False
        exposure, waiting = self.get_exposure_time(), self.get_waiting_time()
        readout = self.get_readout_time()
        if exposure is None or waiting is None or readout is None:
            return False
        return self._send_command("ncCamSetTimeout",
                                  int(exposure + waiting + readout) + TIMEOUT_MARGIN_MS)

    def set_trigger_mode(self, mode: TriggerMode | str, images_per_trigger: int = 1) -> bool:
        """ Set the trigger mode.
        :param mode: sdk.TriggerMode or its name, e.g. 'internal', 'ext_low_high'
        :param images_per_trigger: only used by EXT_HIGH_LOW and EXT_LOW_HIGH
        """
        mode = _to_enum(TriggerMode, mode)
        return self._send_command("ncCamSetTriggerMode", int(mode), images_per_trigger)

    def get_trigger_mode(self, camera_request: bool = False) -> tuple[str, int] | None:
        """ Trigger mode name and images per trigger. """
        value = self._query_pair("ncCamGetTriggerMode", int(camera_request),
                            out=ctypes.c_int)
        return None if value is None else (TriggerMode(value[0]).name, value[1])

    def set_shutter_mode(self, mode: ShutterMode | str) -> bool:
        """ Set the shutter mode: 'open', 'close' or 'auto'. """
        mode = _to_enum(ShutterMode, mode)
        return self._send_command("ncCamSetShutterMode", int(mode))

    def get_shutter_mode(self, camera_request: bool = False) -> str | None:
        """ Shutter mode name. """
        value = self._query("ncCamGetShutterMode", int(camera_request), out=ctypes.c_int)
        return None if value is None else ShutterMode(value).name

    def set_binning(self, bin_x: int, bin_y: int) -> bool:
        """ Set on-chip binning.  Fails while an acquisition is in progress. """
        return self._send_command("ncCamSetBinningMode", bin_x, bin_y)

    def get_binning(self) -> tuple[int, int] | None:
        """ Binning in x and y. """
        return self._query_pair("ncCamGetBinningMode", out=ctypes.c_int)

    def get_size(self) -> tuple[int, int] | None:
        """ Image (width, height) for the current settings, without overscan. """
        return self._query_pair("ncCamGetSize", out=ctypes.c_int)

    def set_serial_only(self, enabled: bool = True) -> bool:
        """ Leave the images to another program on the same grabber channel, or take them back.

        In serial-only mode the SDK still sends every setting, start and abort to the camera
        but receives no images, so don't use the read functions. Set it again after every
        connect().
        """
        if not enabled:
            return self._send_command("ncCamSetSpecialMode", int(GrabberUse.SERIAL_AND_IMAGES),
                                      None)
        arguments = SerialOnlyArguments(grabber_use=GrabberUse.SERIAL_ONLY,
                                        pixel_count_multiple=EDT_PIXEL_COUNT_MULTIPLE,
                                        width_multiple=EDT_WIDTH_MULTIPLE,
                                        height_multiple=EDT_HEIGHT_MULTIPLE)
        return self._send_command("ncCamSetSpecialMode", int(GrabberUse.SERIAL_ONLY),
                                  ctypes.byref(arguments))

    def is_serial_only(self) -> bool | None:
        """ True in serial-only mode, None if the SDK query failed. """
        grabber_use, arguments = ctypes.c_int(), SerialOnlyArguments()
        if not self._send_command("ncCamGetSpecialMode", ctypes.byref(grabber_use),
                                  ctypes.byref(arguments)):
            return None
        return grabber_use.value == GrabberUse.SERIAL_ONLY

    def get_frame_grabber_buffer_size(self) -> tuple[int, int] | None:
        """ Grabber buffer (width in bytes, height in lines) the current settings need. """
        return self._query_pair("ncCamGetFrameGrabberBufferSize", out=ctypes.c_int)

    def get_frame_grabber_data_region(self) -> tuple[int, int, int, int] | None:
        """ Image data inside the grabber buffer as (x offset, y offset, width, height). """
        values = [ctypes.c_int() for _ in range(4)]
        if not self._send_command("ncCamGetFrameGrabberDataRegion",
                                  *(ctypes.byref(value) for value in values)):
            return None
        offset_x, offset_y, width, height = (value.value for value in values)
        return offset_x, offset_y, width, height

    def get_readout_pixel_depth(self) -> int | None:
        """ Bits per pixel the camera sends to the frame grabber in the current readout mode. """
        return self._query("ncCamGetControllerPixelDepth", out=ctypes.c_int)

    def get_readout_tap_count(self) -> int | None:
        """ Number of taps the camera reads out through in the current readout mode. """
        return self._query("ncCamGetControllerReadoutTaps", out=ctypes.c_int)

    def get_camera_link_mode(self) -> str | None:
        """ Camera Link configuration the current readout mode needs, e.g. 'base'. """
        value = self._query("ncCamGetControllerCameraLinkMode", out=ctypes.c_int)
        return None if value is None else CameraLinkMode(value).name.lower()

    def is_em_gain_available(self, calibrated: bool = True) -> bool:
        """ True if the EM gain can be set in the current readout mode.

        The calibrated gain also requires the detector to be within
        get_calibrated_em_gain_temp_range().
        """
        feature = Features.CALIBRATED_EM_GAIN if calibrated else Features.RAW_EM_GAIN
        return self._param_available(feature)

    def set_em_gain(self, gain: int, calibrated: bool = True) -> bool:
        """ Set the EM gain.

        Refused above em_gain_limit, for raw gain unless allow_raw_em_gain is True, and
        above the minimum gain while the CCD is warmer than em_gain_max_ccd_temp unless
        em_gain_requires_cold is False. Setting the minimum is always allowed.

        :param calibrated: if True, gain is the actual multiplication factor; if False,
            it is the raw (uncalibrated) EM gain register value
        """
        if not calibrated and not self.allow_raw_em_gain:
            self.report_error("Raw EM gain is disabled; set allow_raw_em_gain to use it")
            return False
        if calibrated and gain > self.em_gain_limit:
            self.report_error(f"EM gain {gain} is above the limit {self.em_gain_limit}")
            return False
        if self.em_gain_requires_cold and not self._cold_enough_for_em_gain(gain, calibrated):
            return False
        return self._send_command(_em_gain_command("Set", calibrated), int(gain))

    def _cold_enough_for_em_gain(self, gain: int, calibrated: bool) -> bool:
        """ True if gain is the minimum or the CCD is at most em_gain_max_ccd_temp.

        An unreadable gain range or CCD temperature counts as not cold enough.
        """
        gain_range = self.get_em_gain_range(calibrated)
        if gain_range is not None and gain <= gain_range[0]:
            return True
        ccd_temp = self.get_temperature(Temperature.CCD)
        if ccd_temp is not None and ccd_temp <= self.em_gain_max_ccd_temp:
            return True
        self.report_error(f"EM gain {gain} refused: CCD temperature {ccd_temp} C is above "
                          f"{self.em_gain_max_ccd_temp} C (set em_gain_requires_cold to "
                          "False to allow it)")
        return False

    def get_em_gain(self, calibrated: bool = True, camera_request: bool = False
                    ) -> int | None:
        """ EM gain, calibrated or raw. """
        return self._query(_em_gain_command("Get", calibrated), int(camera_request),
                           out=ctypes.c_int)

    def get_em_gain_range(self, calibrated: bool = True) -> tuple[int, int] | None:
        """ (min, max) EM gain, calibrated or raw. """
        return self._query_pair(_em_gain_command("Get", calibrated, "Range"),
                           out=ctypes.c_int)

    def get_calibrated_em_gain_temp_range(self) -> tuple[float, float] | None:
        """ (min, max) detector temperature in C where the calibrated EM gain is valid. """
        return self._query_pair("ncCamGetCalibratedEmGainTempRange",
                           out=ctypes.c_double)

    def set_analog_gain(self, gain: int) -> bool:
        """ Set the analog gain. """
        return self._send_command("ncCamSetAnalogGain", int(gain))

    def get_analog_gain(self, camera_request: bool = False) -> int | None:
        """ Analog gain. """
        return self._query("ncCamGetAnalogGain", int(camera_request), out=ctypes.c_int)

    def get_analog_gain_range(self) -> tuple[int, int] | None:
        """ (min, max) analog gain. """
        return self._query_pair("ncCamGetAnalogGainRange", out=ctypes.c_int)

    def set_analog_offset(self, offset: int) -> bool:
        """ Set the analog offset. """
        return self._send_command("ncCamSetAnalogOffset", int(offset))

    def get_analog_offset(self, camera_request: bool = False) -> int | None:
        """ Analog offset. """
        return self._query("ncCamGetAnalogOffset", int(camera_request), out=ctypes.c_int)

    def get_analog_offset_range(self) -> tuple[int, int] | None:
        """ (min, max) analog offset. """
        return self._query_pair("ncCamGetAnalogOffsetRange", out=ctypes.c_int)

    def get_temperature(self, component: Temperature | str = Temperature.CCD
                        ) -> float | None:
        """ Temperature in C of 'ccd', 'controller', 'power_supply', 'fpga' or 'heatsink'. """
        component = _to_enum(Temperature, component)
        return self._query("ncCamGetComponentTemp", int(component), out=ctypes.c_double)

    def set_target_temperature(self, temp_c: float) -> bool:
        """ Set the detector target temperature in C.  The camera ramps to it at a safe rate. """
        return self._send_command("ncCamSetTargetDetectorTemp", temp_c)

    def get_target_temperature(self, camera_request: bool = False) -> float | None:
        """ Detector target temperature in C. """
        return self._query("ncCamGetTargetDetectorTemp", int(camera_request),
                           out=ctypes.c_double)

    def get_target_temperature_range(self) -> tuple[float, float] | None:
        """ (min, max) detector target temperature in C. """
        return self._query_pair("ncCamGetTargetDetectorTempRange",
                           out=ctypes.c_double)

    def get_safe_shutdown_temperature(self) -> float | None:
        """ Detector temperature in C above which the camera can be powered off.

        None if the query fails or the camera reports no safe shutdown temperature.
        """
        temperature, dont_care = ctypes.c_double(), ctypes.c_int()
        if not self._send_command("ncCamGetSafeShutdownTemperature", ctypes.byref(temperature),
                                  ctypes.byref(dont_care)):
            return None
        return None if dont_care.value else temperature.value

    def prepare_shutdown(self, blocking: bool = True) -> bool:
        """ Warm the detector to a safe temperature, close the shutter, reset the
        EM gain to 1 and stop any acquisition.  Call this before powering off.
        :param blocking: wait until the detector is at a safe temperature
        """
        self.report_info("Preparing camera for shutdown")
        if not self._send_command("ncCamPrepareShutdown", int(blocking), None, lock=False):
            return False
        self.report_info("Camera ready for shutdown" if blocking else "Camera warming up")
        return True

    def start(self, nbr_images: int = 0) -> bool:
        """ Start an acquisition of nbr_images (0 for continuous).  Returns immediately. """
        return self._send_command("ncCamStart", nbr_images)

    def abort(self) -> bool:
        """ Abort the acquisition in progress. """
        return self._send_command("ncCamAbort")

    def is_acquiring(self) -> bool | None:
        """ True if an acquisition is in progress, None if the SDK query failed. """
        value = self._query("ncCamIsAcquiring", out=ctypes.c_int)
        return None if value is None else bool(value)

    def read_image(self, chronological: bool = False) -> np.ndarray | None:
        """ Wait for the next image (up to the timeout) and return a copy as a uint16 array.
        :param chronological: return the oldest unread image instead of the newest,
            so no frames are skipped if the reader falls behind
        """
        if chronological:
            frame = self.read_frame()
            return None if frame is None else frame.image
        return self._read("ncCamRead")

    def read_frame(self) -> Frame | None:
        """ Wait for the oldest unread image (up to the timeout) and return it with the
        number of images the SDK overwrote since the previous read.

        A non-zero skipped count means the reader fell behind the camera. It is the only
        frame-loss signal: the SDK's dropped-image count stays 0 on SDK 4.12.0.
        """
        skipped = ctypes.c_int()
        image = self._read("ncCamReadChronological", ctypes.byref(skipped))
        return None if image is None else Frame(image, skipped.value)

    def _read(self, command: str, *outputs: object) -> np.ndarray | None:
        """ Run an SDK image read and return a copy of the image as a uint16 array. """
        size = self.get_size()
        if size is None:
            return None
        width, height = size
        image = ctypes.POINTER(ctypes.c_uint16)()
        if not self._send_command(command, ctypes.byref(image), *outputs, lock=False):
            return None
        # copy out of the SDK loop buffer, which is reused for later frames
        return np.ctypeslib.as_array(image, shape=(height, width)).copy()

    def acquire(self, nbr_images: int = 1) -> list[np.ndarray]:
        """ Acquire nbr_images and return them.  Stops at the first read error. """
        if not self.start(nbr_images):
            return []
        images = []
        for _ in range(nbr_images):
            image = self.read_image()
            if image is None:
                self.abort()
                break
            images.append(image)
        return images

    def get_nbr_dropped_images(self) -> int | None:
        """ Number of images dropped since the acquisition started.

        Always 0 on SDK 4.12.0 (Nuvu known issue); compare get_framerate() with
        get_framerate_nominal() instead.
        """
        return self._query("ncCamGetNbrDroppedImages", out=ctypes.c_int)

    def flush(self) -> bool:
        """ Discard images waiting in the read queue. """
        return self._send_command("ncCamFlushReadQueues")


def _config_arguments(document: Mapping[str, object], source: str) -> dict[str, Any]:
    """ Constructor arguments from a parsed config, refusing unknown keys and wrong types. """
    arguments: dict[str, Any] = {}
    for section, table in document.items():
        keys = CONFIG_KEYS.get(section)
        if keys is None or not isinstance(table, dict):
            raise ValueError(f"{source}: unknown section [{section}]; "
                             f"expected {', '.join(CONFIG_KEYS)}")
        for key, value in table.items():
            if key not in keys:
                raise ValueError(f"{source}: unknown key {section}.{key}; "
                                 f"expected {', '.join(keys)}")
            argument, types = keys[key]
            # bool is an int in Python, so only bool keys may take true or false
            if isinstance(value, bool) != (bool in types) or not isinstance(value, types):
                names = " or ".join(t.__name__ for t in types)
                raise ValueError(f"{source}: {section}.{key} must be {names}, got {value!r}")
            arguments[argument] = value
    return arguments


def _em_gain_command(action: str, calibrated: bool, suffix: str = "") -> str:
    """ SDK EM gain function name, e.g. ncCamSetCalibratedEmGain. """
    kind = "Calibrated" if calibrated else "Raw"
    return f"ncCam{action}{kind}EmGain{suffix}"


def _to_enum[EnumT: IntEnum](enum_cls: type[EnumT], value: EnumT | int | str) -> EnumT:
    """ Accept an enum member, its value or its (case-insensitive) name. """
    if isinstance(value, str):
        try:
            return enum_cls[value.upper()]
        except KeyError:
            names = ", ".join(m.name.lower() for m in enum_cls)
            raise ValueError(f"Unknown {enum_cls.__name__} '{value}'; "
                             f"expected one of {names}") from None
    return enum_cls(value)
