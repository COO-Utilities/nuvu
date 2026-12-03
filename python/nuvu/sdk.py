"""
sdk.py

ctypes bindings for the Nuvu Cameras SDK (libnuvu), written against SDK 4.12.0.

Only the functions used by the driver are prototyped here; see nc_api.h in the
SDK for the full API.  Any libnuvu function can still be reached through
NuvuCamera._send_command(), but un-prototyped functions get ctypes' default
argument conversion, so pass explicit ctypes values to them.
"""
import contextlib
import ctypes
import ctypes.util
import os
from ctypes import POINTER, c_char_p, c_double, c_int, c_uint16, c_void_p
from enum import IntEnum

NC_AUTO_DETECT = 0x0000ffff
NC_AUTO_CHANNEL = NC_AUTO_DETECT
NC_AUTO_UNIT = 0x6fffffff

# Where the Nuvu installer puts the library; NUVU_LIB overrides.
DEFAULT_LIB_PATHS = [
    "/opt/NuvuCameras/lib/libnuvu.so",
    "/opt/NuvuCameras/lib/libnuvu.so.4",
]


class Ampli(IntEnum):
    """Amplifier type of a readout mode."""
    NOTHING = 0
    EM = 1
    CONV = 2


class CommType(IntEnum):
    """Board types usable as the 'unit' argument of ncCamOpen."""
    EDT_CL = 0x00000000
    PT_GIGE = 0x00010000
    MIL_CL = 0x00020000
    SAPERA_CL = 0x00030000
    VIRTUAL = 0x7fff0000


class DetectorType(IntEnum):
    """Detector models."""
    CCD60 = 0
    CCD97 = 1
    CCD201_20 = 2
    CCD207_00 = 3
    CCD207_10 = 4
    CCD207_40 = 5
    CCD220 = 6
    S10200_02_01 = 7
    S10202_16_01 = 8
    UNKNOWN_CCD = 9


class Features(IntEnum):
    """Camera parameters, as used by ncCamParamAvailable."""
    UNKNOWN_FEATURE = 0
    EXPOSURE = 1
    WAITING_TIME = 2
    TRIGGER_MODE = 3
    SHUTTER_MODE = 4
    SHUTTER_POLARITY = 5
    EXTERNAL_SHUTTER = 6
    EXTERNAL_SHUTTER_MODE = 7
    EXTERNAL_SHUTTER_DELAY = 8
    FIRE_POLARITY = 9
    MINIMUM_PULSE_WIDTH = 10
    ARM_POLARITY = 11
    CALIBRATED_EM_GAIN = 12
    RAW_EM_GAIN = 13
    ANALOG_GAIN = 14
    ANALOG_OFFSET = 15
    TARGET_DETECTOR_TEMP = 16
    DETECTOR_TEMP = 17
    CTRL_TIMESTAMP = 18
    GPS_PRESENT = 19
    GPS_LOCKED = 20
    BINNING_X = 21
    BINNING_Y = 22
    ROI = 23
    CROP_MODE_X = 24
    CROP_MODE_Y = 25
    ACTIVE_REGION = 26
    MULTIPLE_ROI = 27


class Temperature(IntEnum):
    """Components whose temperature can be read (NcTemperatureType)."""
    CCD = 0
    CONTROLLER = 1
    POWER_SUPPLY = 2
    FPGA = 3
    HEATSINK = 4


class ShutterMode(IntEnum):
    """Shutter modes."""
    NOT_SET = 0
    OPEN = 1
    CLOSE = 2
    AUTO = 3


class TriggerMode(IntEnum):
    """Trigger modes.  The *_EXP and CONT_* modes are HNu only."""
    CONT_HIGH_LOW = -3
    EXT_HIGH_LOW_EXP = -2
    EXT_HIGH_LOW = -1
    INTERNAL = 0
    EXT_LOW_HIGH = 1
    EXT_LOW_HIGH_EXP = 2
    CONT_LOW_HIGH = 3


class VersionType(IntEnum):
    """Version numbers that can be queried."""
    SOFTWARE = 0
    FIRMWARE = 1
    FPGA = 2
    HARDWARE = 3


class GrabberUse(IntEnum):
    """What the SDK uses the frame grabber for (NcSpecialMode, set by ncCamSetSpecialMode)."""
    SERIAL_AND_IMAGES = 0
    # Another program on the same grabber channel takes the images
    SERIAL_ONLY = 1


class CameraLinkMode(IntEnum):
    """Camera Link configurations, as ncCamGetControllerCameraLinkMode reports them."""
    # 16-bit pixels, single tap
    DEFAULT = 0
    BASE = 24
    MEDIUM = 48
    FULL = 64
    FULL_EX = 72
    EXTENDED = 80


# A ctypes struct is a data layout with no methods of its own
class SerialOnlyArguments(ctypes.Structure):  # pylint: disable=too-few-public-methods
    """NcSpecialModeArguments for SERIAL_ONLY: the external grabber's buffer size restrictions.

    The buffer's pixel count, line length in pixels and number of lines must be multiples of
    these.
    """
    _fields_ = [("grabber_use", c_int),
                ("pixel_count_multiple", c_int),
                ("width_multiple", c_int),
                ("height_multiple", c_int)]


_INT_P = POINTER(c_int)
_DBL_P = POINTER(c_double)

# argtypes for each prototyped function; every function returns an int error code.
PROTOTYPES = {
    # controller listing
    "ncControllerListOpen": [POINTER(c_void_p)],
    "ncControllerListFree": [c_void_p],
    "ncControllerListGetSize": [c_void_p, _INT_P],
    "ncControllerListGetSerial": [c_void_p, c_int, c_char_p, c_int],
    "ncControllerListGetModel": [c_void_p, c_int, c_char_p, c_int],
    "ncControllerListGetPortUnit": [c_void_p, c_int, _INT_P],
    "ncControllerListGetPortChannel": [c_void_p, c_int, _INT_P],
    "ncControllerListGetPortInterface": [c_void_p, c_int, c_char_p, c_int],
    "ncControllerListGetDetectorSize": [c_void_p, c_int, _INT_P, _INT_P],
    # open / close
    "ncCamOpen": [c_int, c_int, c_int, POINTER(c_void_p)],
    "ncCamClose": [c_void_p],
    "ncCamPrepareShutdown": [c_void_p, c_int, c_void_p],
    "ncCamGetSafeShutdownTemperature": [c_void_p, _DBL_P, _INT_P],
    # acquisition
    "ncCamStart": [c_void_p, c_int],
    "ncCamAbort": [c_void_p],
    "ncCamIsAcquiring": [c_void_p, _INT_P],
    "ncCamRead": [c_void_p, POINTER(POINTER(c_uint16))],
    "ncCamReadChronological": [c_void_p, POINTER(POINTER(c_uint16)), _INT_P],
    "ncCamFlushReadQueues": [c_void_p],
    "ncCamGetOverrun": [c_void_p, _INT_P],
    "ncCamGetNbrDroppedImages": [c_void_p, _INT_P],
    "ncCamGetNbrTimeout": [c_void_p, _INT_P],
    "ncCamNbrImagesAcquired": [c_void_p, _INT_P],
    "ncCamSetTimeout": [c_void_p, c_int],
    "ncCamGetTimeout": [c_void_p, _INT_P],
    "ncCamGetSize": [c_void_p, _INT_P, _INT_P],
    "ncCamGetMaxSize": [c_void_p, _INT_P, _INT_P],
    # external image acquisition
    "ncCamSetSpecialMode": [c_void_p, c_int, POINTER(SerialOnlyArguments)],
    "ncCamGetSpecialMode": [c_void_p, _INT_P, POINTER(SerialOnlyArguments)],
    "ncCamGetFrameGrabberBufferSize": [c_void_p, _INT_P, _INT_P],
    "ncCamGetFrameGrabberDataRegion": [c_void_p, _INT_P, _INT_P, _INT_P, _INT_P],
    "ncCamGetControllerPixelDepth": [c_void_p, _INT_P],
    "ncCamGetControllerReadoutTaps": [c_void_p, _INT_P],
    "ncCamGetControllerCameraLinkMode": [c_void_p, _INT_P],
    # readout modes and timing
    "ncCamSetReadoutMode": [c_void_p, c_int],
    "ncCamGetCurrentReadoutMode": [c_void_p, _INT_P, _INT_P, c_char_p, _INT_P, _INT_P],
    "ncCamGetReadoutMode": [c_void_p, c_int, _INT_P, c_char_p, _INT_P, _INT_P],
    "ncCamGetNbrReadoutModes": [c_void_p, _INT_P],
    "ncCamGetFramerate": [c_void_p, _DBL_P],
    "ncCamGetFramerateNominal": [c_void_p, c_int, _DBL_P],
    "ncCamGetReadoutTime": [c_void_p, _DBL_P],
    "ncCamSetExposureTime": [c_void_p, c_double],
    "ncCamGetExposureTime": [c_void_p, c_int, _DBL_P],
    "ncCamSetWaitingTime": [c_void_p, c_double],
    "ncCamGetWaitingTime": [c_void_p, c_int, _DBL_P],
    "ncCamSetTriggerMode": [c_void_p, c_int, c_int],
    "ncCamGetTriggerMode": [c_void_p, c_int, _INT_P, _INT_P],
    "ncCamSetShutterMode": [c_void_p, c_int],
    "ncCamGetShutterMode": [c_void_p, c_int, _INT_P],
    "ncCamSetBinningMode": [c_void_p, c_int, c_int],
    "ncCamGetBinningMode": [c_void_p, _INT_P, _INT_P],
    # gains and offsets
    "ncCamParamAvailable": [c_void_p, c_int, c_int],
    "ncCamSetCalibratedEmGain": [c_void_p, c_int],
    "ncCamGetCalibratedEmGain": [c_void_p, c_int, _INT_P],
    "ncCamGetCalibratedEmGainRange": [c_void_p, _INT_P, _INT_P],
    "ncCamGetCalibratedEmGainTempRange": [c_void_p, _DBL_P, _DBL_P],
    "ncCamSetRawEmGain": [c_void_p, c_int],
    "ncCamGetRawEmGain": [c_void_p, c_int, _INT_P],
    "ncCamGetRawEmGainRange": [c_void_p, _INT_P, _INT_P],
    "ncCamSetAnalogGain": [c_void_p, c_int],
    "ncCamGetAnalogGain": [c_void_p, c_int, _INT_P],
    "ncCamGetAnalogGainRange": [c_void_p, _INT_P, _INT_P],
    "ncCamSetAnalogOffset": [c_void_p, c_int],
    "ncCamGetAnalogOffset": [c_void_p, c_int, _INT_P],
    "ncCamGetAnalogOffsetRange": [c_void_p, _INT_P, _INT_P],
    # temperatures
    "ncCamSetTargetDetectorTemp": [c_void_p, c_double],
    "ncCamGetTargetDetectorTemp": [c_void_p, c_int, _DBL_P],
    "ncCamGetTargetDetectorTempRange": [c_void_p, _DBL_P, _DBL_P],
    "ncCamGetDetectorTemp": [c_void_p, _DBL_P],
    "ncCamGetComponentTemp": [c_void_p, c_int, _DBL_P],
    # identification
    "ncCamGetSerialNumber": [c_void_p, c_char_p],
    "ncCamGetModel": [c_void_p, c_char_p, c_int],
    "ncCamGetDetectorType": [c_void_p, _INT_P],
    "ncCamGetVersion": [c_void_p, c_int, c_char_p, c_int],
}


def load_library(path: str | None = None) -> ctypes.CDLL:
    """Load libnuvu and attach prototypes.

    :param str path: explicit library path.  If None, try $NUVU_LIB, the default
        install location (/opt/NuvuCameras/lib) and then the system library path.
    :raises OSError: if the library cannot be found or loaded.
    """
    # libnuvu's static libstdc++ can't format or parse numbers if a system libstdc++ was
    # loaded first, so every camera reply fails its checksum (NC_ERROR_COM_CSUM_SENT)
    if _is_mapped("libstdc++.so") and not _is_mapped("libnuvu.so"):
        raise OSError("libnuvu must be loaded before libstdc++, which numpy loads: import "
                      "nuvu before numpy, or set LD_PRELOAD to the libnuvu.so path")
    candidates: list[str | None]
    if path:
        candidates = [path]
    else:
        candidates = [os.environ.get("NUVU_LIB"), *DEFAULT_LIB_PATHS,
                      ctypes.util.find_library("nuvu")]
    errors = []
    for candidate in filter(None, candidates):
        try:
            # The SDK plugins (nc_grab_edt.so) need libnuvu's own symbols
            lib = ctypes.CDLL(candidate, mode=ctypes.RTLD_GLOBAL)
            break
        except OSError as e:
            errors.append(f"{candidate}: {e}")
    else:
        raise OSError("Could not load libnuvu. Tried: " + "; ".join(errors or ["(no candidates)"]))

    for name, argtypes in PROTOTYPES.items():
        func = getattr(lib, name, None)
        if func is not None:
            func.argtypes = argtypes
            func.restype = c_int
    return lib


def preload_library() -> None:
    """Load libnuvu if it is installed; NuvuCamera reports a missing one on connect."""
    with contextlib.suppress(OSError):
        load_library()


def _is_mapped(name: str) -> bool:
    try:
        with open("/proc/self/maps", encoding="utf-8") as maps:
            return any(name in line for line in maps)
    except OSError:
        return False
