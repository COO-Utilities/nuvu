"""Test NuvuCamera against a fake libnuvu."""
import ctypes
import os
from pathlib import Path

import numpy as np
import pytest

from nuvu import NuvuCamera
from nuvu.errors import NC_SUCCESS
from nuvu.nuvu_camera import SDK_LOG_DIR_ENV
from nuvu.sdk import PROTOTYPES, CameraLinkMode

NC_ERROR_CAM_NO_FEATURE = 107
NC_ERROR_GRAB_TIMEOUT = 214
EXAMPLE_CONFIG = Path(__file__).resolve().parents[2] / "configs" / "example.toml"


def _set(ref, value):
    """Write value through a ctypes.byref() output argument."""
    ref._obj.value = value  # pylint: disable=protected-access


def _check_prototype(name, args):
    """Convert args as ctypes would under the real prototype, so a mismatch fails the test."""
    argtypes = PROTOTYPES[name]
    assert len(args) == len(argtypes), f"{name} takes {len(argtypes)} arguments"
    for argtype, arg in zip(argtypes, args):
        argtype.from_param(arg)


class FakeLib:
    """Minimal stand-in for libnuvu: records calls and fills output arguments."""
    # pylint: disable=invalid-name, missing-function-docstring, unused-argument
    # pylint: disable=too-many-arguments, too-many-positional-arguments

    def __init__(self, width=128, height=128):
        self.calls = []
        self.width, self.height = width, height
        self.state = {"exposure": 0.0, "waiting": 0.0, "readout": 5.0, "timeout": 0,
                      "acquiring": 0, "calibrated_em": True, "frame": 0, "skipped": 0,
                      "safe_temp": -60.0, "dont_care": 0, "ccd_temp": -60.0,
                      "grabber_use": 0, "restrictions": None}
        self.fail = {}

    def __getattr__(self, name):
        method = getattr(type(self), "_" + name, None)
        if method is None:
            raise AttributeError(name)

        def call(*args):
            _check_prototype(name, args)
            self.calls.append((name, args))
            if name in self.fail:
                return self.fail[name]
            return method(self, *args)
        return call

    def names(self):
        return [c[0] for c in self.calls]

    def _ncCamOpen(self, unit, channel, nbuf, cam_ref):
        _set(cam_ref, 0x1234)
        return NC_SUCCESS

    def _ncCamClose(self, cam):
        return NC_SUCCESS

    def _ncCamGetSerialNumber(self, cam, buf):
        buf.value = b"SN06283454"
        return NC_SUCCESS

    def _ncCamGetModel(self, cam, buf, size):
        buf.value = b"HNu128"
        return NC_SUCCESS

    def _ncCamSetReadoutMode(self, cam, mode):
        return NC_SUCCESS

    def _ncCamGetCurrentReadoutMode(self, cam, mode, ampli, ampli_str, vert, horiz):
        _set(mode, 1)
        _set(ampli, 1)
        ampli_str.value = b"EM"
        _set(vert, 2000000)
        _set(horiz, 10000000)
        return NC_SUCCESS

    def _ncCamSetExposureTime(self, cam, value):
        self.state["exposure"] = value
        return NC_SUCCESS

    def _ncCamGetExposureTime(self, cam, request, ref):
        _set(ref, self.state["exposure"])
        return NC_SUCCESS

    def _ncCamSetWaitingTime(self, cam, value):
        self.state["waiting"] = value
        return NC_SUCCESS

    def _ncCamGetWaitingTime(self, cam, request, ref):
        _set(ref, self.state["waiting"])
        return NC_SUCCESS

    def _ncCamGetReadoutTime(self, cam, ref):
        _set(ref, self.state["readout"])
        return NC_SUCCESS

    def _ncCamSetTimeout(self, cam, value):
        self.state["timeout"] = value
        return NC_SUCCESS

    def _ncCamGetTimeout(self, cam, ref):
        _set(ref, self.state["timeout"])
        return NC_SUCCESS

    def _ncCamGetComponentTemp(self, cam, component, ref):
        _set(ref, [self.state["ccd_temp"], 30.0, 35.0, 40.0, 20.0][component])
        return NC_SUCCESS

    def _ncCamParamAvailable(self, cam, feature, setting):
        if feature == 12 and self.state["calibrated_em"]:
            return NC_SUCCESS
        return NC_ERROR_CAM_NO_FEATURE

    def _ncCamSetCalibratedEmGain(self, cam, gain):
        return NC_SUCCESS

    def _ncCamGetCalibratedEmGain(self, cam, request, ref):
        _set(ref, 100)
        return NC_SUCCESS

    def _ncCamGetCalibratedEmGainRange(self, cam, low, high):
        _set(low, 1)
        _set(high, 5000)
        return NC_SUCCESS

    def _ncCamSetRawEmGain(self, cam, gain):
        return NC_SUCCESS

    def _ncCamGetRawEmGainRange(self, cam, low, high):
        _set(low, 0)
        _set(high, 4095)
        return NC_SUCCESS

    def _ncCamSetTriggerMode(self, cam, mode, nbr):
        return NC_SUCCESS

    def _ncCamStart(self, cam, nbr):
        self.state["acquiring"] = 1
        return NC_SUCCESS

    def _ncCamAbort(self, cam):
        self.state["acquiring"] = 0
        return NC_SUCCESS

    def _ncCamGetSafeShutdownTemperature(self, cam, temp_ref, dont_care_ref):
        if not self.state["dont_care"]:
            _set(temp_ref, self.state["safe_temp"])
        _set(dont_care_ref, self.state["dont_care"])
        return NC_SUCCESS

    def _ncCamIsAcquiring(self, cam, ref):
        _set(ref, self.state["acquiring"])
        return NC_SUCCESS

    def _ncCamGetFramerateNominal(self, cam, request, ref):
        _set(ref, 250.0)
        return NC_SUCCESS

    def _ncCamSetSpecialMode(self, cam, grabber_use, arguments):
        self.state["grabber_use"] = grabber_use
        received = arguments and arguments._obj  # pylint: disable=protected-access
        self.state["restrictions"] = received and (received.grabber_use,
                                                   received.pixel_count_multiple,
                                                   received.width_multiple,
                                                   received.height_multiple)
        return NC_SUCCESS

    def _ncCamGetSpecialMode(self, cam, grabber_use, arguments):
        _set(grabber_use, self.state["grabber_use"])
        return NC_SUCCESS

    def _ncCamGetFrameGrabberBufferSize(self, cam, width, height):
        _set(width, 2 * self.width)
        _set(height, self.height + 2)
        return NC_SUCCESS

    def _ncCamGetFrameGrabberDataRegion(self, cam, offset_x, offset_y, width, height):
        _set(offset_x, 0)
        _set(offset_y, 2)
        _set(width, self.width)
        _set(height, self.height)
        return NC_SUCCESS

    def _ncCamGetControllerPixelDepth(self, cam, bits):
        _set(bits, 16)
        return NC_SUCCESS

    def _ncCamGetControllerReadoutTaps(self, cam, taps):
        _set(taps, 1)
        return NC_SUCCESS

    def _ncCamGetControllerCameraLinkMode(self, cam, camera_link_mode):
        _set(camera_link_mode, CameraLinkMode.BASE)
        return NC_SUCCESS

    def _ncCamGetSize(self, cam, width, height):
        _set(width, self.width)
        _set(height, self.height)
        return NC_SUCCESS

    def _ncCamRead(self, cam, image_ref):
        self.state["frame"] += 1
        n = self.width * self.height
        self._buf = (ctypes.c_uint16 * n)(*([self.state["frame"]] * n))  # pylint: disable=W0201
        # point the caller's NcImage* at our buffer
        ctypes.pointer(image_ref._obj)[0] = ctypes.cast(  # pylint: disable=protected-access
            self._buf, ctypes.POINTER(ctypes.c_uint16))
        return NC_SUCCESS

    def _ncCamReadChronological(self, cam, image_ref, skipped_ref):
        _set(skipped_ref, self.state["skipped"])
        return self._ncCamRead(cam, image_ref)

    def _ncControllerListOpen(self, ref):
        _set(ref, 0x99)
        return NC_SUCCESS

    def _ncControllerListGetSize(self, ctrl, ref):
        _set(ref, 1)
        return NC_SUCCESS

    def _ncControllerListGetSerial(self, ctrl, i, buf, size):
        buf.value = b"SN06283454"
        return NC_SUCCESS

    def _ncControllerListGetModel(self, ctrl, i, buf, size):
        buf.value = b"HNu128"
        return NC_SUCCESS

    def _ncControllerListGetPortUnit(self, ctrl, i, ref):
        _set(ref, 0)
        return NC_SUCCESS

    def _ncControllerListGetPortChannel(self, ctrl, i, ref):
        _set(ref, 0)
        return NC_SUCCESS

    def _ncControllerListGetPortInterface(self, ctrl, i, buf, size):
        buf.value = b"EDT"
        return NC_SUCCESS

    def _ncControllerListGetDetectorSize(self, ctrl, i, width, height):
        _set(width, 128)
        _set(height, 128)
        return NC_SUCCESS

    def _ncControllerListFree(self, ctrl):
        return NC_SUCCESS


@pytest.fixture(name="fake")
def fixture_fake():
    """Fake SDK."""
    return FakeLib()


@pytest.fixture(name="camera")
def fixture_camera(fake):
    """Connected camera on the fake SDK."""
    cam = NuvuCamera(log=False)
    cam._lib = fake  # pylint: disable=protected-access
    cam.connect()
    return cam


def test_connect(camera, fake):
    """Test connect opens the camera and reads its identity."""
    assert camera.connected
    assert camera.serial_number == "SN06283454"
    assert camera.model == "HNu128"
    assert fake.calls[0][0] == "ncCamOpen"
    assert [args[1] for name, args in fake.calls if name == "ncCamSetReadoutMode"] == [1]


def test_initialize_sets_timeout(camera, fake):
    """Test initialize loads the readout mode and sets the read timeout."""
    assert camera.initialize(readout_mode=1)
    assert camera.initialized
    assert ("ncCamSetReadoutMode", (camera._cam, 1)) in fake.calls  # pylint: disable=W0212
    assert fake.state["timeout"] == 5 + 1000


def test_exposure_updates_timeout(camera, fake):
    """Test the timeout follows exposure and waiting time."""
    assert camera.set_exposure_time(2000.0)
    assert camera.set_waiting_time(100.0)
    assert camera.get_exposure_time() == 2000.0
    assert fake.state["timeout"] == 2000 + 100 + 5 + 1000


def test_manual_timeout_disables_auto(camera, fake):
    """Test set_timeout stops automatic timeout updates."""
    assert camera.set_timeout(60000)
    camera.set_exposure_time(10.0)
    assert fake.state["timeout"] == 60000


def test_auto_timeout_restored(camera, fake):
    """Test use_auto_timeout recomputes the timeout and follows exposure again."""
    camera.set_timeout(60000)
    camera.set_exposure_time(10.0)
    assert camera.use_auto_timeout()
    assert fake.state["timeout"] == 10 + 5 + 1000
    camera.set_exposure_time(500.0)
    assert fake.state["timeout"] == 500 + 5 + 1000


def test_temperatures(camera):
    """Test component temperatures and telemetry items."""
    assert camera.get_temperature() == -60.0
    assert camera.get_temperature("fpga") == 40.0
    assert camera.get_atomic_value("ccd_temp") == -60.0
    assert camera.get_atomic_value("heatsink_temp") == 20.0


def test_sdk_error_is_reported(camera, fake):
    """Test a failing SDK call returns None and sets the status."""
    fake.fail["ncCamGetComponentTemp"] = NC_ERROR_GRAB_TIMEOUT
    assert camera.get_temperature() is None
    assert camera.status == NC_ERROR_GRAB_TIMEOUT
    assert camera._read_reply() == "NC_ERROR_GRAB_TIMEOUT"  # pylint: disable=W0212


def test_em_gain(camera, fake):
    """Test calibrated and raw EM gain use the right SDK functions."""
    assert camera.is_em_gain_available()
    assert camera.set_em_gain(100)
    assert camera.get_em_gain() == 100
    camera.allow_raw_em_gain = True
    assert camera.set_em_gain(500, calibrated=False)
    assert "ncCamSetCalibratedEmGain" in fake.names()
    assert "ncCamSetRawEmGain" in fake.names()


def test_em_gain_limit(camera, fake):
    """Test calibrated EM gain is refused above the limit without calling the SDK."""
    assert camera.em_gain_limit == 1000
    assert camera.set_em_gain(1000)
    fake.calls.clear()
    assert not camera.set_em_gain(1001)
    camera.em_gain_limit = 10
    assert not camera.set_em_gain(20)
    assert "ncCamSetCalibratedEmGain" not in fake.names()


def test_raw_em_gain_refused_by_default(camera, fake):
    """Test raw EM gain is refused unless explicitly allowed."""
    assert not camera.set_em_gain(5, calibrated=False)
    assert "ncCamSetRawEmGain" not in fake.names()


def test_em_gain_refused_warm(camera, fake):
    """Test EM gain above the minimum is refused while the CCD is warm."""
    fake.state["ccd_temp"] = 10.0
    assert camera.em_gain_requires_cold
    assert not camera.set_em_gain(2)
    assert "ncCamSetCalibratedEmGain" not in fake.names()
    assert camera.set_em_gain(1)


def test_raw_em_gain_refused_warm(camera, fake):
    """Test the cold guard applies to raw EM gain, using the raw minimum."""
    fake.state["ccd_temp"] = 10.0
    camera.allow_raw_em_gain = True
    assert not camera.set_em_gain(1, calibrated=False)
    assert "ncCamSetRawEmGain" not in fake.names()
    assert camera.set_em_gain(0, calibrated=False)


def test_em_gain_cold_threshold(camera, fake):
    """Test the cold guard follows em_gain_max_ccd_temp, inclusive."""
    fake.state["ccd_temp"] = -30.0
    assert camera.set_em_gain(10)
    camera.em_gain_max_ccd_temp = -60.0
    assert not camera.set_em_gain(10)
    fake.state["ccd_temp"] = -60.0
    assert camera.set_em_gain(10)


def test_em_gain_refused_when_temperature_unknown(camera, fake):
    """Test an unreadable CCD temperature counts as warm."""
    fake.fail["ncCamGetComponentTemp"] = NC_ERROR_GRAB_TIMEOUT
    assert not camera.set_em_gain(2)
    assert "ncCamSetCalibratedEmGain" not in fake.names()


def test_em_gain_settings_from_constructor(fake):
    """Test the EM gain settings come from constructor arguments, with safe defaults."""
    default = NuvuCamera(log=False)
    assert (default.em_gain_limit, default.allow_raw_em_gain) == (1000, False)
    assert (default.em_gain_requires_cold, default.em_gain_max_ccd_temp) == (True, -30.0)
    cam = NuvuCamera(log=False, em_gain_limit=100, allow_raw_em_gain=True,
                     em_gain_requires_cold=False, em_gain_max_ccd_temp=-60.0)
    cam._lib = fake  # pylint: disable=protected-access
    cam.connect()
    fake.state["ccd_temp"] = 10.0
    assert not cam.set_em_gain(101)
    assert cam.set_em_gain(100)
    assert cam.set_em_gain(5, calibrated=False)


def test_em_gain_cold_guard_switch_is_logged(camera, capsys):
    """Test turning the cold guard off warns, on again informs, and no change is silent."""
    capsys.readouterr()
    camera.em_gain_requires_cold = False
    assert "WARNING" in capsys.readouterr().out
    camera.em_gain_requires_cold = False
    assert capsys.readouterr().out == ""
    camera.em_gain_requires_cold = True
    assert "cold guard on" in capsys.readouterr().out
    NuvuCamera(log=False, em_gain_requires_cold=False)
    assert "WARNING" in capsys.readouterr().out
    NuvuCamera(log=False)
    assert capsys.readouterr().out == ""


def test_em_gain_cold_guard_can_be_disabled(camera, fake):
    """Test em_gain_requires_cold turns the guard off and on again."""
    fake.state["ccd_temp"] = 10.0
    camera.em_gain_requires_cold = False
    assert camera.set_em_gain(2)
    assert "ncCamGetComponentTemp" not in fake.names()
    camera.em_gain_requires_cold = True
    assert not camera.set_em_gain(2)


def test_em_gain_telemetry_when_unavailable(camera, fake):
    """Test em_gain telemetry is None, not an error, when unavailable."""
    fake.state["calibrated_em"] = False
    assert camera.get_atomic_value("em_gain") is None
    assert camera.status == 0


def test_trigger_mode_by_name(camera, fake):
    """Test enum arguments accept names."""
    assert camera.set_trigger_mode("ext_low_high", images_per_trigger=5)
    assert ("ncCamSetTriggerMode", (camera._cam, 1, 5)) in fake.calls  # pylint: disable=W0212
    with pytest.raises(ValueError):
        camera.set_trigger_mode("sideways")


def test_read_image(camera):
    """Test images are copied out of the SDK buffer with the right shape."""
    first = camera.read_image()
    second = camera.read_image()
    assert first.shape == (128, 128)
    assert first.dtype == np.uint16
    assert first[0, 0] == 1 and second[0, 0] == 2


def test_acquire(camera, fake):
    """Test acquire starts and reads n images."""
    images = camera.acquire(3)
    assert len(images) == 3
    assert ("ncCamStart", (camera._cam, 3)) in fake.calls  # pylint: disable=W0212


def test_acquire_aborts_on_timeout(camera, fake):
    """Test acquire aborts when a read fails."""
    fake.fail["ncCamRead"] = NC_ERROR_GRAB_TIMEOUT
    assert camera.acquire(2) == []
    assert "ncCamAbort" in fake.names()


def test_disconnect_aborts_and_closes(camera, fake):
    """Test disconnect stops an acquisition and closes the camera."""
    camera.start()
    camera.disconnect()
    assert not camera.connected
    assert fake.names()[-2:] == ["ncCamAbort", "ncCamClose"]


def test_serial_only_mode(camera, fake):
    """Serial-only mode passes the EDT restrictions; normal mode takes no arguments."""
    assert camera.is_serial_only() is False
    assert camera.set_serial_only()
    assert fake.state["restrictions"] == (1, 8, 2, 1)
    assert camera.is_serial_only() is True
    assert camera.set_serial_only(False)
    assert fake.state["restrictions"] is None
    assert camera.is_serial_only() is False


def test_serial_only_mode_refused(camera, fake):
    """A refusal is reported, and a failed query is unknown rather than False."""
    fake.fail["ncCamSetSpecialMode"] = 1
    fake.fail["ncCamGetSpecialMode"] = 1
    assert not camera.set_serial_only()
    assert camera.is_serial_only() is None


def test_frame_grabber_geometry(camera, fake):
    """Buffer size comes in bytes and lines, the data region in pixels and lines."""
    assert camera.get_frame_grabber_buffer_size() == (256, 130)
    assert camera.get_frame_grabber_data_region() == (0, 2, 128, 128)
    fake.fail["ncCamGetFrameGrabberDataRegion"] = 1
    assert camera.get_frame_grabber_data_region() is None


def test_readout_link_settings(camera, fake):
    """Pixel depth, taps and Camera Link mode are read for configuring an external grabber."""
    assert camera.get_readout_pixel_depth() == 16
    assert camera.get_readout_tap_count() == 1
    assert camera.get_camera_link_mode() == "base"
    fake.fail["ncCamGetControllerCameraLinkMode"] = 1
    assert camera.get_camera_link_mode() is None


def test_list_cameras(fake):
    """Test camera enumeration."""
    cam = NuvuCamera(log=False)
    cam._lib = fake  # pylint: disable=protected-access
    cameras = cam.list_cameras()
    assert cameras == [{"serial": "SN06283454", "model": "HNu128", "unit": 0, "channel": 0,
                        "interface": "EDT", "width": 128, "height": 128}]
    assert fake.names()[-1] == "ncControllerListFree"


def test_safe_shutdown_temperature(camera, fake):
    """Test the safe shutdown temperature is returned when the camera reports one."""
    assert camera.get_safe_shutdown_temperature() == -60.0
    fake.state["dont_care"] = 1
    assert camera.get_safe_shutdown_temperature() is None


def test_safe_shutdown_temperature_query_fails(camera, fake):
    """Test a failed query gives None, never a temperature."""
    fake.fail["ncCamGetSafeShutdownTemperature"] = 1
    assert camera.get_safe_shutdown_temperature() is None


def test_acquisition_state_unknown(camera, fake):
    """Test a failed acquisition query is reported as unknown, not as idle."""
    fake.fail["ncCamIsAcquiring"] = 1
    assert camera.is_acquiring() is None


def test_disconnect_aborts_when_state_unknown(camera, fake):
    """Test disconnect aborts before closing when the acquisition state is unknown."""
    fake.fail["ncCamIsAcquiring"] = 1
    camera.disconnect()
    names = fake.names()
    assert names.index("ncCamAbort") < names.index("ncCamClose")


def test_disconnect_idle_does_not_abort(camera, fake):
    """Test disconnect does not abort a camera the SDK reports as idle."""
    camera.disconnect()
    assert "ncCamAbort" not in fake.names()


def test_framerate_nominal(camera, fake):
    """Test the nominal frame rate is read with the camera_request flag."""
    assert camera.get_framerate_nominal(camera_request=True) == 250.0
    name, args = fake.calls[-1]
    assert (name, args[1]) == ("ncCamGetFramerateNominal", 1)


def test_config_example():
    """Test the example config loads with the values it documents."""
    cam = NuvuCamera.from_config(EXAMPLE_CONFIG, log=False)
    assert (cam.unit, cam.channel, cam.nbr_buffers) == (0, 0, 4)
    assert cam.expected_serial == "SN06283454"
    assert (cam.em_gain_limit, cam.allow_raw_em_gain) == (1000, False)
    assert (cam.em_gain_requires_cold, cam.em_gain_max_ccd_temp) == (True, -30.0)
    assert cam.sdk_log_dir == "nuvu_sdk"


def test_config_missing_keys_keep_defaults(tmp_path: Path):
    """Test keys left out of a config keep the constructor defaults."""
    path = tmp_path / "camera.toml"
    path.write_text("[em_gain]\nmax_ccd_temp = -60\n", encoding="utf-8")
    cam = NuvuCamera.from_config(path, log=False)
    assert cam.em_gain_max_ccd_temp == -60
    assert cam.em_gain_requires_cold
    assert (cam.unit, cam.channel) == (NuvuCamera(log=False).unit, NuvuCamera(log=False).channel)


@pytest.mark.parametrize("text, message", [
    ("[em_gain]\nmax_ccd_tmp = -60\n", "unknown key em_gain.max_ccd_tmp"),
    ("[gain]\nlimit = 10\n", "unknown section"),
    ("[em_gain]\nrequires_cold = 1\n", "em_gain.requires_cold must be bool"),
    ("[em_gain]\nlimit = true\n", "em_gain.limit must be int"),
    ("[camera]\nunit = \"0\"\n", "camera.unit must be int"),
    ("[camera]\nserial_number = 6283454\n", "camera.serial_number must be str"),
    ("[sdk]\nlog_dir = 1\n", "sdk.log_dir must be str"),
    ("[em_gain\n", "Expected"),
])
def test_config_refused(tmp_path: Path, text: str, message: str):
    """Test a config with an unknown key, a wrong type or bad TOML is refused."""
    path = tmp_path / "camera.toml"
    path.write_text(text, encoding="utf-8")
    with pytest.raises(ValueError, match=message):
        NuvuCamera.from_config(path, log=False)


def test_settings_mapping():
    """Test from_settings takes parsed sections, as from a daemon's YAML config."""
    cam = NuvuCamera.from_settings({"camera": {"serial_number": "SN06283454", "channel": 0},
                                    "em_gain": {"max_ccd_temp": -60.0}}, log=False)
    assert (cam.expected_serial, cam.channel, cam.em_gain_max_ccd_temp) == ("SN06283454", 0,
                                                                            -60.0)
    assert cam.em_gain_requires_cold


def test_settings_mapping_refused_names_source():
    """Test a bad settings mapping is refused, naming where it came from."""
    with pytest.raises(ValueError, match="sgwfs_nuvu.yaml hardware: unknown key"):
        NuvuCamera.from_settings({"em_gain": {"maximum": 10}}, log=False,
                                 source="sgwfs_nuvu.yaml hardware")


def test_connect_uses_configured_unit_and_channel(fake):
    """Test connect() opens the configured unit and channel unless given others."""
    cam = NuvuCamera(log=False, unit=0, channel=2)
    cam._lib = fake  # pylint: disable=protected-access
    cam.connect()
    assert fake.calls[0] == ("ncCamOpen", (0, 2, 4, fake.calls[0][1][3]))
    cam.disconnect()
    fake.calls.clear()
    cam.connect(unit=0, channel=1)
    assert fake.calls[0][1][:2] == (0, 1)


def test_connect_expected_serial(fake):
    """Test connect() accepts the camera whose serial is expected."""
    cam = NuvuCamera(log=False, expected_serial="SN06283454")
    cam._lib = fake  # pylint: disable=protected-access
    cam.connect()
    assert cam.connected
    assert "ncCamSetReadoutMode" in fake.names()


@pytest.mark.parametrize("fail_serial_read", [False, True])
def test_connect_refuses_unexpected_serial(fake, fail_serial_read: bool):
    """Test a different or unreadable serial closes the camera before any other query."""
    if fail_serial_read:
        fake.fail["ncCamGetSerialNumber"] = NC_ERROR_GRAB_TIMEOUT
    cam = NuvuCamera(log=False, expected_serial="SN00000000")
    cam._lib = fake  # pylint: disable=protected-access
    cam.connect()
    assert not cam.connected
    assert fake.names() == ["ncCamOpen", "ncCamGetSerialNumber", "ncCamClose"]


def test_connect_closes_when_readout_mode_fails(fake):
    """Test a readout mode refused even after an abort closes the camera."""
    fake.fail["ncCamSetReadoutMode"] = NC_ERROR_GRAB_TIMEOUT
    cam = NuvuCamera(log=False)
    cam._lib = fake  # pylint: disable=protected-access
    cam.connect()
    assert not cam.connected
    assert fake.names() == ["ncCamOpen", "ncCamGetSerialNumber", "ncCamGetModel",
                            "ncCamSetReadoutMode", "ncCamAbort", "ncCamSetReadoutMode",
                            "ncCamClose"]


def test_connect_stops_acquisition_left_running(fake):
    """Test connect() aborts an acquisition that refuses the mode change, then connects."""
    original = FakeLib._ncCamSetReadoutMode  # pylint: disable=protected-access

    def refuse_while_acquiring(self, cam, mode):
        return NC_ERROR_GRAB_TIMEOUT if self.state["acquiring"] else original(self, cam, mode)

    fake.state["acquiring"] = 1
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(FakeLib, "_ncCamSetReadoutMode", refuse_while_acquiring)
        cam = NuvuCamera(log=False)
        cam._lib = fake  # pylint: disable=protected-access
        cam.connect()
    assert cam.connected
    assert not fake.state["acquiring"]


def test_read_frame_reports_skipped_images(camera, fake):
    """Test read_frame returns the image and the SDK's skipped count from a chronological read."""
    fake.state["skipped"] = 3
    frame = camera.read_frame()
    assert frame is not None
    assert frame.image.shape == (128, 128)
    assert frame.skipped == 3
    assert fake.names()[-1] == "ncCamReadChronological"


def test_read_image_chronological_returns_image(camera, fake):
    """Test read_image(chronological=True) still returns just the image array."""
    image = camera.read_image(chronological=True)
    assert isinstance(image, np.ndarray)
    assert fake.names()[-1] == "ncCamReadChronological"


def test_read_frame_failure(camera, fake):
    """Test a failed read returns None."""
    fake.fail["ncCamReadChronological"] = NC_ERROR_GRAB_TIMEOUT
    assert camera.read_frame() is None


def _connect_on(fake, **settings) -> NuvuCamera:
    """Connect a new camera with these settings on the fake SDK."""
    cam = NuvuCamera(log=False, **settings)
    cam._lib = fake  # pylint: disable=protected-access
    cam.connect()
    return cam


def test_sdk_log_dir_is_made_before_the_camera_opens(fake, tmp_path: Path,
                                                    monkeypatch: pytest.MonkeyPatch):
    """Test connect creates sdk_log_dir and points the SDK's logs at it."""
    monkeypatch.delenv(SDK_LOG_DIR_ENV, raising=False)
    folder = tmp_path / "logs" / "sdk"
    cam = _connect_on(fake, sdk_log_dir=str(folder))
    assert cam.connected and folder.is_dir()
    assert os.environ[SDK_LOG_DIR_ENV] == str(folder.resolve())


def test_sdk_log_dir_relative_to_working_directory(fake, tmp_path: Path,
                                                   monkeypatch: pytest.MonkeyPatch):
    """Test a relative sdk_log_dir lands in the working directory, as a service's logs do."""
    monkeypatch.delenv(SDK_LOG_DIR_ENV, raising=False)
    monkeypatch.chdir(tmp_path)
    _connect_on(fake, sdk_log_dir="nuvu_sdk")
    assert os.environ[SDK_LOG_DIR_ENV] == str((tmp_path / "nuvu_sdk").resolve())


def test_sdk_log_dir_that_cannot_be_made(fake, tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    """Test connect stays disconnected, without calling the SDK, if the folder cannot be made."""
    monkeypatch.delenv(SDK_LOG_DIR_ENV, raising=False)
    blocker = tmp_path / "file"
    blocker.write_text("", encoding="utf-8")
    cam = _connect_on(fake, sdk_log_dir=str(blocker / "sdk"))
    assert not cam.connected
    assert not fake.calls
    assert SDK_LOG_DIR_ENV not in os.environ


def test_no_sdk_log_dir_leaves_the_environment(fake, monkeypatch: pytest.MonkeyPatch):
    """Test the SDK keeps its own log folder when none is configured."""
    monkeypatch.setenv(SDK_LOG_DIR_ENV, "/set/elsewhere")
    assert _connect_on(fake).connected
    assert os.environ[SDK_LOG_DIR_ENV] == "/set/elsewhere"
