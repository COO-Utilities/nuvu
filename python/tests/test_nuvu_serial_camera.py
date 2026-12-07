"""Test NuvuSerialCamera against the simulated serial shell."""
from pathlib import Path

import pytest

from nuvu_serial import NuvuSerialCamera, Temperature, VersionType
from nuvu_serial.link import ChannelLock
from nuvu_serial.simulator import (
    PRODUCT_NUMBER,
    READOUT_TIME_MS,
    SERIAL_NUMBER,
    CameraState,
    SimulatedCamera,
)

EXAMPLE_CONFIG = Path(__file__).resolve().parents[2] / "configs" / "serial_example.toml"
COLD_CCD_C = -60.0
CONNECT_COMMANDS = ["echo 0", "version", "ld 0", "ss", "ld 1"]


@pytest.fixture(name="simulator")
def fixture_simulator():
    """A simulated camera, warm and idle, as on power-up."""
    return SimulatedCamera()


@pytest.fixture(name="make_camera")
def fixture_make_camera(simulator, tmp_path):
    """Build drivers on the simulator, with the channel lock in a temporary folder."""
    def make(**options):
        return NuvuSerialCamera(log=False, port_factory=lambda board, channel: simulator,
                                lock_directory=tmp_path, **options)
    return make


@pytest.fixture(name="camera")
def fixture_camera(make_camera, simulator):
    """A connected driver; the simulator's record starts after connect."""
    driver = make_camera()
    driver.connect()
    assert driver.is_connected()
    simulator.sent.clear()
    yield driver
    if driver.is_connected():
        driver.disconnect()


def cool(simulator):
    """Bring the simulated CCD inside the EM gain calibration range."""
    simulator.state.temperatures[Temperature.CCD] = COLD_CCD_C


def test_connect_reads_identity_and_loads_the_readout_mode(make_camera, simulator):
    """connect() turns echo off, checks the camera and loads the configured mode."""
    camera = make_camera(expected_serial=SERIAL_NUMBER)
    camera.connect()
    assert camera.is_connected()
    assert simulator.sent == CONNECT_COMMANDS
    assert camera.get_serial_number() == SERIAL_NUMBER
    assert camera.get_model() == PRODUCT_NUMBER
    assert camera.get_detector_type() == "CCD60"
    assert camera.get_version(VersionType.FIRMWARE) == "3.1.72 (hnu)"
    assert camera.get_readout_mode()["ampli_name"] == "EM_10MHz_10MHz"


def test_connect_writes_nothing_thermal(make_camera, simulator):
    """The camera keeps the temperature target it had; connect() never sets one."""
    target = simulator.state.target
    make_camera().connect()
    assert not [command for command in simulator.sent if command.startswith("tsp")]
    assert simulator.state.target == target


def test_connect_stops_a_running_acquisition(make_camera, simulator):
    """A camera left reading out is aborted before its readout mode is loaded."""
    simulator.state.acquiring = True
    make_camera().connect()
    assert simulator.sent[-2:] == ["abort", "ld 1"]


def test_connect_refuses_another_camera(make_camera, simulator, tmp_path):
    """A wrong serial number leaves the driver disconnected and the channel free."""
    camera = make_camera(expected_serial="SN00000000")
    camera.connect()
    assert not camera.is_connected()
    assert simulator.closed
    assert "ld 1" not in simulator.sent
    with ChannelLock(0, 0, tmp_path):
        pass


def test_connect_refuses_a_held_channel(make_camera, simulator, tmp_path):
    """Another program holding the channel keeps the driver off the serial line."""
    with ChannelLock(0, 0, tmp_path):
        camera = make_camera()
        camera.connect()
    assert not camera.is_connected()
    assert not simulator.sent


def test_disconnect_aborts_and_releases(camera, simulator, tmp_path):
    """disconnect() stops a readout and frees the channel for others."""
    simulator.state.acquiring = True
    camera.disconnect()
    assert simulator.sent == ["ss", "abort"]
    assert simulator.closed
    with ChannelLock(0, 0, tmp_path):
        pass


def test_temperatures(camera, simulator):
    """Each component's temperature comes from its place in the status reply."""
    assert camera.get_temperature() == 10.4
    assert camera.get_temperature(Temperature.HEATSINK) == 20.92
    assert camera.get_target_temperature() == simulator.state.target
    assert camera.set_target_temperature(-60)
    assert simulator.sent[-1] == "tsp 1 -60"
    assert camera.get_target_temperature() == -60.0


def test_prepare_shutdown(camera, simulator):
    """The safe state stops, zeroes EM gain raw, closes the shutter and aims warm."""
    simulator.state.acquiring = True
    simulator.state.shutter = 0
    assert camera.prepare_shutdown()
    assert simulator.sent == ["abort", "sb 4 0", "ssm -2", "tsp 1 -55"]
    assert not simulator.state.acquiring
    assert camera.get_safe_shutdown_temperature() == -60.0
    with pytest.raises(ValueError):
        camera.prepare_shutdown(blocking=True)


def test_em_gain_minimum_works_warm(camera, simulator):
    """The minimum switches multiplication off through the raw register, warm or cold."""
    simulator.state.em_raw = 50
    assert camera.set_em_gain(1)
    assert simulator.sent == ["sb 4 0"]
    assert simulator.state.em_raw == 0
    simulator.sent.clear()
    assert camera.get_em_gain() == 1
    assert simulator.sent == ["rb 4"]


def test_em_gain_refused_warm(camera, simulator):
    """Raising EM gain on a warm CCD is refused before anything is sent to the camera."""
    assert not camera.set_em_gain(10)
    assert simulator.sent == ["ss"]
    assert simulator.state.em_raw == 0


def test_em_gain_set_cold(camera, simulator):
    """With the CCD cold, calibrated gain is set and read back."""
    cool(simulator)
    assert camera.set_em_gain(100)
    assert simulator.sent[-1] == "seg 100"
    assert camera.get_em_gain() == 100


def test_em_gain_limit(camera, simulator):
    """Gain above the limit is refused even when cold."""
    cool(simulator)
    assert not camera.set_em_gain(1001)
    assert not simulator.sent


def test_em_gain_guard_off_still_meets_the_camera(make_camera, simulator):
    """With the guard off the request reaches the camera, which refuses it while warm."""
    camera = make_camera(em_gain_requires_cold=False)
    camera.connect()
    simulator.sent.clear()
    assert not camera.set_em_gain(10)
    assert simulator.sent == ["seg 10"]


def test_readout_modes(camera, simulator):
    """Modes are numbered from 1; loading one resets the gains."""
    modes = camera.get_readout_modes()
    assert [mode["mode"] for mode in modes] == [1, 2, 3, 4, 5, 6]
    assert modes[1]["horiz_freq"] == 10_000_000 and modes[1]["vert_freq"] == 5_000_000
    simulator.state.analog_gain = 4
    assert camera.set_readout_mode(2)
    assert camera.get_analog_gain() == 1
    assert camera.get_readout_mode()["mode"] == 2


def test_readout_mode_refused_while_acquiring(camera):
    """The camera refuses a mode load while reading out; the driver keeps the old mode."""
    camera.start()
    assert not camera.set_readout_mode(3)
    assert camera.get_readout_mode()["mode"] == 1


def test_times_and_framerate(camera):
    """The nominal rate is set by the readout until the exposure is longer."""
    assert camera.get_readout_time() == pytest.approx(READOUT_TIME_MS)
    assert camera.get_framerate_nominal() == pytest.approx(1000 / READOUT_TIME_MS)
    assert camera.set_exposure_time(10) and camera.set_waiting_time(2.5)
    assert camera.get_exposure_time() == 10.0
    assert camera.get_framerate_nominal() == pytest.approx(1000 / 12.5)


def test_trigger_and_shutter(camera, simulator):
    """Modes are set by name and read back by name."""
    assert camera.get_trigger_mode() == ("INTERNAL", 1)
    assert camera.set_trigger_mode("ext_low_high", 2)
    assert simulator.sent[-1] == "stm 1 2"
    assert camera.get_shutter_mode() == "CLOSE"
    assert camera.set_shutter_mode("open")
    assert camera.get_shutter_mode() == "OPEN"
    with pytest.raises(ValueError, match="expected one of"):
        camera.set_shutter_mode("ajar")


def test_binning_is_refused(camera, simulator):
    """Binning needs sequencer registers, so nothing is sent."""
    assert camera.get_binning() == (1, 1)
    assert not camera.set_binning(2, 2)
    assert not simulator.sent


def test_acquisition(camera):
    """start() and abort() switch the camera's state."""
    assert camera.is_acquiring() is False
    assert camera.start()
    assert camera.is_acquiring() is True
    assert camera.abort()
    assert camera.is_acquiring() is False


def test_analog_gain_and_offset(camera):
    """Analog settings read back their labelled values."""
    assert camera.get_analog_offset() == 5800
    assert camera.set_analog_gain(2) and camera.set_analog_offset(4000)
    assert camera.get_analog_gain() == 2
    assert camera.get_analog_offset() == 4000


def test_frame_geometry(camera):
    """The grabber geometry comes from the command table."""
    assert camera.is_serial_only()
    assert camera.get_frame_grabber_buffer_size() == (256, 134)
    assert camera.get_frame_grabber_data_region() == (0, 4, 128, 130)
    assert camera.get_readout_pixel_depth() == 16


def test_corrupt_reply_is_an_error_not_a_crash(camera, simulator):
    """A reply failing its checksum gives None, and the next command works."""
    original_write = simulator.write

    def corrupt(command):
        original_write(command)
        simulator.pending = simulator.pending.replace(b"1", b"2", 1)
    simulator.write = corrupt
    assert camera.get_readout_time() is None
    simulator.write = original_write
    assert camera.get_readout_time() == pytest.approx(READOUT_TIME_MS)


def test_commands_need_a_connection(make_camera, simulator):
    """A disconnected driver sends nothing."""
    camera = make_camera()
    assert camera.get_temperature() is None
    assert not camera.set_em_gain(1)
    assert not simulator.sent


def test_telemetry(camera):
    """Every telemetry item reads a value from the camera."""
    items = camera.telemetry_items()
    assert {"ccd_temp", "target_temp", "em_gain", "readout_time"} <= set(items)
    assert all(camera.get_atomic_value(name) is not None for name in items)
    assert camera.get_atomic_value("nothing") is None


def test_from_config_example(tmp_path):
    """The example config is accepted."""
    camera = NuvuSerialCamera.from_config(EXAMPLE_CONFIG, log=False, lock_directory=tmp_path)
    assert camera.expected_serial == SERIAL_NUMBER
    assert camera.readout_mode == 1
    assert camera.edt_config is None
    assert camera.safe_shutdown_temp == -60.0


@pytest.mark.parametrize("settings", [
    {"camera": {"unit": 0}},
    {"cooling": {}},
    {"em_gain": {"requires_cold": 1}},
    {"camera": {"board": True}},
])
def test_from_settings_refuses_bad_settings(settings):
    """Unknown sections and keys, and wrong types, are errors."""
    with pytest.raises(ValueError):
        NuvuSerialCamera.from_settings(settings, log=False)


def test_simulator_starts_like_the_camera():
    """The simulated camera starts warm and idle with EM gain off."""
    state = CameraState()
    assert state.temperatures[Temperature.CCD] > 0
    assert state.em_raw == 0 and not state.acquiring
