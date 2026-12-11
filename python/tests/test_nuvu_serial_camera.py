"""Test NuvuSerialCamera against the simulated serial shell."""
import pytest

from nuvu_serial import ChannelLock, NuvuSerialCamera, ShutterMode, Temperature, TriggerMode
from nuvu_serial.camera import READOUT_MODE_TIMEOUT_S, READOUT_SETUP
from nuvu_serial.serial_line import UPLOAD_SEPARATOR
from nuvu_serial.simulator import (
    LOADED_READOUT_TIME_MS,
    PRODUCT_NUMBER,
    READOUT_TIME_MS,
    SERIAL_NUMBER,
    SimulatedCamera,
)

COLD_CCD_C = -60.0
# The simulator records an upload as its header and values
UPLOADS = [f"ssva {len(values)} {start} {list(values)}" for start, values in READOUT_SETUP]
MODE_LOAD_COMMANDS = [*UPLOADS, "dsv", "sb 4 0", "rb 4"]
CONNECT_COMMANDS = ["echo 0", "version", "ld 0", "ss", "ld 1", *MODE_LOAD_COMMANDS]
SAFE_COMMANDS = ["re 0", "abort", "sb 4 0", "ssm -2"]
SHUTTER_OPEN = 2
# Longest readout mode load logged: ld 1, first load after power-up (2026-12-04)
LONGEST_MODE_LOAD_S = 15.3
# MFRATE of the frames taken through the SDK in November
NOVEMBER_FRAMERATE_HZ = 524.2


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


def test_connect_reads_identity_and_loads_the_readout_mode(make_camera, simulator):
    """connect() turns echo off, checks the camera and loads the configured mode."""
    camera = make_camera(expected_serial=SERIAL_NUMBER)
    camera.connect()
    assert camera.is_connected()
    assert simulator.sent == CONNECT_COMMANDS
    assert camera.get_serial_number() == SERIAL_NUMBER
    assert camera.get_model() == PRODUCT_NUMBER
    assert camera.get_detector_type() == "CCD60"
    assert camera.get_firmware_version() == "3.1.72 (hnu)"
    assert camera.get_readout_mode() == 1


def test_connect_writes_nothing_thermal(make_camera, simulator):
    """The camera keeps the temperature target it had; connect() never sets one."""
    target = simulator.target
    make_camera().connect()
    assert not [command for command in simulator.sent if command.startswith("tsp")]
    assert simulator.target == target


def test_connect_stops_a_running_readout(make_camera, simulator):
    """A camera left reading out is aborted before its readout mode is loaded."""
    simulator.acquiring = True
    make_camera().connect()
    assert simulator.sent[3:7] == ["ss", "re 0", "abort", "ld 1"]


def test_connect_refuses_another_camera(make_camera, simulator, tmp_path):
    """A wrong serial number leaves the driver disconnected and the channel free."""
    camera = make_camera(expected_serial="SN00000000")
    camera.connect()
    assert not camera.is_connected()
    assert simulator.closed
    assert simulator.sent == ["echo 0", "version"]
    with ChannelLock(0, 0, tmp_path):
        pass


def test_refused_upload_fails_connect_and_leaves_the_camera_safe(make_camera, simulator,
                                                                 tmp_path):
    """The camera answered, so a failed setup still stops it, zeroes EM gain and shuts."""
    simulator.shutter = SHUTTER_OPEN
    simulator.write_bytes = lambda data: simulator.write("ssva")
    camera = make_camera()
    camera.connect()
    assert not camera.is_connected()
    assert simulator.sent[-len(SAFE_COMMANDS):] == SAFE_COMMANDS
    assert simulator.shutter == -2 and simulator.em_raw == 0
    assert simulator.closed
    with ChannelLock(0, 0, tmp_path):
        pass


def test_upload_that_does_not_read_back_fails_connect(make_camera, simulator):
    """Values the camera stored differently, e.g. byte-swapped, fail the setup."""
    upload = simulator.write_bytes

    def swapped(data: bytes) -> None:
        header, separator, words = data.partition(UPLOAD_SEPARATOR)
        upload(header + separator + bytes(b for pair in zip(words[1::2], words[::2])
                                          for b in pair))
    simulator.write_bytes = swapped
    camera = make_camera()
    camera.connect()
    assert not camera.is_connected()
    assert "dsv" in simulator.sent
    assert simulator.sent[-len(SAFE_COMMANDS):] == SAFE_COMMANDS


def test_readout_setup_sets_the_readout_time(simulator):
    """Without the uploads the camera reads out more slowly; the simulator follows the log."""
    simulator.write("ld 1")
    simulator.write("rsrt")
    assert f"{LOADED_READOUT_TIME_MS:.6f}".encode() in simulator.pending


def test_connect_refuses_a_held_channel(make_camera, simulator, tmp_path):
    """Another program holding the channel keeps the driver off the serial line."""
    with ChannelLock(0, 0, tmp_path):
        camera = make_camera()
        camera.connect()
    assert not camera.is_connected()
    assert not simulator.sent


def test_disconnect_stops_and_releases(camera, simulator, tmp_path):
    """disconnect() stops a readout and frees the channel for others."""
    simulator.acquiring = True
    camera.disconnect()
    assert simulator.sent == ["ss", "re 0", "abort"]
    assert simulator.closed
    with ChannelLock(0, 0, tmp_path):
        pass


def test_temperatures(camera, simulator):
    """Each component's temperature comes from its place in the status reply."""
    assert camera.get_temperature() == 10.4
    assert camera.get_temperature(Temperature.HEATSINK) == 20.92
    assert camera.get_temperatures() == dict(zip(Temperature, simulator.temperatures))
    assert camera.get_target_temperature() == simulator.target
    assert camera.set_target_temperature(-60)
    assert simulator.sent[-1] == "tsp 1 -60"
    assert camera.get_target_temperature() == -60.0


def test_prepare_shutdown(camera, simulator):
    """The safe state stops, zeroes the raw EM gain, closes the shutter and aims warm."""
    simulator.acquiring = True
    simulator.shutter = 0
    assert camera.prepare_shutdown()
    assert simulator.sent == ["re 0", "abort", "sb 4 0", "ssm -2", "tsp 1 -55"]
    assert not simulator.acquiring


def test_em_gain_minimum_works_warm(camera, simulator):
    """The minimum zeroes the raw register, which the camera accepts warm or cold."""
    simulator.em_raw = 50
    assert camera.set_em_gain(1)
    assert simulator.sent == ["sb 4 0"]
    assert simulator.em_raw == 0
    simulator.sent.clear()
    assert camera.get_em_gain() == 1
    assert simulator.sent == ["rb 4"]


def test_em_gain_refused_warm(camera, simulator):
    """Raising EM gain on a warm CCD is refused before anything is sent to the camera."""
    assert not camera.set_em_gain(10)
    assert simulator.sent == ["ss"]
    assert simulator.em_raw == 0


def test_em_gain_set_cold(camera, simulator):
    """With the CCD cold, calibrated gain is set and read back."""
    simulator.temperatures[Temperature.CCD] = COLD_CCD_C
    assert camera.set_em_gain(100)
    assert simulator.sent[-1] == "seg 100"
    assert camera.get_em_gain() == 100


def test_em_gain_limit(camera, simulator):
    """Gain above the limit is refused even when cold."""
    simulator.temperatures[Temperature.CCD] = COLD_CCD_C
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
    assert camera.get_readout_modes() == {1: "EM_10MHz_10MHz", 2: "EM_10MHz_5MHz",
                                          3: "EM_10MHz_2MHz", 4: "EM_20MHz_10MHz",
                                          5: "EM_20MHz_5MHz", 6: "EM_20MHz_2MHz"}
    simulator.analog_gain = 4
    assert camera.set_readout_mode(2)
    assert simulator.sent[-6:] == ["ld 2", *MODE_LOAD_COMMANDS]
    assert camera.get_analog_gain() == 1
    assert camera.get_readout_mode() == 2


def test_readout_mode_zeroes_the_em_gain_a_load_leaves(camera, simulator):
    """Whatever EM gain the mode brings, the register is 0 before the load counts as done."""
    simulator.loaded_em_raw = 3000
    assert camera.set_readout_mode(4)
    assert simulator.em_raw == 0
    assert camera.get_readout_mode() == 4


def test_readout_mode_fails_if_em_gain_stays_up(camera, simulator):
    """A register that does not read back 0 fails the load, so no readout follows it."""
    simulator.loaded_em_raw = 3000
    simulator.em_raw_writable = False
    assert not camera.set_readout_mode(4)
    assert camera.get_readout_mode() is None


def test_readout_mode_timeout_covers_the_logged_loads():
    """A mode load after power-up took 15.3 s; the timeout leaves room for it."""
    assert READOUT_MODE_TIMEOUT_S >= 1.5 * LONGEST_MODE_LOAD_S


def test_readout_mode_refused_while_reading(camera):
    """The camera refuses a mode load while reading out; the driver keeps the old mode."""
    camera.start()
    assert not camera.set_readout_mode(3)
    assert camera.get_readout_mode() == 1


def test_times_and_framerate(camera):
    """The nominal rate is set by the readout until the exposure is longer."""
    assert camera.get_readout_time() == pytest.approx(READOUT_TIME_MS)
    assert camera.get_framerate_nominal() == pytest.approx(NOVEMBER_FRAMERATE_HZ, abs=0.05)
    assert camera.set_exposure_time(10) and camera.set_waiting_time(2.5)
    assert camera.get_exposure_time() == 10.0
    assert camera.get_framerate_nominal() == pytest.approx(1000 / 12.5)


def test_trigger_and_shutter(camera, simulator):
    """Modes are set and read back as enum members."""
    assert camera.get_trigger_mode() is TriggerMode.INTERNAL
    assert camera.set_trigger_mode(TriggerMode.EXT_LOW_HIGH, 2)
    assert simulator.sent[-1] == "stm 1 2"
    assert camera.get_trigger_mode() is TriggerMode.EXT_LOW_HIGH
    assert camera.get_shutter_mode() is ShutterMode.CLOSE
    assert camera.set_shutter_mode(ShutterMode.OPEN)
    assert camera.get_shutter_mode() is ShutterMode.OPEN


def test_start_and_abort(camera):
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
    assert camera.get_temperatures() is None
    assert not camera.set_em_gain(1)
    assert not simulator.sent


def test_telemetry(camera):
    """Telemetry items are temperatures by component and the EM gain."""
    assert camera.get_atomic_value("ccd_temp") == 10.4
    assert camera.get_atomic_value("power_supply_temp") == 26.12
    assert camera.get_atomic_value("em_gain") == 1
    assert camera.get_atomic_value("nothing") is None
