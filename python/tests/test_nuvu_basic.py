"""Perform basic tests that need neither a camera nor the SDK."""
from nuvu import NuvuCamera


def test_not_connected():
    """Test not connected."""
    camera = NuvuCamera(log=False)
    assert not camera.connected


def test_not_initialized():
    """Test isn't initialized."""
    camera = NuvuCamera(log=False)
    assert not camera.initialized


def test_connection_fail_without_sdk():
    """Test connection failure when libnuvu can't be loaded."""
    camera = NuvuCamera(log=False, lib_path="/nonexistent/libnuvu.so")
    camera.connect()
    assert not camera.connected
    assert camera.status != 0


def test_command_requires_connection():
    """Test SDK calls are refused while disconnected."""
    camera = NuvuCamera(log=False)
    assert not camera.set_exposure_time(10.0)
    assert camera.get_temperature() is None


def test_unknown_atomic_value():
    """Test unknown telemetry item."""
    camera = NuvuCamera(log=False)
    assert camera.get_atomic_value("bogus") is None
