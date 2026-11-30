"""Perform basic tests that need neither a camera nor the SDK."""
import ctypes

import pytest

from nuvu import NuvuCamera, sdk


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


def test_library_loaded_global(monkeypatch: pytest.MonkeyPatch):
    """Test libnuvu is loaded RTLD_GLOBAL so its plugins can resolve its nc:: symbols."""
    modes = []

    def recording_cdll(_path: str, mode: int = ctypes.DEFAULT_MODE) -> object:
        modes.append(mode)
        return object()

    monkeypatch.setattr(sdk.ctypes, "CDLL", recording_cdll)
    monkeypatch.setattr(sdk, "_is_mapped", lambda _name: False)
    sdk.load_library("/opt/NuvuCameras/lib/libnuvu.so")
    assert modes == [ctypes.RTLD_GLOBAL]


def test_library_refused_after_libstdcxx(monkeypatch: pytest.MonkeyPatch):
    """Test libnuvu is refused once a system libstdc++ is loaded ahead of it."""
    monkeypatch.setattr(sdk.ctypes, "CDLL", lambda *_args, **_kwargs: object())
    monkeypatch.setattr(sdk, "_is_mapped", lambda name: name == "libstdc++.so")
    with pytest.raises(OSError, match="before libstdc"):
        sdk.load_library("/opt/NuvuCameras/lib/libnuvu.so")


def test_library_reloaded_after_libstdcxx(monkeypatch: pytest.MonkeyPatch):
    """Test libnuvu loads again when it was mapped before libstdc++."""
    monkeypatch.setattr(sdk.ctypes, "CDLL", lambda *_args, **_kwargs: object())
    monkeypatch.setattr(sdk, "_is_mapped", lambda _name: True)
    assert sdk.load_library("/opt/NuvuCameras/lib/libnuvu.so") is not None
