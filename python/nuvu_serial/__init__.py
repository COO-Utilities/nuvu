"""Nuvu camera control over Camera Link serial, without the Nuvu SDK.

Kept apart from the nuvu package, whose import loads libnuvu and its own C++ runtime: a
process that only talks to the camera over serial should not carry the SDK.
"""
from .camera import (
    FRAME_BUFFER_BYTES_LINES,
    FRAME_DATA_REGION,
    PIXEL_DEPTH,
    RESTART_SETTINGS,
    NuvuSerialCamera,
    ShutterMode,
    Temperature,
    TriggerMode,
)
from .serial_line import ChannelLock, ProtocolError

__all__ = [
    "FRAME_BUFFER_BYTES_LINES",
    "FRAME_DATA_REGION",
    "PIXEL_DEPTH",
    "RESTART_SETTINGS",
    "ChannelLock",
    "NuvuSerialCamera",
    "ProtocolError",
    "ShutterMode",
    "Temperature",
    "TriggerMode",
]
