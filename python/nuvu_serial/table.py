"""The camera's command table (commands.toml): what each setting sends and what it costs."""
from __future__ import annotations

import tomllib
from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum
from importlib import resources
from typing import Any, Final

TABLE_FILE: Final = "commands.toml"


class Apply(StrEnum):
    """What applying a setting costs while the camera streams."""

    LIVE = "live"
    RESTART = "restart"


class Source(StrEnum):
    """Where a command is known from."""

    OBSERVED = "observed"
    ANNOUNCED = "announced"
    CAMSTACK = "camstack"
    NONE = "none"


@dataclass(frozen=True)
class Setting:
    """One row of the table: a setting's commands and what applying it costs."""

    name: str
    reply: str
    apply: Apply
    source: Source
    get: str | None = None
    set: str | None = None
    resets: tuple[str, ...] = ()


@dataclass(frozen=True)
class FrameGeometry:
    """The grabber buffer the camera fills and where its image sits in it."""

    buffer_bytes_lines: tuple[int, int]
    data_region: tuple[int, int, int, int]
    pixel_depth: int
    taps: int
    camera_link_mode: str


@dataclass(frozen=True)
class CommandTable:
    """Every setting, the one-shot commands and the frame geometry."""

    settings: Mapping[str, Setting]
    commands: Mapping[str, str]
    frame: FrameGeometry

    def setting(self, name: str) -> Setting:
        """Return the named setting.

        :raises KeyError: if the table has no such setting
        """
        return self.settings[name]

    def restarting(self) -> frozenset[str]:
        """Names of the settings that need the acquisition and the grabber restarted."""
        return frozenset(name for name, row in self.settings.items() if row.apply is Apply.RESTART)


def load_table(text: str | None = None) -> CommandTable:
    """Load the command table, the packaged one unless text is given.

    :raises ValueError: if a row is malformed
    """
    if text is None:
        text = resources.files(__package__).joinpath(TABLE_FILE).read_text(encoding="utf-8")
    document = tomllib.loads(text)
    try:
        settings = {name: _setting(name, row) for name, row in document["settings"].items()}
        frame = document["frame"]
        width_bytes, lines = _ints(frame["buffer_bytes_lines"], 2)
        offset_x, offset_y, width, height = _ints(frame["data_region"], 4)
        geometry = FrameGeometry(
            buffer_bytes_lines=(width_bytes, lines),
            data_region=(offset_x, offset_y, width, height),
            pixel_depth=int(frame["pixel_depth"]),
            taps=int(frame["taps"]),
            camera_link_mode=str(frame["camera_link_mode"]))
        commands = {str(key): str(value) for key, value in document["commands"].items()}
    except (KeyError, TypeError) as error:
        raise ValueError(f"malformed command table: {error!r}") from error
    return CommandTable(settings=settings, commands=commands, frame=geometry)


def _setting(name: str, row: Mapping[str, Any]) -> Setting:
    unknown = set(row) - {"get", "set", "reply", "apply", "resets", "source"}
    if unknown:
        raise ValueError(f"setting {name}: unknown keys {sorted(unknown)}")
    return Setting(name=name, reply=str(row["reply"]), apply=Apply(row["apply"]),
                   source=Source(row["source"]), get=row.get("get"), set=row.get("set"),
                   resets=tuple(row.get("resets", ())))


def _ints(values: Any, count: int) -> tuple[int, ...]:
    if len(values) != count:
        raise ValueError(f"expected {count} integers, got {values!r}")
    return tuple(int(value) for value in values)
