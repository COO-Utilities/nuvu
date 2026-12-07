"""Test the packaged command table."""
import pytest

from nuvu_serial.table import Apply, Source, load_table

SAMPLE_VALUES = {"value": 1, "mode": 0, "images": 1}


def test_packaged_table_loads():
    """The table ships with the package and describes the 1x1 readout."""
    table = load_table()
    assert table.frame.buffer_bytes_lines == (256, 134)
    assert table.frame.data_region == (0, 4, 128, 130)
    assert table.commands["status"] == "ss"


def test_restarting_settings():
    """Settings that change the readout itself need the acquisition restarted."""
    assert load_table().restarting() == {"trigger_mode", "analog_gain", "analog_offset",
                                         "readout_mode", "binning"}


def test_every_setter_formats():
    """Each set template takes the values the driver passes."""
    for setting in load_table().settings.values():
        if setting.set is not None:
            assert "{" not in setting.set.format(**SAMPLE_VALUES)


def test_readout_mode_resets_gains():
    """Loading a readout mode resets EM and analog gains, so callers reapply them."""
    setting = load_table().setting("readout_mode")
    assert setting.apply is Apply.RESTART
    assert {"em_gain", "em_gain_raw", "analog_gain"} <= set(setting.resets)


def test_unverified_commands_are_marked():
    """Commands not yet seen on this camera say where they come from."""
    assert load_table().setting("em_gain").source is Source.CAMSTACK


def test_unknown_key_is_refused():
    """A typo in a row is an error, not a silently ignored key."""
    text = """
[settings.exposure_time]
get = "se"
reply = "number"
apply = "live"
source = "observed"
sett = "se {value}"
"""
    with pytest.raises(ValueError, match="unknown keys"):
        load_table(text)


def test_missing_section_is_refused():
    """A table without its frame geometry is malformed."""
    with pytest.raises(ValueError, match="malformed"):
        load_table("[settings]\n[commands]\n")
