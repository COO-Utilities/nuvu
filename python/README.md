# nuvu (Python driver)

Low-level Python driver for Nuvu Cameras EMCCD cameras (HNu series), in two packages:

- `nuvu`: built on the Nuvu SDK (`libnuvu`) through ctypes; controls the camera and takes images.
- `nuvu_serial`: controls the camera through its own serial command shell over the EDT
  grabber's Camera Link serial line, without the SDK, while another program (e.g. edttake)
  takes the images. See [Serial control](#serial-control-nuvu_serial).

## Features
- Detect and open cameras (auto-detect, explicit unit/channel, or from a config file)
- Readout modes, exposure/waiting time, trigger and shutter modes, binning
- EM gain (calibrated or raw), with a gain limit and a cold-detector guard; analog gain and offset
- Detector, controller, power supply, FPGA and heatsink temperatures; target temperature
- Single, multi-frame and continuous acquisition into numpy arrays
- Serial-only mode for an external frame grabber program: the SDK keeps control of the camera
  while the other program takes the images (`set_serial_only()`), and what that program's
  grabber must be set to (`get_frame_grabber_buffer_size()`, `get_frame_grabber_data_region()`,
  `get_readout_pixel_depth()`, `get_readout_tap_count()`, `get_camera_link_mode()`)
- Safe shutdown (controlled warm-up of the detector)

Times are in milliseconds and temperatures in Celsius, as in the SDK.

## Requirements

- Linux with the Nuvu SDK 4.12.0 installed (`NuvuSW_NuPixel_4.12.0_ubuntu-22.04_x86_64.tar.gz`).
  The driver looks for `libnuvu.so` in `$NUVU_LIB`, then `/opt/NuvuCameras/lib`,
  then the system library path. The user must be in the `nuvu-cameras` group
  created by the installer.
- Import `nuvu` before numpy: libnuvu fails if numpy's libstdc++ is loaded first.
- Python >= 3.12
- Base class from https://github.com/COO-Utilities/hardware_device_base (installed automatically)

The package imports without the SDK, so the unit tests run on any platform.

## Installation

```bash
cd python
pip install .
```

## Usage

```python
from nuvu import NuvuCamera

camera = NuvuCamera.from_config("../configs/example.toml")   # or NuvuCamera() for defaults
print(camera.list_cameras())

camera.connect()                    # configured unit/channel, else auto-detect;
                                    # selects readout mode 1, and the SDK sets the
                                    # camera's default target temperature (-60 C)
camera.initialize(readout_mode=2)   # optional: another mode, see camera.get_readout_modes()

camera.set_target_temperature(-60)
print(camera.get_temperature("ccd"))

camera.set_exposure_time(100.0)     # ms; read timeout follows automatically
camera.set_em_gain(100)             # calibrated gain; needs an EM readout mode, and is
                                    # refused until the CCD is cold (see EM gain safety)
camera.set_shutter_mode("open")

images = camera.acquire(10)         # list of 128x128 uint16 arrays

# continuous acquisition
camera.start()                      # 0 images = continuous
frame = camera.read_image(chronological=True)
frame = camera.read_frame()          # Frame(image, skipped): images overwritten before this read
camera.abort()

# telemetry through the base class interface
camera.get_atomic_value("ccd_temp")

# before powering off the camera
camera.prepare_shutdown()           # blocks until the detector is warm enough
camera.disconnect()
```

`get_atomic_value()` accepts any key of `camera.telemetry_items()`.

Any SDK function not wrapped here can be called on the open camera with
`camera._send_command("ncCamSomething", *args)`; it returns `True` on success,
and `camera._read_reply()` gives the SDK name of the last return code.

## Configuration

`NuvuCamera.from_config(path)` reads a TOML file; [../configs/example.toml](../configs/example.toml)
documents every key. All keys are optional and a missing key keeps the default below. An
unknown section or key, a value of the wrong type, or invalid TOML raises `ValueError`, so a
typo cannot silently drop a setting.

| Key | Constructor argument | Default | Meaning |
|---|---|---|---|
| `camera.serial_number` | `expected_serial` | none | `connect()` closes any other camera and stays disconnected |
| `camera.unit`, `camera.channel` | `unit`, `channel` | auto-detect | Board and channel `connect()` opens when called without arguments |
| `camera.nbr_buffers` | `nbr_buffers` | 4 | SDK loop buffers for acquisition |
| `em_gain.limit` | `em_gain_limit` | 1000 | Highest calibrated EM gain accepted |
| `em_gain.allow_raw` | `allow_raw_em_gain` | false | Accept raw (uncalibrated) EM gain |
| `em_gain.requires_cold` | `em_gain_requires_cold` | true | Turn the cold guard on |
| `em_gain.max_ccd_temp` | `em_gain_max_ccd_temp` | -30.0 | Warmest CCD temperature (C) that counts as cold |
| `sdk.log_dir` | `sdk_log_dir` | none (`~/.nuvu/Logs`) | Folder for the SDK's own logs, created if missing; relative to the working directory |

The same settings can be passed to the constructor as keyword arguments, for example
`NuvuCamera(expected_serial="SN06283454", em_gain_max_ccd_temp=-60.0)`. Settings that are
already parsed, such as a section of a daemon's YAML config with the same `camera` and
`em_gain` keys, go through `NuvuCamera.from_settings(mapping)` with the same checks.

The SDK takes its log folder only from the `NUVU_SDK_LOG_DIR` environment variable, and does
not create it. With `sdk.log_dir` set, the driver creates the folder and sets the variable for
its process before every use of the SDK. A service that cannot write the home folder (systemd's
`ProtectHome`) needs it: with the SDK's default, every `connect()` fails with
`NC_ERROR_FAILED_TO_MAKE_DIR`.

## EM gain safety

`set_em_gain()` refuses, without calling the SDK:

- calibrated gain above `em_gain_limit` (Nuvu: stay below 1000 unless photon counting);
- raw gain, unless `allow_raw_em_gain` is True;
- while the cold guard is on, any gain above its minimum when the CCD is warmer than
  `em_gain_max_ccd_temp`. A CCD temperature that cannot be read counts as warm. The default,
  -30 C, is the warmest temperature at which the SDK accepts calibrated EM gain on this camera.

Setting the minimum gain (as the camera reports it: 1 calibrated) is allowed even when warm, so
a safe state can bring the gain down. If the gain range cannot be read, the minimum is treated
like any other gain. The owner of an instance can switch the cold guard; each change is logged, and
switching it off is a warning:

```python
camera.em_gain_requires_cold = False   # take the safety off
camera.em_gain_requires_cold = True    # put it back
```

Every new instance starts from its constructor arguments or config, with the guard on by
default.

## Serial control (nuvu_serial)

`NuvuSerialCamera` speaks the camera's CCCPv3 shell through libpdv (`/opt/EDTpdv/libpdv.so`),
on its own handle beside the program that owns the channel's image DMA. It never imports
`nuvu`, so its process does not load libnuvu. It never reads images.

```python
from nuvu_serial import NuvuSerialCamera, ShutterMode

# The EDT board must be set up first: initcam -u 0 -c 0 -f <cfg with serial_term <0a 0d>>
camera = NuvuSerialCamera(expected_serial="SN06283454", board=0, channel=0)
camera.connect()            # loads the readout mode; writes no temperature target
camera.set_target_temperature(-60)
camera.set_shutter_mode(ShutterMode.OPEN)
camera.start()              # the grabber program takes the frames
...
camera.prepare_shutdown()   # stop, EM gain off, shutter closed, target -55 C
```

- `serial_line.py`: the reply format (lines, OK or ERROR, then a 16-bit checksum), the libpdv
  port, and `ChannelLock` (`/run/lock/nuvu_pdv<board>_<channel>.lock`), which keeps two
  programs off the same serial line. `connect()` takes it; bench tools take it too.
- `camera.py`: one method per setting, each sending its command inline with the camera's
  reply beside it. Commands not yet seen on this camera say so in a comment.
  `RESTART_SETTINGS` lists the settings that need the readout stopped while they change.
- The EM gain minimum zeroes the raw register (`sb 4 0`), which the camera accepts warm or
  cold. Higher gains use the calibrated command, refused above `em_gain_limit` and, with the
  cold guard on, while the CCD is warmer than `em_gain_max_ccd_temp`.
- Every readout mode load (`ld <mode>`, 5 s; 15 s the first time after power-up) is followed
  by the SDK's two sequencer uploads (`READOUT_SETUP`), then a `dsv` read back that checks
  them. They give the 128 x 134 line readout at 1.907712 ms (524.2 Hz) that every frame so
  far was taken with, and that `FRAME_BUFFER_BYTES_LINES` and `FRAME_DATA_REGION` describe.
  An upload is binary, as the SDK sends it: `ssva <count> <start>`, LF LF, a NUL, then the
  values as little-endian 16-bit words, through `pdv_serial_binary_command`. The camera
  refuses `ssva` sent as text.
- If connect fails after the expected camera has answered, the driver first stops the
  readout, zeroes the EM gain register and closes the shutter.
- The EDT config's `serial_term` ends each command: Nuvu's `nc_16cl.cfg` uses `<0a 0d>`. The
  driver does not run initcam: whoever owns the grabber sets up the board, before the grabber
  starts.
- No binning: it needs sequencer registers only Nuvu documents.
- `simulator.py`: `SimulatedCamera` answers like the camera, for tests without hardware.

## Testing

Tests in `tests/` use a fake SDK or the simulated serial shell and need no camera. They read
the examples in `../configs/`, so run them from a checkout of the repository:

```bash
cd python
pip install ".[dev]"
python -m pytest
python -m pylint nuvu nuvu_serial tests
python -m ruff check nuvu nuvu_serial tests
python -m mypy                      # strict, configured in pyproject.toml
```
