# nuvu (Python driver)

Low-level Python driver for Nuvu Cameras EMCCD cameras (HNu series), built on
the Nuvu SDK (`libnuvu`) through ctypes.

## Features
- Detect and open cameras (auto-detect or explicit unit/channel)
- Readout modes, exposure/waiting time, trigger and shutter modes, binning
- EM gain (calibrated or raw), with a gain limit and a cold-detector guard; analog gain and offset
- Detector, controller, power supply, FPGA and heatsink temperatures; target temperature
- Single, multi-frame and continuous acquisition into numpy arrays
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

camera = NuvuCamera()
# or from a config file (expected serial, unit, channel, EM gain safety): ../configs/example.toml
# camera = NuvuCamera.from_config("../configs/example.toml")
print(camera.list_cameras())

camera.connect()                    # configured unit/channel, else auto-detect; selects readout mode 1;
                                    # the SDK also sets the camera's default target (-60 C)
camera.initialize(readout_mode=2)   # optional: another mode, see camera.get_readout_modes()

camera.set_target_temperature(-60)
print(camera.get_temperature("ccd"))

camera.set_exposure_time(100.0)     # ms; read timeout follows automatically
camera.set_em_gain(100)             # calibrated gain; needs an EM readout mode and a cold detector
                                    # at most camera.em_gain_limit (1000)
camera.set_shutter_mode("open")

images = camera.acquire(10)         # list of 128x128 uint16 arrays

# EM gain safety: above its minimum, EM gain is refused while the CCD is warmer than
# em_gain_max_ccd_temp (-30 C) or its temperature can't be read. Set it per instance:
#   NuvuCamera(em_gain_limit=1000, allow_raw_em_gain=False,
#              em_gain_requires_cold=True, em_gain_max_ccd_temp=-30.0)
camera.em_gain_requires_cold = False  # turn the cold guard off (logged as a warning)
camera.em_gain_requires_cold = True

# continuous acquisition
camera.start()                      # 0 images = continuous
frame = camera.read_image(chronological=True)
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

## Testing

Tests in `tests/` use a fake SDK and need no camera:

```bash
cd python
pip install ".[dev]"
python -m pytest
python -m pylint nuvu tests
python -m ruff check nuvu tests
python -m mypy                      # strict, configured in pyproject.toml
```
