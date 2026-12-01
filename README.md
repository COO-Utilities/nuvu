# nuvu

Software for Nuvu Cameras EMCCD cameras (currently an HNu 128, SN06283454,
CCD60 128x128 detector, Camera Link through an EDT frame grabber).

## Layout

| Directory | Contents |
|-----------|----------|
| [python/](python/) | Low-level Python device driver (`nuvu` package) built on [hardware_device_base](https://github.com/COO-Utilities/hardware_device_base) |
| [configs/](configs/) | Example camera config (expected serial, unit, channel, EM gain safety), read with `NuvuCamera.from_config()` |
| [shm/](shm/) | Shared memory driver (planned) |

Both drivers sit on top of the Nuvu SDK 4.12.0 (`libnuvu`), installed from
`NuvuSW_NuPixel_4.12.0_ubuntu-22.04_x86_64.tar.gz` (see `installationGuide.pdf` inside
it) into `/opt/NuvuCameras`. Its EDT plugin needs EDT PDV 6.2.1.

See [python/README.md](python/README.md) for usage, configuration and the EM gain safety
checks.
