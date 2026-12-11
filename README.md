# nuvu

[![TeamCity](https://img.shields.io/github/checks-status/COO-Utilities/nuvu/main?label=TeamCity)](http://plum.caltech.edu:8112/buildConfiguration/CooUtilities_nuvu) [![version](https://img.shields.io/github/v/tag/COO-Utilities/nuvu?sort=semver&label=version)](https://github.com/COO-Utilities/nuvu/tags) ![python](https://img.shields.io/badge/python-%E2%89%A53.12-blue) <!-- teamcity-status -->

Software for Nuvu Cameras EMCCD cameras (currently an HNu 128, SN06283454,
CCD60 128x128 detector, Camera Link through an EDT frame grabber).

## Layout

| Directory | Contents |
|-----------|----------|
| [python/](python/) | Low-level Python device drivers built on [hardware_device_base](https://github.com/COO-Utilities/hardware_device_base): `nuvu` (Nuvu SDK) and `nuvu_serial` (Camera Link serial, no SDK) |
| [configs/](configs/) | Example camera config `example.toml` for `NuvuCamera.from_config()` |
| [shm/](shm/) | Shared memory driver (planned) |

The `nuvu` driver sits on top of the Nuvu SDK 4.12.0 (`libnuvu`), installed from
`NuvuSW_NuPixel_4.12.0_ubuntu-22.04_x86_64.tar.gz` (see `installationGuide.pdf` inside
it) into `/opt/NuvuCameras`. Its EDT plugin needs EDT PDV 6.2.1. `nuvu_serial`
needs only EDT PDV (libpdv and initcam).

See [python/README.md](python/README.md) for usage, configuration and the EM gain safety
checks.
