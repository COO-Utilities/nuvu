# nuvu

Software for Nuvu Cameras EMCCD cameras (currently an HNu 128, SN06283454,
CCD60 128x128 detector, Camera Link through an EDT frame grabber).

## Layout

| Directory | Contents |
|-----------|----------|
| [python/](python/) | Low-level Python device driver (`nuvu` package) built on [hardware_device_base](https://github.com/COO-Utilities/hardware_device_base) |
| [shm/](shm/) | Shared memory driver (planned) |
| [vendor/](vendor/) | Material shipped with the camera: Linux SDK 4.2.1 installer, SDK manual and C examples, user guides, certificate of conformity |

Both drivers sit on top of the Nuvu SDK (`libnuvu`), which is installed from
`vendor/NuvuSW_4.2.1-Ubuntu_18.04.1-NuPixel.tgz` (see `installationGuide.pdf`
inside it). The SDK installs to `/opt/NuvuCameras`.
