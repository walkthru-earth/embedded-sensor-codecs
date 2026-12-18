# Third-party notices

This repository contains no third-party code, so no third-party license
applies to it. All of it is Walkthru.Earth code under CC-BY-4.0, see
[`LICENSE`](LICENSE) and [`NOTICE`](NOTICE).

When a third-party file is added, list it in the first table with its
license, copyright and upstream version, keep its own license text and
headers next to it, and change `license` in `idf_component.yml` to an SPDX
expression that names both licenses.

## Third-party code

| Component | Location | License | Copyright |
| :--- | :--- | :--- | :--- |
| None | | | |

## Origin of every file

Audited on 2026-12-18. Each source file was first written in the
[opensensor-space-firmware](https://github.com/walkthru-earth/opensensor-space-firmware)
repository by Walkthru.Earth and copied here from its commit
`d6941703c8fd32178350dc23b806dfa722454d8b`. The git history of each firmware
file shows no import from another project, and the firmware
`THIRD_PARTY_NOTICES.md` lists none of them.

| File here | Firmware source | First firmware commit | Written from |
| :--- | :--- | :--- | :--- |
| `include/embedded_sensor_codecs/pms_frame.h`, `src/pms_frame.cpp` | `firmware/common/sensors/src/pms_frame.h`, `pms_frame.cpp` | `647c9a6` (2026-09-08, in the CoreS3 sketch), moved in `b740a68` | Plantower PMSA003 and PMS5003T datasheets |
| `include/embedded_sensor_codecs/pms_status.h` | `firmware/common/sensors/src/pms_status.h` | `75ab4a4` (2026-11-18) | OpenSensor row status rule, no external source |
| `include/embedded_sensor_codecs/sen6x.h` | `firmware/common/sensors/src/os_sen6x.h` | `95f69f5` (2026-11-17) | Sensirion SEN6x datasheet version 1.0, sections 4.3 to 4.8. No Sensirion driver code |
| `include/embedded_sensor_codecs/ltr553.h` | `firmware/common/sensors/src/os_ltr553.h` | `a02cb8e` (2026-09-08) | Lite-On LTR-553ALS-WA datasheet Rev 1.0 |
| `include/embedded_sensor_codecs/max17048.h` | `firmware/common/sensors/src/os_max17048.h` | `d2a840c` (2026-10-16) | Analog Devices MAX17048/MAX17049 datasheet |
| `include/embedded_sensor_codecs/module.h` | parts of `firmware/common/logger/src/os_sensor_module.h` | `9478602` (2026-10-26) | OpenSensor plugin contract, no external source |
| `include/embedded_sensor_codecs/version.h`, `tests/`, `examples/`, build files and docs | written for this repository, tests ported from the firmware `tools/test_*.cpp` | | |

## Sensirion's own SEN63C driver

Sensirion publishes its C driver as
[Sensirion/embedded-i2c-sen63c](https://github.com/Sensirion/embedded-i2c-sen63c)
under BSD-3-Clause. Walkthru.Earth keeps an unmodified fork at
[walkthru-earth/embedded-i2c-sen63c](https://github.com/walkthru-earth/embedded-i2c-sen63c).
`sen6x.h` is a separate C++ implementation from the datasheet and takes no
code from either, so the BSD-3-Clause terms do not apply here.

## Datasheets

Datasheets are cited for facts such as register addresses, command ids,
scale factors and timings. Facts are not copied code.

| Part | Document |
| :--- | :--- |
| Plantower PMSA003, PMS5003T | Plantower product datasheets, 32-byte UART protocol |
| Sensirion SEN6x | SEN6x datasheet, version 1.0, October 2026 |
| Lite-On LTR-553ALS-WA | Datasheet Rev 1.0, as published by M5Stack for the CoreS3, https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/datasheet/core/K128%20CoreS3/LTR-553ALS-WA.PDF |
| Analog Devices MAX17048 | MAX17048/MAX17049 datasheet |
