# Changelog

All notable changes to this project are listed here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the project uses
[Semantic Versioning](https://semver.org/). The public API is the headers in
`include/embedded_sensor_codecs/`.

<!-- Not tagged yet. At release, replace Unreleased with the date and point
the link below at the tag. -->

## [1.0.0] - Unreleased

Not tagged yet. The owner decides the tag.

### Added

- First release, taken from the board-neutral sensor code of
  [opensensor-space-firmware](https://github.com/walkthru-earth/opensensor-space-firmware)
  at commit `d6941703c8fd32178350dc23b806dfa722454d8b`
  (`firmware/common/sensors/src/` and the init error and `resolve()` parts of
  `firmware/common/logger/src/os_sensor_module.h`).
- `pms_frame.h`, the Plantower PMSA003 and PMS5003T 32-byte frame parser.
  `push(byte)` returns `std::optional<Frame>` in place of the firmware
  `bool push(byte, Frame &)`.
- `pms_status.h`, the Plantower row status rule (missing, warming, stale,
  sensor error, valid) and the rewake after a silence. Unchanged apart from
  the namespace.
- `sen6x.h`, the Sensirion SEN6x I2C driver with CRC-8, SEN63C measured
  values, number concentrations, status, identity text, configuration writes
  and the 24 s CO2 conditioning window. Unchanged apart from the namespace.
- `ltr553.h`, the LTR-553ALS-WA driver. The bus callback takes
  `std::span<std::uint8_t>`, and `begin()` returns
  `std::expected<void, Ltr553Error>` in place of `bool`.
- `max17048.h`, the MAX17048 fuel gauge driver. The bus callbacks take
  `std::span`. `read_version()` returns
  `std::expected<std::uint16_t, Max17048Error>`. `clear_reset_indicator()`
  returns `std::expected<Max17048ResetIndicator, Max17048Error>`, and
  `clear_result_name()` gives the same words as the firmware enum did.
- `module.h`, with `InitErrorCode`, `init_error()`, `Slot`, `kNoSlot` and
  both `resolve()` overloads of the OpenSensor sensor module contract.
- Host tests with ASan and UBSan in Debug and Release, ported from the
  firmware host tests, plus negative compiles, and an ESP-IDF 6.1.1 build of
  `examples/basic` for ESP32-S3 in CI.

[1.0.0]: https://github.com/walkthru-earth/embedded-sensor-codecs/commits/main
