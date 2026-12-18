# Changelog

All notable changes to this project are listed here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the project uses
[Semantic Versioning](https://semver.org/). The public API is the headers in
`include/embedded_sensor_codecs/`.

## [1.1.0] - 2026-12-18

### Added

- `sensirion_crc.h` with `sensirion_crc8`, the CRC-8 that Sensirion I2C
  sensors put after every data word (polynomial 0x31, init 0xFF, SPS30
  datasheet 6.2 and SEN6x datasheet 4.6).
- `sps30.h`, the Sensirion SPS30 I2C driver written from the SPS30
  datasheet version 2.0 (June 2023), sections 4 and 6. It covers every I2C
  command of table 8 with its execution time, starts measurement in the
  IEEE754 float format and decodes the ten measured values. A value whose
  float is NaN or infinite is empty, never a reading. `wake_up()` sends the
  wake-up command twice, the sequence the datasheet allows when the bus
  driver cannot send a bare start and stop. `Sps30Status` names the fan
  speed warning, laser error and fan error bits.
- `Rename` and two `resolve()` overloads in `module.h` that take a
  `std::array<Rename, R>`, so a board can give a module column another
  column name. Two sensors that measure the same quantity, such as the
  PMS5003T and SEN63C `ambient_temperature_c`, can then share one board.
  A rename of a column the module does not have
  (`module_rename_column_unknown`), of a column outside the selected
  segments (`module_rename_column_not_selected`) or two renames of one
  column (`module_rename_column_repeated`) stop the build.
- `slots_disjoint()` in `module.h`, a `consteval` check that no board
  column appears twice in several `Slots` tables, `kNoSlot` aside. A board
  can `static_assert` it over all its modules to catch a forgotten rename.
- Host tests for the SPS30 on a fake bus and for renames, and negative
  compiles for each new guard.

### Changed

- `sen6x_crc8` now calls `sensirion_crc8`. Its signature and results are
  the same.

## [1.0.0] - 2026-12-18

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

[1.1.0]: https://github.com/walkthru-earth/embedded-sensor-codecs/releases/tag/v1.1.0
[1.0.0]: https://github.com/walkthru-earth/embedded-sensor-codecs/releases/tag/v1.0.0
