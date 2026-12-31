# Changelog

All notable changes to this project are listed here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the project uses
[Semantic Versioning](https://semver.org/). The public API is the headers in
`include/embedded_sensor_codecs/`.

## [1.3.0]

The release date is on the [v1.3.0 release page][1.3.0-release].

This release names a SEN6x whose product type comes without `0x`, and
builds with GCC 13 again. Nothing was removed or renamed, and no function
signature changed.

### Upgrading from 1.2.0

- Change the pin to `v1.3.0`. Code that built with 1.2.0 needs no change to
  build.
- If you do not use `sen6x.h` or `i2c_scan.h`, no result changes except the
  version number in `version.h`.
- If you call `Sen6x::identify()` or scan for a SEN6x, read "Results that can
  differ" below. Only a sensor that sends its product type without `0x` is
  affected.
- If you call `activate_sht_heater()`, do not use its return as the sign that
  the heating is over. Poll `sht_heater_measurements()` every
  `kShtHeaterPollMs` until both values are set, then wait
  `kShtHeaterSettleMs` before the next start.
- A board that calls `assume_variant()` because `identify()` found no variant
  can keep that call.

### Results that can differ

For a SEN6x that sends its product type without `0x`.

- `Sen6x::identify()` names the variant. 1.2.0 left `variant` empty.
  `product_name` is now empty in that identity, because the name is read only
  when the type names no variant. Call `product_name()` if you need it.
- Commands of that variant that 1.2.0 refused with `NotSupported` now reach
  the sensor, such as `read_values()`, `read_raw_values()` and, on a SEN63C,
  `read_sen63c_values()`.
- `activate_sht_heater()` returns after 20 ms in place of 1300 ms when the
  sensor firmware is at or above the version in datasheet table 51. For the
  SEN63C that is 5.0.
- The 24 s CO2 conditioning window no longer applies to a SEN62, SEN65, SEN66
  or SEN68 found this way. It still applies to the SEN63C and SEN69C.
- `run_scan()` reports the member in place of variant 0 with
  `UnknownVariant`. When the board declared another SEN6x member, the outcome
  is now `Conflict`.

### Not verified

- One SEN63C with sensor firmware 5.2 sent its product type without `0x` on
  2026-12-21 UTC. The other five members were not measured.
- The fix passed host tests on a fake bus. It has not run on a board.

### Added

- `Sen6x::kProductTypePrefix`, the `0x` that datasheet table 43 prints before
  the 8 digits of each product type.

### Changed

These change development and CI only.

- The `dev` and `release` host presets use `clang++` on macOS and Linux. With
  the system GCC they failed to link on Fedora, which packages libasan and
  libubsan separately. CI runs both presets on macOS and Ubuntu.
- CI runs on Ubuntu 26.04, and the GCC host tests use GCC 13, 14 and 15.
- The macOS CI job uses Xcode 27 in place of 26.

### Fixed

- `sen6x.h`, and `i2c_scan.h` which includes it, compile with GCC 13 again.
  1.2.0 needed GCC 14 for them.
- `Sen6x::identify()` and `variant_from_product_type()` accept the product
  type without its leading `0x`, for every member. The datasheet prints
  `0x00085700` for the SEN63C, and Sensirion's drivers list `00085700`. Any
  other text still gives no variant.

## [1.2.0] - 2026-12-21

The first release since 1.0.0. A 1.1.0 was prepared but never tagged, so
its changes are listed here.

### Added

#### Plantower PMS

- `pms_frame.h` parses every Plantower frame that starts 0x42 0x4D, the 24,
  32 and 40 byte sizes, from a layout table checked at build time.
  `PmsVariant` (`Pmsx003` 1, `Pms5003t` 2, `Pms5003s` 3, `Pms5003st` 4,
  `Pms3003` 5), `pms_variant_name()`, `pms_layout()` and
  `pms_capabilities()`. `Parser(PmsVariant)` pins a layout, and
  `Parser(Model)` works as before.
- Plantower auto mode, `Parser{}` with `push(byte, PmsContext)`. The length
  word names the 24 and 40 byte layouts. `PmsDetector`, a constexpr
  project heuristic, tells the three 32 byte layouts apart from distinct
  updates after the 30 s settle time and an optional `PmsReference`
  temperature and humidity. Its states are `Pinned`, `Unknown`, `Locked`
  and `Fault` (`PmsDetection`), and data words 11 to 13 stay empty until it
  locks. `Parser::identify()` returns a `PmsIdentity` or a `PmsError`
  (`NoFrame`, `Undetermined`, `Fault`). Also `evidence()`,
  `reset_detection()` and `note_wake()`. It needs bench validation before
  anyone relies on it.
- `PmsEvidence` counters. `distinct_updates` counts frames that passed the
  distinct update gates since the last wake or reset. `against_pmsx003`,
  `against_pms5003t` and `against_pms5003s` count contradictions of each
  32 byte layout and stop at 255. `against_lock` counts contradictions of
  the locked layout since the lock. `reference_updates` counts distinct
  updates compared with a reference, and `reference_agreements` those that
  agreed with words 11 and 12 read as temperature and humidity.
- `Frame::values` (`PmsValues`, one optional per quantity),
  `Frame::variant` and the raw `length`, `data_words` and `words`. The 1.0
  fields `firmware_version` and `sensor_error` read 0 when the layout has
  no such byte (`Pms5003s`, `Pms3003`) or an auto mode parser has not
  locked the 32 byte layout. `Frame::values.error_code` is empty when
  unknown.
- Failure counters in the new modes. An auto mode parser accepts the
  length words 20, 28 and 36, and a pinned one only its variant's length.
  A length word of 4 is a length failure outside an answer window. Inside
  one, a length 4 candidate with another command byte is a length failure,
  and one with a bad sum is a checksum failure that leaves the window open.
- Plantower passive mode encoders `encode_read_passive()`,
  `encode_set_mode()`, `encode_sleep()` and `encode_wake()` for 0xE2, 0xE1
  and 0xE4.
- The 8 byte Plantower command answer (PTQ3004 V1.0 section 16 item 3).
  `Parser::note_command_sent()` opens an answer window after a 0xE1 or
  0xE4 command, `pms_command_expects_answer()` tells which commands open
  one, and `Parser::answer_expected()` is true while it is open. The window
  takes one answer with the command's own command byte and closes after it
  or after `kAnswerWindowBytes` (88) pushed bytes. `command_answers()`
  counts good sum answers accepted inside a window, at most one per
  `note_command_sent()`, and `last_answer()` keeps the latest as a
  `PmsCommandAnswer`.
- `check_variant()` and `VariantCheck` in `pms_status.h`. A variant the
  parser has not locked is `Pending`, never `Unsupported`.

#### Sensirion particulate matter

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
- `Sps30Variant`, `sps30_variant_name()`, `sps30_capabilities()`,
  `Sps30Identity`, `Sps30::kAddresses` and `Sps30::identify()`, with
  `Sps30Error::UnknownProduct` (6).
- SPS30 firmware gating. `identify()` and `version()` keep the firmware
  version they read, and a failed `identify()` forgets it. With a version
  stored, `sleep()`, `wake_up()` and `clear_device_status()` return
  `Sps30Error::NotSupported` (7) on firmware below 2.0 and
  `read_device_status()` below 2.2, with no bus traffic (SPS30 datasheet
  table 8). An SPS30 whose version is not stored sends every command.
  `Sps30Command::min_firmware`, `firmware()` and `supports()`.
- `sen5x.h`, a driver for the Sensirion SEN50, SEN54 and SEN55 with
  `identify()`, `sen5x_variant_name()`, `sen5x_capabilities()`, measured,
  PM and number concentration and raw values, status, fan cleaning and
  device reset. A command the member does not list returns
  `Sen5xError::NotSupported` with no bus traffic. A `static_assert` checks
  that each `kSen5xDescriptors` row has the bit of its own variant, that no
  variant repeats and that the members agree with `kSen5xAllMembers`.
- SEN5x firmware gating. `Sen5x::read_pm_values()` (0x0413) returns
  `NotSupported` with no bus traffic unless `identify()` or
  `firmware_version()` has stored a firmware version above 0.7, as the
  "Read Mass and Number Concentrations" note says. A `Sen5x` built with its
  member calls `firmware_version()` first. `Sen5xCommand::min_firmware`
  and `firmware()`.
- `sensirion_0x69.h` with `identify_sensirion_0x69()`, which tells an SPS30
  from a SEN5x member at their shared address 0x69. A `first` hint lets a
  board that knows its sensor send only that sensor's commands. The notes
  on a register device at 0x69 in `sensirion_0x69.h`, `sen5x.h`, `sps30.h`
  and `i2c_scan.h` say what the BMI270 datasheet revision 1.6 states about
  a write at 0xD0 and what it leaves open.
- `sen6x.h` covers the whole SEN6x family (SEN62, SEN63C, SEN65, SEN66,
  SEN68, SEN69C). `Sen6xVariant`, `sen6x_variant_name()`, `Sen6xQuantity`,
  `Sen6xField`, `Sen6xLayout` and `Sen6x::kLayouts` with one build time
  checked descriptor per variant, `Sen6xCapabilities`,
  `Sen6xCommandGroups`, `Sen6xFirmwareGates` and `Sen6x::kAddresses`.
  `identify()` reads the product type, once more on failure, with a
  product name fallback, and fills `Sen6xIdentity` with the serial number
  and firmware version when they read. `assume_variant()`, `variant()`,
  `firmware()`, `read_values()`, `read_raw_values()`, `decode_values()`,
  `decode_raw_values()` and `decode_measured<V>()` with per variant types
  and sentinels. `activate_sht_heater()`, `sht_heater_measurements()`,
  `perform_co2_factory_reset()` and `stop_after_warm_reboot()`. Per variant
  status masks with `gas_error()`, `hcho_error()`, `co2_2_error()`,
  `any_error()` and `Sen6x::variant_error()`. The NOx, HCHO, VOC and SEN66
  CO2 first value and start-up times. `Sen6xVersion` comparison operators.
- SEN6x command gating. After `identify()` or `assume_variant()` a command
  the variant does not list, or one below its firmware threshold, returns
  `Sen6xError::NotSupported` with no bus traffic. The 24 s CO2
  conditioning window applies to SEN63C, SEN69C and a sensor whose variant
  is not known, as datasheet 4.8.1 says. `Sen6x::read_sen63c_values()`
  returns `NotSupported` once another variant is identified or assumed, or
  once `identify()` finds a family member of unknown variant.

#### CO2

- `scd4x.h`, a Sensirion SCD40, SCD41 and SCD43 I2C driver. `identify()`
  reads the serial number and the member from get_sensor_variant.
  `prepare_after_warm_boot()` brings a sensor left measuring or asleep back
  to idle first, and sends no `wake_up` once an SCD40 is known.
- `Scd4x::assume_variant()` and `Scd4x::variant()`. The driver keeps the
  member that `identify()` or `assume_variant()` found, as `Sen6x` does,
  and a failed `identify()` forgets it.
- `Scd4x::measure_single_shot()` and `measure_single_shot_rht_only()`
  return `Scd4xError::NotSupported` (9) with no bus traffic for an SCD40
  and for a driver that has not identified or assumed a member. Datasheet
  version 1.7 table 9 lists the single shot group for the SCD41 and SCD43
  only, so call `identify()` or `assume_variant()` first.
- `scd30.h`, a Sensirion SCD30 I2C driver with float decode. The SCD30
  needs I2C clock stretching up to 150 ms and no repeated start.
- `senseair_s8.h`, Senseair S8 Modbus RTU request encoders, a streaming
  reply parser with the Modbus CRC-16 and `identify()` from input registers
  26 to 31. `SenseairS8Parser::crc_failures()` counts replies dropped for a
  bad CRC, and `format_failures()` bytes that could not start a reply.
- `mhz19.h`, Winsen MH-Z19B and MH-Z19C request encoders per documented
  command and a streaming CO2 reply parser. `identify()` returns
  `NotIdentifiable`. `Mhz19Parser::checksum_failures()` counts replies with
  a bad checksum, and `format_failures()` bytes that could not start a 0x86
  reply.

#### Gas

- `sgp4x.h`, an I2C driver for the Sensirion SGP40 and SGP41 with raw VOC
  and NOx ticks, compensation inputs, SGP41 conditioning, self test, heater
  off and the serial number. The caller names the part, because no
  documented read tells them apart, and `identify()` returns the serial
  either way. The VOC and NOx Index need Sensirion's separately licensed
  Gas Index Algorithm and are out of scope.
- `sfa30.h`, a driver for the Sensirion SFA30 formaldehyde sensor over I2C,
  and over UART with SHDLC frame encoders and a streaming parser.
  `Sfa30UartParser::checksum_failures()` counts frames with a bad checksum,
  and `framing_failures()` frames with bad stuffing, a wrong length byte,
  too few bytes or too many.
- `ens160.h`, an I2C register driver for the ScioSense ENS160 at 0x52 or
  0x53 with AQI, TVOC, eCO2, status and validity flags, compensation inputs
  and raw resistances.

#### Temperature and humidity

- `sht4x.h`, `sht3x.h`, `sht2x.h`, `hdc1080.h` and `aht2x.h`, I2C
  temperature and humidity codecs for Sensirion SHT4x, SHT3x and SHT2x, TE
  HTU21D, Silicon Labs Si7013, Si7020 and Si7021, TI HDC1080 and HDC1050,
  and Aosong AHT10, AHT20 and AHT21, written from their datasheets.
- `Sht4x::kSerialWaitMs` is 10 ms. The datasheet gives no time for 0x89,
  and Sensirion's embedded-i2c-sht4x and Adafruit_SHT4x both wait 10 ms.
- `Sht2x::identify()` returns `Sht2xError::ZeroId` (10) for an electronic
  id of 14 zero bytes, which passes every CRC with init 0x00. The
  `Sht2x::temperature_c()` comment says that a Si70xx zero word decodes as
  -46.85 C and how `measure()` still catches a bus held low.
- `climate_identify.h` with `identify_0x40()`, `identify_0x44()`,
  `identify_0x45()` and `identify_0x46()`, which name the family at a
  shared address with read-only commands, and `climate_common.h` with
  `ClimateIo` and `climate_crc8()`. `identify_0x40()` returns
  `Unrecognized` for an all zero SHT2x id, and its note on an INA219 at
  0x40 says what is proven and what is not.

#### Bosch Sensortec

- `bosch_common.h`, `bme280.h`, `bme68x.h`, `bmp3xx.h`, `bmp5xx.h` and
  `bosch_identify.h`, codecs for the Bosch BMP280, BME280, BME680, BME688,
  BMP388, BMP390, BMP581 and BMP585, written from the datasheets. Gas
  resistance in ohms for the BME68x, with no BSEC and no IAQ index.
  `Bmp5xx::configure()` sets the DSP_CONFIG shadow select bits when a
  filter is on, so `read()` returns filtered data.
- Calibration checks. `parse_calibration()` of `Bme280`, `Bme68x` and
  `Bmp3xx` returns `std::expected`, and it and `read_calibration()` return
  `InvalidCalibration` (`Bme280Error` 7, `Bme68xError` 10, `Bmp3xxError`
  8) when par_t1 or par_p1 (par_t1 or par_t2 on the BMP3xx) reads 0x0000 or
  0xFFFF, or the BME280 humidity block is blank, a project heuristic.
  `Bme280::read_calibration()` reads the status register first and returns
  `Bme280Error::NvmCopying` (8) while `im_update` is set (BMP280 4.3.3,
  BME280 5.4.4).
- Range rule. The Bosch `decode()` calls report a temperature or pressure
  only inside the datasheet operating range widened by 5 °C and 50 hPa,
  -45 to 90 °C and 250 to 1150 hPa, or 250 to 1300 hPa on the BMP3xx and
  BMP5xx, and set `out_of_range` in `Bme280Values`, `Bme68xValues`,
  `Bmp3xxValues` and `Bmp5xxValues` when they drop one. A temperature out
  of range also drops the pressure and humidity computed from it. Humidity
  is clamped to 0 to 100 %RH. The range constants live in
  `bosch_common.h` and on each class. The Bosch BME280 and BMP3 Sensor
  APIs clamp temperature and pressure instead, which hides a fault, and
  the BME68x and BMP5 APIs do not check them.
- `Bme68x::encode_forced()` refuses a heater target above 400 °C with
  `Bme68xError::HeaterTargetTooHigh` (11), and `heater_resistance_code()`
  returns empty there. The Bosch Sensor API caps the target to 400 °C
  (bme68x.c lines 997 to 999). The `bme68x.h` notes on the heater formula
  and on the skipped value give the measured difference to the floating
  point formula and the conflict between the datasheet tables and text.
- `Bmp3xx::period_holds_conversion()`. `Bmp3xx::configure()` refuses a
  normal mode period equal to the conversion time, as the Bosch Sensor API
  does, and `fastest_odr()` picks the next slower rate in that case.
- `identify_bosch()` names the Bosch family and variant at 0x46, 0x47, 0x76
  and 0x77 from register reads, returns `Ambiguous` when two id registers
  both name a part, and confirms a BMP5xx with REV_ID. Each read writes its
  register number first, so never probe where a TCA9548A or compatible
  switch may sit at 0x76 or 0x77, or where an SHT4x may sit at 0x46.

#### I2C scan planner

- `i2c_scan.h`. `plan_scan()` builds an ordered scan of one I2C bus from a
  `ScanBoard`, skips each risky or unknown pair with a typed
  `ScanSkipReason`, and runs at build time. Its identify steps change no
  setting. They send only the register pointers and read commands their
  reads need. The optional SCD4x and SEN6x warm-boot prepares are the steps
  that change a sensor's mode, and they stop its measurement. An empty
  `ScanBoard` probes nothing. `run_scan(plan, io)` reports each part with
  its member, serial and firmware, and `Ambiguous` or `Conflict` instead of
  a guess. `ScanHazard` has the values 1 to 10, from `I2cSwitch` to
  `ByteRegisterPart`, and `kScanTable` lists every address and family pair
  with its hazards.
- `ScanHazard::ByteRegisterPart` (10), an 8 bit register part such as the
  NXP PCA9685, which any address from 0x40 to 0x7F may hold. Every row
  whose helper writes a byte after the first one carries it, at 0x40, 0x41,
  0x44, 0x45, 0x59, 0x5D, 0x61, 0x62, 0x69 and 0x6B, the SCD30 probe at
  0x61 included. A PCA9685 takes the SHT3x id command 0x36 0x82 as a write
  of 0x82 to LED12_ON_L. At 0x61 it does not acknowledge the SCD30 pointer
  0xD1, a reserved register, but another 8 bit register part may take it.
  A board without such a part lists it in `absent`. The
  GpioExpander, Mcp4725Dac, RegisterCodec and Imu hazards each name one
  checked part, and `ByteRegisterPart` covers the other 8 bit register
  parts at those addresses. The 0x47 row carries `UncheckedNeighbour`,
  because `bosch_identify.h` did not survey other parts there.
- `I2cScanIo::millis`, a monotonic millisecond clock. `run_scan()` needs it
  only for a plan with the SEN6x warm boot step, and keeps the time of that
  stop in `ScanReport::sen6x_stopped_ms`.
- `ScanPlanError` and `ScanRunError` (`IoUnset` 1, `ClockUnset` 2) with
  `scan_plan_error_name()` and `scan_run_error_name()`.

#### LTR-553, MAX17048 and modules

- `Ltr553::identify()`, a read-only check of the PART_ID part number 0x9
  and MANUFAC_ID 0x05 that returns
  `std::expected<Ltr553Identity, Ltr553Error>`. A match names the LTR-553
  or LTR-559, which share their id bytes. `Ltr553Error::UnknownRevision`
  for a revision other than 0x2, `Ltr553::kAddresses` and the id register
  constant `kRegManufacturerId`.
- `Max17048::kAddresses`. The MAX17048 has no id register, so the scan
  planner only confirms a declared part.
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

#### Tests and build

- Host tests on fake buses for every new header and for the module
  renames, and negative compiles for each new build time guard and dropped
  result. Tests also pin the SFA30
  UART buffer bound in a constant expression, every cell of SHT3x table
  10, the SCD30 data ready word 1, the ENS160 rounding to the nearest step,
  the 0x44 and 0x45 helpers when one family NACKs and the other fails
  another way, the PMS settle time, the BME68x gas_valid check, the 8-bit
  heater code limit, both BME68x pressure division orders, BME68x pressure
  above 1065 hPa where the Bosch API overflows int32, nonzero BME280
  dig_H3, BME68x par_h3 and BMP3xx PAR_P4, and the overflow checks of
  `bosch_detail::Checked`. Each such guard was broken on purpose and a
  test failed.
- The negative compile tests run the compiler in the C locale, so GCC
  quotes with ASCII and the expected diagnostics do not depend on the
  locale.
- `examples/basic` compiles every public header, so the ESP-IDF build in CI
  checks each of them with the Xtensa toolchain. Its `idf_component.yml`
  gives `version: "*"` next to `override_path`, as the Espressif led_strip
  example does.

### Changed

- New error values in enums that 1.0.0 shipped. `Sen6xError` gains
  `UnknownVariant` (9) and `NotSupported` (10), and `Ltr553Error` gains
  `UnknownRevision` (5). A switch over one of them needs the new case.
- Until `identify()` or `assume_variant()` is called, the `Sen6x` commands
  that 1.0.0 had are not gated and the 24 s CO2 window applies as before.
  The new calls that need a known variant return `NotSupported` with no
  bus traffic until then. These are `read_values()`, `read_raw_values()`
  and `perform_co2_factory_reset()`, and `sht_heater_measurements()`, which
  also needs a known firmware version. The new `activate_sht_heater()` is
  not gated and waits the 1300 ms of older firmware until the variant and
  firmware are known.
  `sen6x_crc8` now calls `sensirion_crc8`. Its signature and results are
  the same.
- `Frame` holds the new fields and `Parser` a 40 byte buffer and the
  detector, so both are larger than in 1.0.0. A parser built with `Model`
  and never given a command returns the same frames and counters as
  1.0.0, which `test_pms_answer` checks against a copy of the 1.0.0 parser.
- `pms_status.h` includes `pms_frame.h` for `check_variant()`.
- `Ltr553::kRegPartId`, `kPartId` and `kManufacturerId` are public.
- `NOTICE` names every vendor whose datasheets the headers cite, as
  `THIRD_PARTY_NOTICES.md` and `AGENTS.md` do.
- The `idf_component.yml` description and tags name every family now
  covered.

### Fixed

- `sen6x.h` built with GCC 16 at -O3 with ASan and UBSan raised
  -Wmaybe-uninitialized on the optional CO2 start time. It and the new
  variant member are plain value-initialized fields now, with no change in
  behaviour or API.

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

[1.3.0]: https://github.com/walkthru-earth/embedded-sensor-codecs/compare/v1.2.0...v1.3.0
[1.3.0-release]: https://github.com/walkthru-earth/embedded-sensor-codecs/releases/tag/v1.3.0
[1.2.0]: https://github.com/walkthru-earth/embedded-sensor-codecs/compare/v1.0.0...v1.2.0
[1.0.0]: https://github.com/walkthru-earth/embedded-sensor-codecs/releases/tag/v1.0.0
