# embedded-sensor-codecs

[![License: CC BY 4.0](https://img.shields.io/badge/License-CC_BY_4.0-lightgrey.svg)](https://creativecommons.org/licenses/by/4.0/)
[![C++23](https://img.shields.io/badge/C%2B%2B-23-blue.svg)](https://isocpp.org/)
[![ESP-IDF](https://img.shields.io/badge/ESP--IDF-6.1.1%20on%20ESP32--S3-red.svg)](https://docs.espressif.com/projects/esp-idf/)

Bus agnostic C++23 sensor codecs for ESP-IDF and host builds. Over callbacks you pass in, they parse Plantower PMS frames and tell the frame layouts apart, drive the Sensirion SEN5x, SEN6x, SPS30, SGP40, SGP41, SFA30, SCD4x and SCD30, the ScioSense ENS160, the Senseair S8 and Winsen MH-Z19 CO2 sensors, the Bosch BMP280, BME280, BME680, BME688, BMP388, BMP390, BMP581 and BMP585, the LTR-553 light sensor and the MAX17048 fuel gauge, and measure with the I2C temperature and humidity sensors Sensirion SHT4x, SHT3x and SHT2x, TE HTU21D, Silicon Labs Si7013, Si7020 and Si7021, TI HDC1080 and Aosong AHT10, AHT20 and AHT21. Read-only identify calls name the part at an address that several families share, and a scan planner turns a board description into an identify order for one I2C bus that skips each address where a probe could harm a part the board has not ruled out. They also map OpenSensor sensor module columns at build time, with board renames. Setup and command calls that can fail return `std::expected`. The LTR-553 and MAX17048 `read()` calls return a reading with validity flags, and the PMS parser returns `std::optional`. Nothing throws, allocates or owns a bus.

Built and maintained by **[Walkthru.Earth](https://walkthru.earth)** for the [OpenSensor](https://github.com/walkthru-earth/opensensor-space-firmware) environmental sensors, where this code ran first.

## Verification status

| Target | ESP-IDF | Status |
| :--- | :--- | :--- |
| ESP32-S3 | 6.1.1 (commit `051e4c4e`) | The only target CI builds. Bench evidence covers one SEN63C identity read, see below |
| Any other chip | | Not verified and not claimed |

The manifest has no `targets` list, as in [embedded-h3-location](https://github.com/walkthru-earth/embedded-h3-location), so the component manager and the registry do not limit the chip. That is not a claim of support. CI builds only for ESP32-S3, and the only dated bench record of this library is one identity read. On 2026-12-21 UTC version 1.2.0 ran on an ESP32-S3 (Waveshare ESP32-S3-ePaper-3.97) with one SEN63C, sensor firmware 5.2. The product type (0xD002) answered `00085700` and the product name (0xD014) `SEN63C`, idle and while measuring. Version 1.2.0 did not match that text to a variant, which is fixed since, and the fix itself has not run on a board. The record is [firmware issue 292](https://github.com/walkthru-earth/opensensor-space-firmware/issues/292#issuecomment-7930943594). The OpenSensor firmware builds its sensor drivers from this library. Other chips are not blocked, but nothing has built or run there.

CI builds `examples/basic` for ESP32-S3 in the `espressif/idf:v6.1.1` image pinned by digest, with `all_headers.cpp` including every public header at the SDK's default dialect, builds it again from a second checkout path and compares the images, and runs the host tests in Debug and Release with ASan, UBSan and the standard library assertions.

| Toolchain | Where it ran |
| :--- | :--- |
| GCC 13 (13.4 in CI), `-std=c++23`, the oldest GCC accepted | CI host tests on Ubuntu 26.04 |
| GCC 15.2.0 (`esp-15.2.0_20251204`), `-std=gnu++23` | ESP-IDF 6.1.1 example build, local and CI |
| GCC 14 and 15, `-std=c++23` | CI host tests on Ubuntu 26.04 |
| GCC 16.2.0 (Homebrew), `-std=c++23` | Local host tests on macOS in Release with ASan and UBSan, for 1.2.0 |
| Apple clang 21 with libc++, `-std=c++23` | Host tests on macOS, local and CI (Xcode 27) |
| Clang 21 with libstdc++, `-std=c++23` | CI host tests on Ubuntu 26.04 |
| Clang 23 with libstdc++ 16, `-std=c++23` | Local host tests on Fedora 45 |
| GCC 16.2.1, `-std=c++23` | Local host tests on Fedora 45 |

The headers need `__cpp_lib_expected >= 202211L`, the C++23 `std::expected`. libstdc++ defines that value from GCC 13 and libc++ from LLVM 17. Clang needs version 19 or later to use the one in libstdc++. Older libraries stop at the `#error` in `version.h`. LLVM 17.0.6 with libc++ was run locally on every header and all host tests. The table above lists the regular toolchains.

## What is in it

| Header | Part | What it does |
| :--- | :--- | :--- |
| `pms_frame.h` | Plantower PMS family with a 0x42 0x4D frame, PMS1003, PMS2003, PMS3003, PMS5003, PMS5003T, PMS5003S, PMS5003ST, PMS7003, PMS7003M, PMSA003, PMS9103M | Streaming parser for the 24, 32 and 40-byte UART frames with length and checksum counters, a per-variant layout table, capabilities per variant, passive mode and sleep command encoders and the 8-byte command answer, accepted only in a short window after the board notes the command it sent. Pin a variant, or let the parser detect it. The length word names the 24 and 40-byte variants. Within the 32-byte frame an evidence rule with an explicit unknown state leaves the ambiguous words empty until the other layouts are ruled out. A lock is the layout the heuristic favours, not proof, so pin the variant when the board knows it |
| `pms_status.h` | Plantower | Row status from a sighting (missing, warming, stale, sensor error, valid), frame age, the rewake after a silence and `check_variant()`, which never reports a variant still being detected as a model mismatch. All numbers are arguments |
| `sen6x.h` | Sensirion SEN62, SEN63C, SEN65, SEN66, SEN68, SEN69C | I2C framing with CRC-8, a descriptor per variant (`Sen6x::kLayouts`, checked at build time) with each field's type, divisor and sentinel, `identify()` by product type with a product name fallback that also reads the serial number and firmware version, measured and raw values of every variant (PM, RH, T, VOC and NOx index, HCHO, CO2), number concentrations, device status bits per variant, identity text, version, reset, fan cleaning, the SHT heater, temperature offset, altitude, CO2 self calibration and factory reset, the 24 s CO2 conditioning window of SEN63C and SEN69C, and a stop helper for a warm MCU reboot. Once a variant is known every command is gated by it and by the firmware version. The SEN63C read and decode keep their 1.0.0 names |
| `sps30.h` | Sensirion SPS30 | I2C driver for every command of datasheet table 8 with its execution time, measured values in the IEEE754 float format with a non-finite value left empty, device status bits, auto cleaning interval, identity text, sleep and the two-write wake-up. `identify()` checks the product type and reads serial and version, `Sps30Variant` and `sps30_capabilities()` describe the one member. Once `identify()` or `version()` has stored the firmware version, sleep, wake-up and clear device status (V2.0 in table 8) and read device status (V2.2) return `NotSupported` with no bus traffic on older firmware |
| `sen5x.h` | Sensirion SEN50, SEN54, SEN55 | I2C driver for the SEN5x family. `identify()` names the member from its published product name, or reports the family with no member for an unpublished one. One descriptor per member gates every command, and a command the member does not list returns `NotSupported` with no bus traffic. Measured values (PM, RH, T, VOC and NOx index) with the members' unmeasured fields left empty, number concentrations and typical particle size (0x0413, firmware above 0.7, needs the version stored by `identify()` or `firmware_version()`), raw RH, T, VOC and NOx signals (0x03D2), device status bits, start, RHT and gas only start, stop, data ready, fan cleaning, auto cleaning interval and reset. `sen5x_capabilities()` says which quantities each member fills |
| `sensirion_0x69.h` | SPS30 or SEN5x at 0x69 | `identify_sensirion_0x69()` tells which of the two answers at their shared address, in at most two read-only command and read pairs, and never guesses. A board that knows its sensor asks that family first |
| `sgp4x.h` | Sensirion SGP40, SGP41 | I2C driver for raw VOC ticks (SGP40) and raw VOC and NOx ticks (SGP41) with humidity and temperature compensation inputs, SGP41 conditioning, self test, heater off and the 48-bit serial number. The VOC and NOx Index are out of scope, see below |
| `sfa30.h` | Sensirion SFA30 | Formaldehyde, humidity and temperature over I2C, and over UART with SHDLC frame encoders and a streaming parser with checksum and framing counters. Device marking as identity |
| `ens160.h` | ScioSense ENS160 | I2C register driver at 0x52 or 0x53 for the UBA AQI, TVOC and eCO2 with the status and validity flags, compensation inputs and readback, raw resistances, operating mode and firmware version |
| `scd4x.h` | Sensirion SCD40, SCD41, SCD43 | I2C driver with each command's execution time. `prepare_after_warm_boot()` brings a sensor left measuring or asleep back to idle, `identify()` reads the serial number and the member from get_sensor_variant, CO2, temperature and humidity decode, data ready, periodic, low power and single shot modes, ambient pressure, altitude, self calibration on or off, and forced recalibration. `identify()` or `assume_variant()` sets the member, and the single shot commands return `NotSupported` with no bus traffic for an SCD40 or before either call |
| `scd30.h` | Sensirion SCD30 | I2C driver. `identify()` reads the firmware version, float decode with a non-finite value left empty, data ready, continuous measurement with pressure compensation, interval, altitude, temperature offset, self calibration and forced recalibration. The SCD30 needs I2C clock stretching up to 150 ms and no repeated start, see below |
| `senseair_s8.h` | Senseair S8 | Modbus RTU request encoders with the CRC-16, a streaming reply parser that checks the CRC and finds frames by content, `identify()` from input registers 26 to 31, meter status, CO2, background and zero calibration and the ABC period. Reads are limited to 6 registers at build time |
| `mhz19.h` | Winsen MH-Z19B, MH-Z19C | 9-byte request encoders for each command the member's manual documents, refused at build time for the other member, and a streaming parser for the CO2 reply with its checksum. The protocol cannot name the member, so `identify()` returns `NotIdentifiable` |
| `sensirion_crc.h` | Sensirion I2C sensors | `sensirion_crc8`, the CRC-8 after every data word, shared by `sen6x.h`, `sps30.h`, `sen5x.h`, `sgp4x.h`, `sfa30.h`, `scd4x.h` and `scd30.h` |
| `sht4x.h` | Sensirion SHT40, SHT41, SHT43, SHT45 | Measurement at three repeatabilities, serial number, soft reset and the six heater commands as encoders, at 0x44, 0x45 and 0x46 |
| `sht3x.h` | Sensirion SHT30, SHT31, SHT35 | Single shot and periodic measurement, ART, break, status register, serial number, soft reset and the heater commands as constants, at 0x44 and 0x45 |
| `sht2x.h` | Sensirion SHT20, SHT21, SHT25, TE HTU21D, Silicon Labs Si7013, Si7020, Si7021 | No hold measurement with the status bit check and the HTU21D diagnostic words, user register encoders that keep the reserved bits, electronic id, Si70xx firmware revision and heater level, per variant waits, at 0x40 and 0x41 for a Si7013 with AD0 high |
| `hdc1080.h` | TI HDC1080, HDC1050 | Sequence mode measurement, configuration encoder, software reset as its own call, battery status, manufacturer and device id, serial number |
| `aht2x.h` | Aosong AHT10, AHT20, AHT21 | Power-on calibration check, the AHT10 initialize and soft reset commands, measurement with CRC where the part sends one, busy and calibration flags. The AHT20 follows its May 2021 data sheet |
| `climate_common.h` | Temperature and humidity sensors | `ClimateIo`, `climate_crc8` with the start value each part uses, `ClimateCapabilities` and the humidity crop |
| `climate_identify.h` | Shared addresses 0x40, 0x44, 0x45, 0x46 | `identify_0x40()`, `identify_0x44()`, `identify_0x45()` and `identify_0x46()`, which name the family at an address with read-only commands |
| `ltr553.h` | Lite-On LTR-553ALS-WA | Read-only `identify()`, setup and raw ALS and proximity counts with validity, freshness and saturation flags |
| `max17048.h` | Analog Devices MAX17048 | VCELL and SOC with per field plausibility, the diagnostic registers, and the one write it makes, clearing the reset indicator |
| `bosch_common.h` | Bosch Sensortec sensors | `BoschIo`, the read and write callbacks shared by the Bosch headers, checked 64-bit arithmetic for the integer formulas, the reported temperature and pressure range and the blank calibration checks |
| `bme280.h` | Bosch BMP280, BME280 | Chip id, trim words, the datasheet integer compensation of temperature, pressure and humidity, typed oversampling, filter and standby, forced and normal mode, typical and maximum measurement time |
| `bme68x.h` | Bosch BME680, BME688 | Chip id and variant id, trim words, the integer compensation of temperature, pressure and humidity, gas resistance in ohms with the formula of each part, heater temperature and duration codes, forced mode. No BSEC and no IAQ index |
| `bmp3xx.h` | Bosch BMP388, BMP390 | Chip id and the BMP390 revision id, trim words, the datasheet float compensation, typed oversampling, output data rate and filter, forced and normal mode, typical conversion time per part |
| `bmp5xx.h` | Bosch BMP581, BMP585 | Chip id confirmed by the revision id, the power-up check, on-chip compensated temperature and pressure, typed oversampling, output data rate and separate filters whose output the data registers return, standby first mode changes, conversion times and the table of allowed rates |
| `bosch_identify.h` | Bosch at 0x46, 0x47, 0x76 and 0x77 | `identify_bosch()` names the family and variant from register reads, and returns `Ambiguous` instead of a guess when two id registers both name a part. Each read writes its register number first, see the address notes below |
| `i2c_scan.h` | Every I2C family above | `plan_scan()` turns a board description into an ordered list of identify steps, which change no setting and send only the register pointers and read commands their reads need, and a typed reason for every (address, family) pair it skips, at build time if you like. The optional SCD4x and SEN6x warm-boot prepares are the only steps that change a sensor's mode, and they stop its measurement. `run_scan()` runs the plan through one bus struct and reports each part found with its member, serial and firmware where the part gives them, and `Ambiguous` or `Conflict` instead of a guess. Risky probes stay off until the board rules out the parts they could harm, see [Scanning a bus](#scanning-a-bus) |
| `module.h` | OpenSensor sensor modules | `InitErrorCode`, `init_error()`, `resolve()`, which maps a module's column names to your column table at build time, `Rename` for a board column name, and `slots_disjoint()`, which proves no two modules write one column |
| `version.h` | | Release number and the C++23 check |

```mermaid
flowchart LR
  subgraph Yours["Your firmware"]
    Bus["I2C or UART driver<br/>pins, controller, lock"]
    Policy["Policy<br/>warm-up, staleness, cadence"]
    Row["Rows and columns"]
  end
  subgraph Lib["embedded-sensor-codecs"]
    Io["Io callbacks"]
    Codec["Framing, CRC,<br/>scaling, flags"]
    Status["pms_status classify"]
    Resolve["module.h resolve"]
  end
  Bus --> Io --> Codec --> Row
  Policy --> Status --> Row
  Resolve --> Row
```

The library never starts a bus, picks a pin, spawns a task or logs. Each driver takes a small struct of function pointers and a `context`, and one call is one whole I2C transaction.

## Add it to a project

### ESP-IDF

For a git dependency the [IDF Component Manager](https://docs.espressif.com/projects/idf-component-manager/en/latest/reference/manifest_file.html) reads `version` as a git ref, a tag, branch or commit, not a version range. Pin a release tag, `v1.2.0` or later.

```yaml
dependencies:
  idf: ">=6.1"
  walkthru-earth/embedded-sensor-codecs:
    git: "https://github.com/walkthru-earth/embedded-sensor-codecs.git"
    version: "v1.2.0"
```

ESP-IDF 6.1 compiles C++ as `gnu++26` by default. That is fine for the public headers. This component compiles its own source as `gnu++23`, so an SDK default change cannot move its dialect. [`examples/basic`](examples/basic) is a minimal project.

### CMake

```cmake
include(FetchContent)
FetchContent_Declare(
  embedded_sensor_codecs
  GIT_REPOSITORY https://github.com/walkthru-earth/embedded-sensor-codecs.git
  GIT_TAG v1.2.0
)
FetchContent_MakeAvailable(embedded_sensor_codecs)
target_link_libraries(my_app PRIVATE walkthru_earth::embedded_sensor_codecs)
```

`add_subdirectory(embedded-sensor-codecs)` works the same way for a local checkout. The target requires C++23 and passes that to your code.

## Usage

### A Plantower frame

```cpp
#include <embedded_sensor_codecs/pms_frame.h>

namespace pms = embedded_sensor_codecs::plantower;

pms::Parser parser{};  // auto mode, or pms::Parser{pms::PmsVariant::Pms5003t}

void on_uart_byte(std::uint8_t byte, std::int64_t now_us, std::int64_t wake_us) {
  // reference is optional, a trusted temperature and humidity from another
  // sensor on the same Thing.
  if (const auto frame = parser.push(byte, {.now_us = now_us, .wake_us = wake_us, .reference = std::nullopt})) {
    // frame->values.pm25_ug_m3, frame->values.temperature_c, ...
    // Empty when the variant lacks the quantity or is not locked yet.
    // frame->variant names the layout once it is locked.
  }
}
```

Plantower offers no model field or command. The length word names the layout of 24-byte frames (PMS2003, PMS3003) and 40-byte frames (PMS5003ST). Six-bin sensors, the PMS5003T and the PMS5003S all send 32 bytes, and only data words 11 to 13 differ. Words 1 to 10 always decode. `PmsDetector` counts contradictions per layout from distinct updates, skipping the 30 s after each wake, all-zero frames and the repeats of stable mode. It uses cumulative particle bins, the ranges in the manuals, a firmware version that does not change, and an optional reference reading. Only agreement with the reference, or a reading more than 10 C colder than it, counts, because self-heating makes a PMS5003T read warm and dry. It locks a layout with no contradictions once both others have three and 20 updates were seen. A real PMS5003T reads a temperature and humidity chip that cannot move 2 C or 5 % between updates, so words 11 and 12 jumping more than that rule it out. That step rule is what keeps a six-bin sensor in dust from locking PMS5003T. A dry reference (10 to 20 % RH) passes almost any >10 um count on humidity, so reference agreement alone is weak there. A PMS5003T lock that needs the reference to rule the six-bin layouts out also needs 10 agreeing updates, and once the steps rule PMS5003T out, agreement stops counting. One jump before a lock already blocks a PMS5003T lock until the next wake, since a lock needs zero contradictions. Three jumps rule PMS5003T out from the frame alone, so a real PMS5003T in hot dust, which breaks no bin rule, can then lock PMSx003 and have its temperature and humidity written as count columns (about 0.8 % in a review simulation with humidity swinging 2 % per update). How well the step rule catches a six-bin sensor in steady dust depends on how much the sensor averages its counts inside, which no manual gives, so auto mode should not write deployed columns until a bench run with a real six-bin unit in dust confirms it. Pin the variant whenever the board knows the model. Otherwise it reports unknown or fault and leaves words 11 to 13 empty. A lock reports the layout the heuristic favours. The rule is new and has not run against real sensors, so pin the variant when the board knows it. Call `parser.note_wake(wake_us)` before the next push when the board knows the sensor woke, so the first frame of the wake does not decode with the old lock. While the layout is unknown, `values.error_code` is empty and the release 1.0 `sensor_error` reads 0. `pms_frame.h` lists what the rule cannot guarantee.

A sensor sends the 8-byte answer `42 4D 00 04` only in reply to a command. PMS5003 PTQ3004 V1.0 section 16 item 3 documents it for 0xE1 (mode) and 0xE4 (sleep and wake). The other manuals list only the 0xE2 answer, which is a normal frame. So the parser accepts an answer only after `parser.note_command_sent(frame)`, called right after the board writes a command that `pms_command_expects_answer()` accepts. The window takes one answer with the command byte of that command and closes. It also closes after `kAnswerWindowBytes` (88) pushed bytes, one frame that may be on the wire, one more frame, then the answer. That bound is a project heuristic, no manual gives an answer delay. Outside the window a length word of 4 is a length failure, as in release 1.0.0. Seven noise bytes `42 4D 00 04 50 5F 01` before a real frame make a good-sum answer out of the frame's first byte, and accepting them would drop that frame with no counter to show it. A parser that never had a command noted returns the same frames and counters as release 1.0.0, and `command_answers()` stays 0. The window narrows the risk but does not remove it. Seven noise bytes with the noted command byte and a sum ending in 0x42, `42 4D 00 04 E4 CB 02` after 0xE4 or `42 4D 00 04 E1 CE 02` after 0xE1, right before a real frame and within 88 bytes of the call, still make an answer out of that frame's first byte and drop the frame. The parser does not check the answer's data byte, because the manual names it without giving its value.

```cpp
const auto sleep = pms::encode_sleep();
uart_write(sleep.data(), sleep.size());  // your UART
parser.note_command_sent(sleep);         // after pushing every byte read before the write
// Once the sensor answers, parser.last_answer() holds command 0xE4 and the
// data byte the sensor sent. The manual does not give that value.
```

### A SEN63C over your I2C

```cpp
#include <embedded_sensor_codecs/sen6x.h>

namespace esc = embedded_sensor_codecs;

// Your bus. One call is one whole transaction, false on NACK or bus error.
bool sen_write(void *bus, std::uint8_t address, std::span<const std::uint8_t> data);
bool sen_read(void *bus, std::uint8_t address, std::span<std::uint8_t> data);
void sen_delay(void *bus, std::uint32_t ms);

esc::Sen6x sensor{{.context = my_bus, .write = sen_write, .read = sen_read, .delay_ms = sen_delay}};

void sample(std::uint32_t now_ms) {
  if (const auto started = sensor.start_continuous_measurement(now_ms); !started)
    std::printf("start %s\n", esc::sen6x_error_name(started.error()));
  const auto values = sensor.read_sen63c_values();
  if (!values) return;
  // values->pm25_ug_m3 and the others are empty on the sensor's unknown value.
  const float pm25 = values->pm25_ug_m3.value_or(NAN);
}
```

Any member of the family is read the same way. `identify()` reads the product type (0xD002) and matches it against the six strings of datasheet table 43, with or without the leading `0x`. The datasheet prints `0x00085700` for the SEN63C, Sensirion's drivers list `00085700`, and one real SEN63C sent `00085700`. The other five members are not measured. The whole text must match. A failed type read is tried once more. When both fail, or the text matches nothing, it reads the product name (0xD014), and a name starting with `SEN6` gives a family member whose variant is not known. A name never selects a variant. For any family member it then reads the serial number (0xD033) and the firmware version (0xD100) into the identity, each left empty when its read fails. If `variant` and `product_type` both come back empty, two type reads failed, so call `identify()` again. `read_values()` then reads the variant's own layout. A field the variant does not measure stays empty, and so does one the sensor reports as unknown.

```cpp
const auto id = sensor.identify();
if (id && id->variant) {
  const auto caps = esc::Sen6x::capabilities(*id->variant);
  const auto values = sensor.read_values();
  if (values && caps.hcho) {
    // values->hcho_ppb is empty for the first 60 s after power on.
  }
  // id->serial_number and id->firmware are empty when their read failed.
}
```

After `identify()` or `assume_variant()` the driver sends only the commands datasheet table 27 lists for that variant, and a firmware gated command (the SHT heater readout, the SEN66 CO2 factory reset) only once the version read by `identify()` or `version()` is at or above its threshold. `identify()` and `assume_variant()` forget any earlier version, so a version read from another sensor never opens a gate. Anything else returns `Sen6xError::NotSupported` with no bus traffic, because the datasheet does not say how a sensor reacts to a command it does not list. A family member of unknown variant takes only the commands every member lists. Before any identification the calls that 1.0.0 had are not gated. The newer `read_values()`, `read_raw_values()`, `perform_co2_factory_reset()` and `sht_heater_measurements()` need a known variant and return `NotSupported` until then, and `activate_sht_heater()` waits the 1300 ms of older firmware.

The CO2 type differs per variant. SEN66 sends CO2 as uint16 with 0xFFFF for unknown, SEN63C and SEN69C as int16 with 0x7FFF. `co2_ppm` is an `int32_t` that holds both.

After a warm MCU reboot the sensor may still be measuring. Power cycle its rail when the board can, or call `stop_after_warm_reboot(now_ms)`. It sends Stop Measurement, waits 1400 ms even when the write NACKs, since a busy sensor NACKs too, and opens the 24 s CO2 window from `now_ms` on SEN63C, SEN69C and an unknown variant, since the last start is unknown. The datasheet does not say what Stop does to an idle sensor, so its error is returned as it is.

Each `identify()` command is a two byte write to 0x6B. The QMI8658A IMU also answers at 0x6B when its SA0 pin is low, and its datasheet does not say what such a write does to it. Keep a SEN6x on its own bus, as the Waveshare ESP32-S3-ePaper-3.97 does.

Never call `.value()` on a result. Under `-fno-exceptions` it aborts on the device. Test the result, then use `*`, `->` or `value_or()`.

### An SPS30 over your I2C

The SPS30 takes the same callbacks as the SEN6x, with `Sps30Io`. Wire SEL to GND before the sensor powers up, or it starts in UART mode.

```cpp
#include <embedded_sensor_codecs/sps30.h>

esc::Sps30 particles{{.context = my_bus, .write = sen_write, .read = sen_read, .delay_ms = sen_delay}};

// Once, from idle mode. Start Measurement is refused outside idle mode.
void start_particles() {
  if (const auto started = particles.start_measurement(); !started)
    std::printf("sps30 %s\n", esc::sps30_error_name(started.error()));
}

// Then every sample. A new reading comes every second.
void sample_particles() {
  const auto ready = particles.data_ready();
  if (!ready || !*ready) return;
  const auto values = particles.read_measured_values();
  if (!values) return;
  // A NaN or infinite float from the sensor leaves its field empty.
  const float pm25 = values->pm25_ug_m3.value_or(NAN);
}
```

### An SPS30 or a SEN5x at 0x69

The SPS30 and every SEN5x member use I2C address 0x69, so a bus holds one of them. `identify_sensirion_0x69()` reads the SEN5x product name (0xD014) and the SPS30 product type (0xD002), stopping at the first that matches. It accepts a family only on a reply with good CRCs and a product string of that family. A SEN5x name of the published "SEN5x" form that no source lists gives the family with no member, and the driver then sends only the commands every member has.

No command that both datasheets define tells the two apart, and neither datasheet says how a sensor reacts to the other's command. So when the sensor present is not the one asked first, it gets one command its datasheet does not list. The helper does not depend on how it reacts. Pass `first` when the board knows which family it carries, and then only commands that sensor lists go on the bus. The default asks the SEN5x first.

The command bytes 0xD0 0x14 and 0xD0 0x02 would look like a register write to a register device at 0x69, such as a BMI270 IMU with SDO high. Call the helper only on a bus where nothing else can sit at 0x69.

```cpp
#include <embedded_sensor_codecs/sensirion_0x69.h>

const esc::Sen5xIo io{.context = my_bus, .write = sen_write, .read = sen_read, .delay_ms = sen_delay};
const auto answer = esc::identify_sensirion_0x69(io, esc::Sensirion0x69Family::Sen5x);
if (!answer) {
  std::printf("0x69 %s\n", esc::sensirion_0x69_error_name(answer.error()));
} else if (answer->family == esc::Sensirion0x69Family::Sen5x) {
  // An empty member is a SEN5x no source names, it gets PM only.
  esc::Sen5x sen5x{io, answer->sen5x};
  // Start, then every second. Fields the member does not measure stay empty.
  if (const auto values = sen5x.read_measured_values()) {
    const float voc = values->voc_index.value_or(NAN); // empty on a SEN50
  }
} else {
  esc::Sps30 sps30{esc::to_sps30_io(io)};
}
```

`Sen5x::identify()` and `Sps30::identify()` also read the serial number and firmware version and keep the version, and `firmware_version()` and `version()` keep it too. Commands the datasheets tie to a firmware version use it. An SPS30 whose version is not stored sends every command. A SEN5x whose version is not stored refuses 0x0413 with `NotSupported`, so a `Sen5x` built with its member calls `firmware_version()` before `read_pm_values()`. The variant numbers (`Sen5xVariant` SEN50 1, SEN54 2, SEN55 3, `Sps30Variant` SPS30 1) never change, and 0 is never used.

`wake_up()` sends the wake-up command twice in a row, the sequence the datasheet allows when the bus driver cannot send a bare start and stop. The first write may NACK while the interface is still off, and only the second must be acknowledged.

### Gas sensors

The SGP40 and SGP41 share address 0x59 and the serial number command, and neither datasheet documents a read that tells them apart. Name the part you fitted. `identify()` reads the serial number and returns it with the variant you named, or with an empty variant when you named none. It never guesses. Measurements return `VariantUndeclared` until a part is named.

```cpp
#include <embedded_sensor_codecs/sgp4x.h>

esc::Sgp4x voc{{.context = my_bus, .write = sen_write, .read = sen_read, .delay_ms = sen_delay},
               esc::Sgp4xVariant::Sgp41};

// Every second. For the first 10 s after power up, send conditioning instead.
void sample_voc(float rh_percent, float t_c) {
  const auto compensation = esc::sgp4x_compensation(rh_percent, t_c).value_or(esc::Sgp4xCompensation{});
  const auto values = voc.measure(compensation);
  if (!values) return;
  const std::uint16_t voc_ticks = *values->voc_raw_ticks;
  const std::uint16_t nox_ticks = values->nox_raw_ticks.value_or(0);
}
```

**The VOC Index and NOx Index are out of scope.** Sensirion computes them from the raw ticks with its Gas Index Algorithm, which is separately licensed vendor code. This library does not contain, copy or reimplement it and outputs raw ticks only. Feed the ticks to Sensirion's algorithm under its own license if you need an index.

The SFA30 speaks I2C at 0x5D when SEL is tied to GND, and UART otherwise. The datasheet recommends UART for cables longer than 20 cm, and the I2C note asks for I2C cables under 10 cm or well shielded. Over UART, send the bytes of a request and push every received byte into one parser.

```cpp
#include <embedded_sensor_codecs/sfa30.h>

esc::Sfa30UartParser shdlc;

void start_hcho() {
  const auto request = esc::Sfa30Uart::start_measurement();
  my_uart_write(request.view());
}

void on_uart_byte(std::uint8_t byte) {
  const auto frame = shdlc.push(byte);
  if (!frame || frame->command != esc::Sfa30Uart::kReadMeasuredValues) return;
  const auto values = esc::Sfa30Uart::decode_values(*frame);
  if (!values) return; // NoData before the first result
  const float hcho = values->hcho_ppb.value_or(NAN);
}
```

The SFA30 reports 0 ppb formaldehyde for the first 10 s after power up (`Sfa30::kHchoSuppressedMs`). That is a value, not an empty field, so drop it in your own policy if you need to.

The ENS160 takes register callbacks like the MAX17048, with `Ens160Io`, and the address its ADDR pin selects.

```cpp
#include <embedded_sensor_codecs/ens160.h>

esc::Ens160 gas{{.context = my_bus, .read = reg_read, .write = reg_write}, 0x53};

void start_gas() {
  if (!gas.identify()) return;
  (void)gas.set_opmode(esc::Ens160Opmode::Standard);
}

void sample_gas(float t_c, float rh_percent) {
  if (const auto bytes = esc::ens160_compensation(t_c, rh_percent))
    (void)gas.write_compensation(*bytes);
  const auto values = gas.read_values();
  if (!values || !values->status.new_data()) return;
  // Empty fields when the validity flag says invalid output.
  const bool settled = values->status.validity() == esc::Ens160Validity::Normal;
}
```

Warm-up and conditioning times, all from the datasheets and named in the headers.

| Part | Time | Constant |
| :--- | :--- | :--- |
| SGP40, SGP41 | Discard the first raw value when no Gas Index Algorithm runs | `Sgp4x::kDiscardFirstSamples` |
| SGP40 | Specifications met within 1 h of switch-on | `Sgp4x::kSgp40SpecS` |
| SGP41 | Conditioning 10 s after power up, never longer | `Sgp4x::kSgp41ConditioningS` |
| SGP41 | SRAW_VOC within 1 h, SRAW_NOX within 7 days, VOC Index 1.5 h, NOx Index 6 h | `Sgp4x::kSgp41VocRawSpecS` and the others |
| SFA30 | First result after 0.5 s, formaldehyde 0 for the first 10 s | `Sfa30::kFirstResultMs`, `Sfa30::kHchoSuppressedMs` |
| ENS160 | Warm-up 3 min after each power on, initial start-up 1 h in the sensor's life | `Ens160::kWarmUpS`, `Ens160::kInitialStartUpS` |

Each `identify()` comment says what its transactions do to other parts that use the same address, and which parts were not checked.

- The SGP4x serial number command writes 0x82 to a reserved register of an AW9523B at 0x59. Do not run it where an AW9523B may sit at 0x59.
- The SFA30 marking command writes to an address past the register map of an ST LPS barometer at 0x5D, and ST says such a write may cause permanent damage. **Never run SFA30 `identify()` on a bus where any ST LPS barometer may sit at 0x5D.** These parts strap to 0x5C or 0x5D. Only the LPS22HB and LPS25HB were checked.
- The ENS160 identify only reads. It reads the PART_ID LSB alone first and stops unless it is 0x60. An ADXL345 at 0x53 answers 0xE5, so its register 0x01, which ADXL345 Rev. G table 19 says must not be accessed, is never read.

### A CO2 sensor

The SCD4x and SCD30 take the same callbacks, with `Scd4xIo` and `Scd30Io`. Call `identify()` while the sensor is idle, before any measurement starts.

An SCD4x keeps its mode while it stays powered. After an OTA, watchdog or panic reboot of your MCU it may still be measuring, and an SCD41 or SCD43 may be asleep after `power_down`. In both states the sensor refuses the identify commands, most likely with a NACK, which looks like an empty address. So at every boot call `prepare_after_warm_boot()` first. It sends `wake_up` and then `stop_periodic_measurement`, ignores their NACKs and waits 530 ms. It changes the mode only, never a setting. Pass `false` to skip `wake_up` on a sensor that never sleeps, an SCD40 for example. Once an SCD40 is identified or assumed it skips `wake_up` by itself.

Datasheet table 9 lists the single shot commands for the SCD41 and SCD43 only. The driver keeps the member that `identify()` or `assume_variant()` found, and `measure_single_shot()` and `measure_single_shot_rht_only()` return `Scd4xError::NotSupported` with no bus traffic for an SCD40 and before either call. A failed `identify()` forgets the member. A board whose sensor does not answer `get_sensor_variant` but knows it fitted an SCD41 calls `co2.assume_variant(esc::Scd4xVariant::Scd41)`.

```cpp
#include <embedded_sensor_codecs/scd4x.h>

esc::Scd4x co2{{.context = my_bus, .write = sen_write, .read = sen_read, .delay_ms = sen_delay}};

void start_co2() {
  (void)co2.prepare_after_warm_boot();
  const auto identity = co2.identify();
  if (!identity) {
    std::printf("scd4x %s\n", esc::scd4x_error_name(identity.error()));
    return;
  }
  std::printf("%.*s\n", static_cast<int>(esc::scd4x_variant_name(identity->variant).size()),
              esc::scd4x_variant_name(identity->variant).data());
  (void)co2.start_periodic_measurement();
}
```

The SCD30 stretches the I2C clock up to 30 ms on any byte, and up to 150 ms once a day. Your I2C driver must allow that, which on ESP-IDF means a transaction timeout above 150 ms. Run the bus at 100 kHz or less, Sensirion recommends 50 kHz. The SCD30 does not accept a repeated start, so `Scd30Io::read` must begin a new transaction after the stop of the write.

The Senseair S8 and the MH-Z19 have no bus struct. You send the encoded frame on your UART and push each received byte into the parser.

```cpp
#include <embedded_sensor_codecs/senseair_s8.h>

esc::SenseairS8Parser s8_replies;

void request_co2() {
  if (const auto frame = esc::SenseairS8::encode_read_values())
    uart_write(frame->data(), frame->size());
}

void on_s8_byte(std::uint8_t byte) {
  const auto reply = s8_replies.push(byte);
  if (!reply) return;
  if (const auto values = esc::SenseairS8::decode_values(*reply))
    std::printf("%u ppm, status 0x%04x\n", *values->co2_ppm, values->meter_status);
}
```

Every S8 encoder and the parser default to address 254, "any sensor", as in the Senseair examples. Senseair TDE2067 table 4 note 2 says that address is for production and test only and must not be used in an installed network. The default is this library's choice for one S8 alone on a dedicated UART. With more sensors on the line, set each sensor's address and pass it to every call.

### Temperature and humidity on a shared address

The SHT3x and the SHT4x both use 0x44 and 0x45. The SHT2x family, the HTU21D, the Si70xx and the HDC1080 all use 0x40. `climate_identify.h` asks each family for its serial number with read-only commands. The comment above each helper lists every transaction and what it does to the documented neighbours. Any other device at the same address also receives those commands, so run a helper only when the board says the address is free. The library is board neutral and leaves that list of reserved addresses to the board.

```cpp
#include <embedded_sensor_codecs/climate_identify.h>

namespace esc = embedded_sensor_codecs;

const esc::ClimateIo io{.context = my_bus, .write = i2c_write, .read = i2c_read, .delay_ms = i2c_delay};

void find_climate_sensor() {
  const auto found = esc::identify_0x44(io);
  if (!found) {
    std::printf("0x44 %s\n", esc::climate_identify_error_name(found.error()));
    return;
  }
  if (found->family == esc::ClimateFamily::Sht4x) {
    esc::Sht4x sht{io, found->address};
    const auto values = sht.measure();
    if (values)
      std::printf("%.2f C\n", static_cast<double>(*values->temperature_c));
  }
}
```

A part names only its family. SHT40, SHT41, SHT43 and SHT45 answer alike, as do SHT30, SHT31 and SHT35, the SHT2x parts and the HTU21D, and the HDC1080 and HDC1050. The Si70xx parts name themselves in their electronic id. The AHT10, AHT20 and AHT21 have no id at all, so `Aht2x::identify()` returns `NotIdentifiable` when something answers 0x38. A scan cannot find an AHT by itself, so the board must declare it explicitly with its variant. A register-addressed part at 0x40, such as an ES7210 audio codec, would take the first write of `identify_0x40()` as a write to its register 0xFC. The SHT2x CRC starts at 0x00, so an electronic id of all zero bytes passes every CRC. `Sht2x::identify()` refuses it as `ZeroId`, since it is what a bus with SDA held low returns, and `identify_0x40()` reports `Unrecognized`.

### A Bosch sensor over your I2C

The Bosch headers take one `BoschIo` with a register read and an optional register write. A read must fail on a NACK and on a short read.

```cpp
#include <embedded_sensor_codecs/bosch_identify.h>

const esc::BoschIo bosch{.context = my_bus, .read = reg_read, .write = reg_write};

void sample_bme280() {
  const auto found = esc::identify_bosch(bosch, 0x76);
  if (!found.identity || found.identity->family != esc::BoschFamily::Bme280) return;
  const auto variant = found.identity->variant == esc::BoschVariant::Bme280
                           ? esc::Bme280Variant::Bme280 : esc::Bme280Variant::Bmp280;
  const esc::Bme280 sensor{bosch, {.variant = variant, .address = 0x76, .chip_id = found.identity->chip_id}};
  const auto calibration = sensor.read_calibration();
  if (!calibration) return;
  const esc::Bme280Config config{};
  if (!sensor.configure(config, esc::Bme280Mode::Forced)) return;
  // Wait esc::Bme280::measurement_time(variant, config).max_us, then read.
  const auto values = sensor.read(*calibration);
  if (values && values->temperature_c) std::printf("%.2f C\n", *values->temperature_c);
}
```

`read()` decodes the data registers as they are. It does not check the BMx280 `measuring` bit, the BME68x `new_data` bit, the BMP3xx `drdy` bits or the BMP5xx `drdy_data_reg` status, so wait the measurement time or poll them before you call it.

`read_calibration()` refuses trim words that no real part holds with `InvalidCalibration`. That is par_t1 or par_p1 at 0x0000 or 0xFFFF (par_t1 or par_t2 on the BMP3xx), which is what a blank NVM or a stuck bus gives, and a BME280 humidity block of all 0x00 or all 0xFF. On the BMx280 it reads the status register first and returns `NvmCopying` while `im_update` is set. `decode()` reports a temperature or pressure only inside the operating range of the part widened by 5 °C and 50 hPa, -45 to 90 °C and 250 to 1150 hPa, or 250 to 1300 hPa on the BMP3xx and BMP5xx. It sets `out_of_range` when it drops a value, and a temperature out of range drops the pressure and humidity computed from it. Humidity is not judged by this rule and is still clamped to 0 to 100 %RH as before. The Bosch BME280 and BMP3 Sensor APIs clamp temperature and pressure to the range instead, which turns a fault into a plausible number, and the BME68x and BMP5 APIs pass them through unchecked. A BME68x heater target above 400 °C is refused with `HeaterTargetTooHigh`, where the Bosch Sensor API caps it.

At 0x76 and 0x77 `identify_bosch()` reads 0xD0 and then 0x00, because the BMx280 and BME68x keep their id at 0xD0 and the BMP3xx at 0x00. When both registers name a part it returns `Ambiguous` with both bytes, and you pick the family header for your board. That rule is a project heuristic, the datasheets give none. The comment at the top of `bosch_identify.h` lists every id and the collisions.

No Bosch part takes a setting from these reads, but each one writes its register number before it reads, and every device at the same address receives that byte. The Bosch notes for a scan planner follow.

- A TI TCA9548A switch can sit at 0x76 or 0x77 and stores the last byte written as its channel mask (TCA9548A 7.5.2 and 7.5.4). `identify_bosch()` and `Bmp3xx::identify()` leave every channel off, so the board's selection is lost. `Bme280::identify()` and `Bme68x::identify()` leave channels 4, 6 and 7 on together. **Never probe 0x76 or 0x77 where the board may have a TCA9548A or a compatible switch there, unless the board selects its channel again afterwards.** Other switches in 0x70 to 0x77 were not surveyed.
- Every Sensirion SHT4x with the C address option sits at 0x46 (SHT4x datasheet 7.3, table 11), for example the SHT40-CD1B of table 12, and `identify_0x46()` in `climate_identify.h` probes it there. The BMP5xx probe writes 0x01 and 0x02, which are not SHT4x commands, and its read can take the first byte of a waiting SHT4x result, which the SHT4x then deletes (SHT4x 4.1). A BMP5xx is named only when REV_ID 0x02 also reads 0x32. Both datasheets list only 0x32, so a later silicon revision gives `UnknownRevision`, and `identify_bosch()` keeps its REV_ID in `bytes.reg_02` while `Bmp5xx::identify()` drops it. A board that knows it carries a BMP581 or BMP585 there names the part from its own configuration and constructs `Bmp5xx` directly. **Never probe 0x46 with the Bosch helpers on a board that may carry an SHT4x there, and never run `identify_0x46()` on a board that may carry a BMP581 or BMP585 there.**
- On a BME68x register 0x00 is `res_heat_val`, a factory trim. A part whose trim reads 0x50 or 0x60 gives `Ambiguous` every time. Such a board names the family and calls `Bme68x::identify()`.

### Scanning a bus

`i2c_scan.h` finds the parts of this library on one I2C bus without harming anything else on it. Every identify call writes something, and every device at that address receives those bytes. So the planner probes an address only when the board has said enough about it.

The planner knows every (address, family) pair in `kScanTable`, which the build checks against each family's `kAddresses`. For each pair it names the helper that probes it, what that helper puts on the bus and the hazard classes below. A hazard is another kind of part that may sit at the same address.

| Hazard | Where | Blocks | What the probe would do |
| :--- | :--- | :--- | :--- |
| `I2cSwitch` | 0x76, 0x77 | BME280, BME68x, BMP3xx | A TCA9548A stores the register byte as its channel mask (`bosch_identify.h`) |
| `StLpsBarometer` | 0x5D | SFA30 | An LPS22HB or LPS25HB takes 0xD0 0x60 as a write to register 0x50, outside its map, and its datasheet warns of permanent damage (`sfa30.h`) |
| `Sht4xAt0x46` | 0x46 | BMP5xx | The register read takes the first byte of a waiting SHT4x result, which the SHT4x then deletes |
| `Bmp5xxAt0x46` | 0x46 | SHT4x | A BMP581 or BMP585 takes the SHT4x command 0x89 as a register pointer |
| `Imu` | 0x69, 0x6B | SEN5x, SPS30, SEN6x | A BMI270 at 0x69 or a QMI8658A at 0x6B takes each Sensirion command as a write to register 0xD0 |
| `RegisterCodec` | 0x40, 0x41 | SHT2x, HDC1080 | A part with a writable register 0xFC, such as an ES7210, takes 0xFC 0xC9 as a register write |
| `Mcp4725Dac` | 0x62 | SCD4x | The SCD4x writes are MCP4725 Fast Mode writes that power its output down until a power cycle |
| `GpioExpander` | 0x59 | SGP4x | An AW9523B takes the serial command as a write to its reserved register 0x36 |
| `UncheckedNeighbour` | 0x23, 0x47, 0x52, 0x53, 0x5D, 0x76, 0x77 | LTR553, BMP5xx at 0x47, ENS160, SFA30, BME280, BME68x, BMP3xx | A part a family header names there but did not check against the probe. A BH1750, PCF8574 or MCP23017 at 0x23, any part at 0x47, which `bosch_identify.h` did not survey, an EEPROM, FRAM, LTR390, Nunchuck or seesaw board at 0x52 and 0x53, an MPR121 or GT911 at 0x5D, a TE MS5611 at 0x76 and 0x77 |
| `ByteRegisterPart` | 0x40, 0x41, 0x44, 0x45, 0x59, 0x5D, 0x61, 0x62, 0x69, 0x6B | SHT2x, HDC1080, SHT3x, SHT4x at 0x44 and 0x45, SGP4x, SFA30, SCD30, SCD4x, SEN5x, SPS30, SEN6x | A part with 8 bit registers keeps the first byte as its register pointer and writes the next byte to that register. An NXP PCA9685 PWM LED controller can sit at any address from 0x40 to 0x7F (data sheet Rev. 4, 7.1.1), and 0x36 0x82 writes 0x82 to its LED12_ON_L (table 4). Every helper that writes a byte after the pointer carries this hazard |

The default rules follow.

- A hazard is assumed present until the board lists it in `absent`, so every risky probe is opt in. Every address in the table has a hazard, so an empty `ScanBoard` probes nothing. A pointer then read, as the LTR553, Bosch and ENS160 reads and the SHT4x command at 0x46 do, changes no register on an 8 bit register part, so those rows do not carry `ByteRegisterPart`.
- `absent` means no such part at any address the planner may probe. A part at a reserved address does not count, so a board with a TCA9548A at 0x70 reserves 0x70 and may still rule out `I2cSwitch`.
- A reserved address is never touched.
- An excluded family is never probed for. It may still be on the bus, so the other families at its addresses are skipped too, because their probes would reach it. Declare the part instead when the board knows which one it is.
- The LTR553 is found by `Ltr553::identify()`, which reads PART_ID and then MANUFAC_ID and writes no register. It runs once the board rules out `UncheckedNeighbour`. The LTR-559 reads the same id bytes at the same address (LTR-559ALS-01 datasheet Rev B, p. 12 and p. 20). No read tells the two apart, so a match names the LTR-553 or LTR-559 pair and never which one. The `ltr553.h` driver was checked only against the LTR-553 datasheet.
- No read can name a MAX17048 or an AHT10, AHT20 or AHT21. The MAX17048 VERSION register holds the production version of the IC, not a part id, and its datasheet has no other id. An AHT gives one status byte. The planner skips these as `NotIdentifiable`, and the board firmware developer declares them. An AHT needs its variant. A declared MAX17048 is confirmed by one VERSION read and a declared AHT by one status read.
- A declared part settles its address. Only its own family runs there, and the other families there are skipped as `Declared`. Two parts cannot share one address, so the hazards there no longer apply. A declared member must fit the address, so an SHT2x member at 0x41 can only be the Si7013, and `plan_scan()` refuses any other with `VariantInvalid`.
- A declared Bosch family runs its own `identify()` when the shared id sequence fails on a read, so a BME280 with a good 0xD0 is found while 0x00 does not read. When the shared sequence reads every byte and names another family, the step is a `Conflict`. When a read fails after an id of another family, the declared family's `identify()` names nothing and the step is `Unrecognized`. A failed or other chip id is never evidence for the declared family.
- Register reads go before command writes at one address. A step that finds its part ends the probing at that address. At 0x46 both families run only when the board rules out `Sht4xAt0x46` and `Bmp5xxAt0x46`, which says neither part is there. A board with a part at 0x46 declares it, and then only that family's probe runs.
- The SCD4x and SEN6x warm-boot prepares write to the sensor and run only when `warm_boot` turns them on. The SEN6x prepare needs `I2cScanIo::millis`, and `run_scan()` refuses with `ClockUnset` before any bus traffic when it is missing. A sleeping SPS30 reads as an empty address. Wake it first.
- An ADXL345 at 0x53 is no hazard. Its id at 0x00 reads 0xE5, so the ENS160 probe stops before the register 0x01 the ADXL345 forbids.

A worked example. The board has a MAX17048 fuel gauge at 0x36 and an OV5640 camera at 0x3C, and no IMU and no 8 bit register part such as a PCA9685 on this bus. An SPS30 sits at 0x69 and a SEN63C at 0x6B. The board expects an SPS30 at 0x69, so it asks that family first. A preference changes the order only. The SEN5x command is skipped when the SPS30 identification succeeds, and it is sent when that fails.

```cpp
#include <embedded_sensor_codecs/i2c_scan.h>

namespace esc = embedded_sensor_codecs;

constexpr std::array<std::uint8_t, 2> kReserved{0x36, 0x3C};
constexpr std::array<esc::ScanPreference, 1> kFirst{{{.address = 0x69, .first = esc::ScanFamily::Sps30}}};
constexpr esc::ScanBoard kBoard{.reserved = kReserved,
                                .absent = {esc::ScanHazard::Imu, esc::ScanHazard::ByteRegisterPart},
                                .excluded = {}, .declared = {}, .preferences = kFirst};
constexpr auto kPlan = esc::plan_scan(kBoard);
static_assert(kPlan && kPlan->step_count == 5);

const esc::I2cScanIo io{.context = my_bus, .write = i2c_write, .read = i2c_read,
                        .write_read = i2c_write_read, .delay_ms = sleep_ms, .probe = nullptr,
                        .millis = uptime_ms};

void scan_at_boot() {
  const auto report = esc::run_scan(*kPlan, io);
  if (!report) return;
  for (const auto &part : report->found_list()) {
    const auto name = esc::scan_family_name(part.family);
    std::printf("0x%02X %.*s variant %u\n", part.address, static_cast<int>(name.size()),
                name.data(), part.variant);
  }
}
```

| Address | Plan | Result on this bus |
| :--- | :--- | :--- |
| 0x38 | `NotIdentifiable` | not touched |
| 0x36 | `Reserved` | not touched |
| 0x3C | not in the table | not touched |
| 0x23, 0x40, 0x41, 0x46, 0x47, 0x52, 0x53, 0x59, 0x5D, 0x62, 0x76, 0x77 | `HazardPossible` | not touched |
| 0x44, 0x45 | `identify_0x44()`, `identify_0x45()` | `NoAnswer` |
| 0x61 | `Scd30::identify()` | `NoAnswer` |
| 0x69 | `identify_sensirion_0x69()`, SPS30 first | SPS30 found with serial and firmware |
| 0x6B | `Sen6x::identify()` | SEN63C found with serial and firmware |

A board that must never send the SEN5x command to 0x69 declares the SPS30 instead of preferring it. Then only the SPS30 probe runs there, and the SEN5x family is skipped as `Declared`.

```cpp
constexpr std::array<esc::ScanDeclared, 1> kSps30{{{.address = 0x69, .family = esc::ScanFamily::Sps30}}};
constexpr esc::ScanBoard kSps30Board{.reserved = kReserved,
                                     .absent = {esc::ScanHazard::Imu, esc::ScanHazard::ByteRegisterPart},
                                     .excluded = {}, .declared = kSps30};
```

`I2cScanIo` has two optional callbacks. `probe` sends the address with the write bit and nothing else. An address that NACKs it gets no identify traffic. A warm-boot prepare runs before the probe, so an address with a prepare turned on still gets that traffic. That is the SMBus Quick Command (SMBus 3.3, 6.5.1), and some SMBus devices take it as a command to switch something on or off. Leave `probe` empty when the bus may hold one. `millis` is a monotonic millisecond clock, needed only for the SEN6x warm-boot prepare.

`ScanOutcome` says what each step learned. `Found`, `Confirmed` and `Conflict` add a part to the report. `Confirmed` is a declared MAX17048 or AHT that answered its confirm read, and its member is the board's. A `Found` step may still carry its helper's error in `detail` when the id named the family but not the member or revision, a BME68x `variant_id`, a BMP5xx `REV_ID` other than 0x32, a SEN6x product type that names no member, or an LTR553 revision other than 0x2. The family is reported with variant 0, also when the board declared a member, since the part said its member is not one the header knows. A SEN5x product name of the form "SEN5x" that is none of SEN50, SEN54 and SEN55 is kept the same way. A declared member fills in only a member the identity leaves out by design, as for an SGP4x, or a family-only answer, as from an SHT3x, an SHT2x, a SEN6x whose product type did not read, or an SCD4x whose variant read failed. A Si70xx names itself in its electronic id, so a declared Si7013, Si7020 or Si7021 fills in an SHT2x answer only when the id byte is its own. `Conflict` is a part that names another family or member than the board declared, and the report keeps what the part said. `Ambiguous` is a Bosch part whose id registers name two families, and declaring the family settles it. `NoAnswer` means no transaction of the step succeeded, most often an empty address. `Unrecognized` means something answered and no reply named a family, or a later transaction failed, and `detail` keeps the helper's error. `NoAnswer`, `Unrecognized` and `Resolved` add nothing. A variant of 0 means the member is not known, as for an SGP40 or SGP41, which give no product id.

What the planner does not know.

- Any part not in its table. A board with such a part must reserve its address. The planner never proves an address is free.
- Whether a hazard is really absent. That is the board's promise.
- A SEN6x stopped by the warm-boot prepare. `sen6x_stopped_ms` holds the `millis` reading taken right before the stop, and the board's own `Sen6x` must not start a SEN63C, a SEN69C or an unknown member until `Sen6x::kCo2ConditioningMs` after it.
- Nothing here has run on hardware. The tests use models written from the family headers.

### Module columns

`resolve()` takes a module's `kColumns` and any table whose rows have a `name`, and gives each column's index at build time. A column missing from the table stops the build with `module_column_missing_from_board_fields` in the diagnostic.

```cpp
#include <embedded_sensor_codecs/module.h>

struct Field { const char *name; /* your type, unit ... */ };
constexpr std::array<Field, 3> kFields{{{"temperature_c"}, {"pressure_hpa"}, {"relative_humidity_percent"}}};
constexpr std::array<std::string_view, 2> kColumns{"relative_humidity_percent", "temperature_c"};
constexpr auto kSlots = embedded_sensor_codecs::resolve(kColumns, std::span{kFields});
static_assert(kSlots == embedded_sensor_codecs::Slots<2>{2, 0});
```

A board with two modules that write the same quantity gives one of them another column name. Each `resolve()` overload has a form that takes a `std::array<Rename, R>`. A rename of a column the module does not have, of a column outside the selected segments, or two renames of one column stop the build. `slots_disjoint()` then proves that no column is written by two modules, so a forgotten rename fails the build too.

```cpp
namespace esc = embedded_sensor_codecs;

constexpr std::array<Field, 3> kBoard{{{"ambient_temperature_c"}, {"pms_ambient_temperature_c"}, {"pm25_ug_m3"}}};
constexpr std::array<std::string_view, 2> kPms{"pm25_ug_m3", "ambient_temperature_c"};
constexpr std::array<std::string_view, 1> kSen{"ambient_temperature_c"};
constexpr std::array<esc::Rename, 1> kPmsRenames{{{.column = "ambient_temperature_c", .board_name = "pms_ambient_temperature_c"}}};
constexpr auto kPmsSlots = esc::resolve(kPms, kPmsRenames, std::span{kBoard});
constexpr auto kSenSlots = esc::resolve(kSen, std::span{kBoard});
static_assert(esc::slots_disjoint(kPmsSlots, kSenSlots), "two modules write one board column");
```

## Errors

| Enum | Values |
| :--- | :--- |
| `PmsError` | `NoFrame`, `Undetermined`, `Fault` |
| `Sen6xError` | `IoUnset`, `WriteNack`, `ReadNack`, `Crc`, `BadText`, `RestartTooSoon`, `OutOfRange`, `ConditioningWindow`, `UnknownVariant`, `NotSupported` |
| `Sps30Error` | `IoUnset`, `WriteNack`, `ReadNack`, `Crc`, `BadText`, `UnknownProduct` |
| `Sen5xError` | `IoUnset`, `WriteNack`, `ReadNack`, `Crc`, `BadText`, `UnknownProduct`, `NotSupported` |
| `Sensirion0x69Error` | `IoUnset`, `NoAnswer`, `Unrecognized` |
| `Sgp4xError` | `IoUnset`, `WriteNack`, `ReadNack`, `Crc`, `VariantUndeclared`, `Unsupported`, `OutOfRange`, `UnexpectedReply` |
| `Sfa30Error` | `IoUnset`, `WriteNack`, `ReadNack`, `Crc`, `BadText`, `WrongCommand`, `DeviceError`, `NoData`, `BadLength`, `WrongAddress` |
| `Ens160Error` | `IoUnset`, `ReadFailed`, `WriteFailed`, `UnknownPartId`, `BadAddress`, `OutOfRange`, `NotReady` |
| `Scd4xError` | `IoUnset`, `WriteNack`, `ReadNack`, `Crc`, `OutOfRange`, `UnknownVariant`, `VariantUnavailable`, `FrcFailed`, `NotSupported` |
| `Scd30Error` | `IoUnset`, `WriteNack`, `ReadNack`, `Crc`, `OutOfRange` |
| `SenseairS8Error` | `Exception`, `UnexpectedReply`, `OutOfRange` |
| `Mhz19Error` | `NotIdentifiable`, `OutOfRange` |
| `Ltr553Error` | `IoUnset`, `IdReadFailed`, `WrongId`, `WriteFailed`, `UnknownRevision` |
| `Max17048Error` | `ReadFailed`, `WriteFailed`, `WriteUnset`, `VerifyFailed` |
| `Sht4xError` | `IoUnset`, `BadAddress`, `WriteNack`, `ReadNack`, `Crc`, `Unstable` |
| `Sht3xError` | `IoUnset`, `BadAddress`, `WriteNack`, `ReadNack`, `Crc`, `Unstable` |
| `Sht2xError` | `IoUnset`, `WriteNack`, `ReadNack`, `Crc`, `WrongQuantity`, `NotSupported`, `BadArgument`, `Unrecognized`, `BadAddress`, `ZeroId` |
| `Hdc1080Error` | `IoUnset`, `WriteNack`, `ReadNack`, `Unrecognized` |
| `Aht2xError` | `IoUnset`, `WriteNack`, `ReadNack`, `Crc`, `Busy`, `Uncalibrated`, `NotIdentifiable`, `NotSupported` |
| `ClimateIdentifyError` | `IoUnset`, `NoDevice`, `Unrecognized` |
| `Bme280Error` | `IoUnset`, `ReadFailed`, `WriteUnset`, `WriteFailed`, `UnknownChipId`, `InvalidAddress`, `InvalidCalibration`, `NvmCopying` |
| `Bme68xError` | `IoUnset`, `ReadFailed`, `WriteUnset`, `WriteFailed`, `UnknownChipId`, `UnknownVariant`, `InvalidAddress`, `InvalidHeater`, `InvalidField`, `InvalidCalibration`, `HeaterTargetTooHigh` |
| `Bmp3xxError` | `IoUnset`, `ReadFailed`, `WriteUnset`, `WriteFailed`, `UnknownChipId`, `InvalidAddress`, `OdrTooFast`, `InvalidCalibration` |
| `Bmp5xxError` | `IoUnset`, `ReadFailed`, `WriteUnset`, `WriteFailed`, `UnknownChipId`, `InvalidAddress`, `OdrTooFast`, `NotStandby`, `UnknownRevision` |
| `BoschIdentifyError` | `IoUnset`, `ReadFailed`, `UnknownChipId`, `Ambiguous`, `UnknownVariant`, `InvalidAddress`, `UnknownRevision` |
| `ScanPlanError` | `AddressOutOfRange`, `DeclaredOutsideFamily`, `DeclaredTwice`, `DeclaredReserved`, `DeclaredExcluded`, `VariantInvalid`, `VariantRequired`, `PreferenceInvalid` |
| `ScanRunError` | `IoUnset`, `ClockUnset` |
| `InitErrorCode` | The value of any module's own `InitError`, through `init_error()` |

`sen6x_error_name`, `sps30_error_name`, `sen5x_error_name`, `sensirion_0x69_error_name`, `sgp4x_error_name`, `sfa30_error_name`, `ens160_error_name`, `scd4x_error_name`, `scd30_error_name`, `senseair_s8_error_name`, `mhz19_error_name`, `ltr553_error_name`, `max17048_error_name`, `sht4x_error_name`, `sht3x_error_name`, `sht2x_error_name`, `hdc1080_error_name`, `aht2x_error_name`, `climate_identify_error_name`, `bme280_error_name`, `bme68x_error_name`, `bmp3xx_error_name`, `bmp5xx_error_name`, `bosch_identify_error_name`, `scan_plan_error_name`, `scan_run_error_name` and `clear_result_name` return short words such as `"write-nack"`, safe for `%s`.

## Migrating from the OpenSensor firmware headers

The firmware kept this code in `firmware/common/sensors/src/` and `firmware/common/logger/src/os_sensor_module.h`. Behaviour, bus traffic, scaling and every decoded value are the same. The API follows the firmware C++ rules, so some calls changed.

| Firmware | This library |
| :--- | :--- |
| `#include "pms_frame.h"`, `namespace plantower` | `#include <embedded_sensor_codecs/pms_frame.h>`, `namespace embedded_sensor_codecs::plantower` |
| `bool Parser::push(std::uint8_t, Frame &)` | `std::optional<Frame> Parser::push(std::uint8_t)` |
| `#include "pms_status.h"` | `#include <embedded_sensor_codecs/pms_status.h>`, same functions |
| `#include "os_sen6x.h"`, `namespace opensensor` | `#include <embedded_sensor_codecs/sen6x.h>`, `namespace embedded_sensor_codecs`, same API |
| `Ltr553Io::read(void *, addr, reg, std::uint8_t *, std::size_t)` | `Ltr553Io::read(void *, addr, reg, std::span<std::uint8_t>)` |
| `bool Ltr553::begin()` | `std::expected<void, Ltr553Error> Ltr553::begin()` |
| `Max17048Io::read` and `write` with pointer and size | the same with `std::span<std::uint8_t>` and `std::span<const std::uint8_t>` |
| `bool Max17048::read_version(std::uint16_t &)` | `std::expected<std::uint16_t, Max17048Error> Max17048::read_version()` |
| `Max17048ClearResult` enum | `Max17048ClearResult` is `std::expected<Max17048ResetIndicator, Max17048Error>`. `clear_result_name()` returns the same words |
| `Max17048ModelCalibration::model` as `std::uint8_t[64]` | `std::array<std::uint8_t, 64>` |
| `ossensor::InitErrorCode`, `init_error`, `Slot`, `Slots`, `kNoSlot`, `resolve` | the same names in `embedded_sensor_codecs` |

`ossensor::Module`, `init_module`, `init_all`, `Writer` and the slot write helpers stay in the firmware, because they take its row and field types. The generated `<id>_module.h` headers stay there too, next to the manifests they come from.

## Reproducible images

With `EMBEDDED_SENSOR_CODECS_MAP_PATHS` on, the default, CMake adds `-ffile-prefix-map` so this checkout becomes `embedded-sensor-codecs` and its build directory becomes `embedded-sensor-codecs-build`. The checkout map is public, because your debug info names the header directory. Turn it off with `-DEMBEDDED_SENSOR_CODECS_MAP_PATHS=OFF` if you map paths yourself. The code never uses `__FILE__`.

CI builds `examples/basic` with `CONFIG_APP_REPRODUCIBLE_BUILD=y` from two checkout paths on every pull request, compares the two `.bin` files and checks that neither `.bin` nor `.elf` holds a checkout path. The IDF Component Manager finds an `override_path` component by its directory name, so keep the checkout folder named `embedded-sensor-codecs`.

## Develop

The host commands are the same on macOS and Linux. They need Clang, CMake 3.21 or later and Make.

| System | Install |
| :--- | :--- |
| macOS | `xcode-select --install`, then CMake from [cmake.org](https://cmake.org/download/) or `brew install cmake` |
| Fedora | `sudo dnf install clang cmake make` |
| Ubuntu 26.04 | `sudo apt install clang cmake make` |

On Linux, Clang must be version 19 or later. The default Clang 18 of Ubuntu 24.04 is too old.

```bash
cmake --preset dev        # Debug, ASan, UBSan and library assertions, writes build/compile_commands.json for clangd
cmake --build --preset dev
ctest --preset dev
cmake --preset release && cmake --build --preset release && ctest --preset release
```

Both presets use `clang++` from your `PATH`. The system GCC is not the default because some distributions, such as Fedora, package its sanitizer libraries separately, and the tests then fail to link. To use another compiler, run `cmake --preset dev --fresh -DCMAKE_CXX_COMPILER=g++-15`.

Keep `--fresh` when you change the compiler of an existing build folder. Without it CMake resets the cache and drops the build type and the sanitizers, and the configure still succeeds. `--fresh` needs CMake 3.24. With an older CMake, delete the build folder first.

**ESP-IDF build.** CI builds the example on Linux only. It has not been run on macOS. Install ESP-IDF 6.1.1 with Espressif's guide for [macOS](https://docs.espressif.com/projects/esp-idf/en/v6.1.1/esp32s3/get-started/macos-setup.html) or [Linux](https://docs.espressif.com/projects/esp-idf/en/v6.1.1/esp32s3/get-started/linux-setup.html). [Activate it](https://docs.espressif.com/projects/esp-idf/en/v6.1.1/esp32s3/get-started/linux-macos-start-project.html#activate-the-environment) in your terminal, then run this from the repository root.

```bash
cd examples/basic
idf.py set-target esp32s3
idf.py build
```

All tests run on fake buses. `test_pms_frame`, `test_pms_status`, `test_sen6x`, `test_ltr553`, `test_max17048` and `test_module` are ported from the firmware host tests (`pms-frame-test`, `pms-wake-test`, `sen6x-test`, `ltr553-test`, `max17048-test` and the board-neutral part of `sensor-module-test`). `test_pms_answer` (with a reference copy of the release 1.0.0 parser), `test_sps30`, `test_sen5x`, `test_sensirion_0x69` (on the shared fake bus in `tests/fake_sensirion_bus.h`), `test_sgp4x`, `test_sfa30`, `test_ens160`, `test_sen6x_family`, `test_scd4x`, `test_scd30`, `test_senseair_s8`, `test_mhz19`, the rename tests in `test_module` and the temperature and humidity tests (`test_sht4x`, `test_sht3x`, `test_sht2x`, `test_hdc1080`, `test_aht2x`, `test_climate_identify`, on the shared fake bus in `tests/climate_fake_bus.h`), the Bosch tests (`test_bme280`, `test_bme68x`, `test_bmp3xx`, `test_bmp5xx`, `test_bosch_identify`, on `tests/bosch_fake_bus.h`) and `test_i2c_scan` were written here. `test_headers` compiles every header with `-fno-exceptions -fno-rtti`. `test_check` covers `fails_with()` in `tests/check.h`, the helper the tests use to expect an error. The `refuses_*` tests build sources in `tests/negative/` that must fail, a module column missing from the table, a rename of an unknown, unselected or repeated column, two modules on one board column, a PMS layout table with two quantities on one word, a dropped `[[nodiscard]]` result or identity from each driver family, a CRC word or reply of the wrong size, a string reply over 16 words, an SFA30 UART payload over 255 bytes, a `climate_crc8` span without a fixed extent, SHT4x, SHT3x and AHT20 replies of the wrong length, a SEN6x descriptor with a word count out of range, PM, RH and T out of order, a sentinel that disagrees with its type, a field past its reply, a repeated field, a raw field among measured values or the other way round, or capabilities and command groups that disagree with its fields, and a reply passed to the decode of another SEN6x variant or an unknown variant, an S8 read of 0 or more than 6 registers, an MH-Z19C command its manual does not document, a SEN5x, SGP4x or ENS160 reply of the wrong size, a SEN5x descriptor table with a row whose bit is not its variant's, a repeated variant or members that disagree with `kSen5xAllMembers`, a Bosch calibration or data block one byte short, and an I2C scan table with rows out of order, a row outside its family's addresses, a family address with no row, a row without a helper or with another family's helper, and a group helper at the wrong address or on rows whose hazards differ, and check the diagnostic names the reason.

## License and attribution

All code in this repository is Walkthru.Earth code, licensed under the **Creative Commons Attribution 4.0 International Public License (CC-BY-4.0)**. See [`LICENSE`](LICENSE) and [`NOTICE`](NOTICE).

> **Attribution.** Any application, firmware image, product, dataset or document that uses `embedded-sensor-codecs` must credit **Walkthru.Earth** ([https://walkthru.earth](https://walkthru.earth)) in a visible place. For example
>
> *"Sensor codecs by [Walkthru.Earth](https://walkthru.earth) (`walkthru-earth/embedded-sensor-codecs`), licensed under CC-BY-4.0."*

There is no third-party code. The drivers were written from the public datasheets, and no Sensirion, Plantower, Lite-On, Analog Devices, ScioSense, Senseair or Winsen driver code is copied. [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md) records the origin of every file and the datasheets cited.
