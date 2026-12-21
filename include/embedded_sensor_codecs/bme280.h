#pragma once

// Bosch Sensortec BMP280 and BME280 over I2C, header only and bus agnostic.
// The two parts share one register map, and the BME280 adds humidity. Written
// from the BMP280 datasheet BST-BMP280-DS001-26 (revision 1.26, October 2021)
// and the BME280 datasheet BST-BME280-DS001-24 (revision 1.24, February
// 2024, published as bst-bme280-ds002.pdf, whose page footers still read
// BST-BME280-DS001-23). No Bosch driver code is copied.
//
// Addresses (BMP280 5.2, BME280 6.2). 0x76 with SDO to GND, 0x77 with SDO to
// VDDIO. Register reads are a register address write and a repeated start
// read. A burst read auto increments (BMP280 5.2.2, BME280 6.2.2).
//
// Identity (BMP280 4.3.1, BME280 5.4.1 and table 17). Register 0xD0 reads
// 0x58 on a BMP280 and 0x60 on a BME280. Engineering samples of the BMP280
// read 0x56 or 0x57 and are not accepted here.
//
// Compensation. Both datasheets publish an integer version (BMP280 3.11.3,
// BME280 4.2.3) and a double precision floating point version (BMP280 8.1,
// BME280 8.1). This header implements the integer version, temperature in
// 32-bit, pressure in the 64-bit Q24.8 form and humidity in the 32-bit Q22.10
// form. The ESP32-S3 has a single precision FPU only, so the double version
// would run in software, and BMP280 3.11.1 recommends floating point only for
// PC class targets. The integer version is also exact to the published
// worked example (BMP280 3.12). The 32-bit pressure alternative (BMP280 8.2,
// BME280 8.2) is not implemented.
//
// Measurement time (BME280 9.1). The typical and maximum formulas are
// computed in whole microseconds. The BMP280 datasheet prints only the
// resulting table (BMP280 3.8.1, table 13), and the BME280 formula without
// humidity reproduces every row of it.

#include "embedded_sensor_codecs/bosch_common.h"
#include "embedded_sensor_codecs/version.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <limits>
#include <optional>
#include <span>
#include <string_view>
#include <utility>

namespace embedded_sensor_codecs {

// Explicit values, 0 is never used.
enum class Bme280Variant : std::uint8_t {
  Bmp280 = 1, // pressure and temperature
  Bme280 = 2, // pressure, temperature and humidity
};

[[nodiscard]] constexpr std::string_view
bme280_variant_name(Bme280Variant variant) noexcept {
  switch (variant) {
  case Bme280Variant::Bmp280:
    return "bmp280";
  case Bme280Variant::Bme280:
    return "bme280";
  }
  return "unknown";
}

// Why a BMP280 or BME280 call failed. Success is the value side of
// std::expected.
enum class [[nodiscard]] Bme280Error : std::uint8_t {
  IoUnset = 1,        // no read callback, no bus traffic at all
  ReadFailed = 2,     // a read got a NACK, a bus error or too few bytes
  WriteUnset = 3,     // no write callback, nothing was written
  WriteFailed = 4,    // a write got a NACK or a bus error
  UnknownChipId = 5,  // 0xD0 holds neither 0x58 nor 0x60
  InvalidAddress = 6, // not 0x76 or 0x77, no bus traffic at all
  // par_t1 or par_p1 reads 0x0000 or 0xFFFF, or the BME280 humidity block
  // reads all 0x00 or all 0xFF. A blank NVM or a stuck bus, see stuck_word()
  // in bosch_common.h.
  InvalidCalibration = 7,
  NvmCopying = 8, // im_update is set, read the calibration again later
};

[[nodiscard]] constexpr const char *
bme280_error_name(Bme280Error error) noexcept {
  switch (error) {
  case Bme280Error::IoUnset:
    return "io-unset";
  case Bme280Error::ReadFailed:
    return "read-failed";
  case Bme280Error::WriteUnset:
    return "write-unset";
  case Bme280Error::WriteFailed:
    return "write-failed";
  case Bme280Error::UnknownChipId:
    return "unknown-chip-id";
  case Bme280Error::InvalidAddress:
    return "invalid-address";
  case Bme280Error::InvalidCalibration:
    return "invalid-calibration";
  case Bme280Error::NvmCopying:
    return "nvm-copying";
  }
  return "unknown";
}

// What identify() found.
struct Bme280Identity {
  Bme280Variant variant = Bme280Variant::Bmp280;
  std::uint8_t address = 0;
  std::uint8_t chip_id = 0; // register 0xD0
};

// What one variant can do. The standby times are the t_sb codes 0 to 7 of
// the config register in microseconds (BMP280 3.6.3 table 11, BME280 5.4.6
// table 27). Codes 6 and 7 differ between the parts.
struct Bme280Capabilities {
  Bme280Variant variant = Bme280Variant::Bmp280;
  std::uint8_t chip_id = 0;
  bool humidity = false;
  std::array<std::uint32_t, 8> standby_us{};
};

inline constexpr std::array<Bme280Capabilities, 2> kBme280Capabilities{{
    {.variant = Bme280Variant::Bmp280,
     .chip_id = 0x58,
     .humidity = false,
     .standby_us = {500, 62500, 125000, 250000, 500000, 1000000, 2000000,
                    4000000}},
    {.variant = Bme280Variant::Bme280,
     .chip_id = 0x60,
     .humidity = true,
     .standby_us = {500, 62500, 125000, 250000, 500000, 1000000, 10000,
                    20000}},
}};

[[nodiscard]] constexpr const Bme280Capabilities &
bme280_capabilities(Bme280Variant variant) noexcept {
  return variant == Bme280Variant::Bme280 ? kBme280Capabilities[1]
                                          : kBme280Capabilities[0];
}

// osrs_t, osrs_p and osrs_h codes (BMP280 tables 21 and 22, BME280 tables 20,
// 23 and 24). The datasheets map every code above 5 to x16 too. A skipped
// channel reads its reset value, 0x80000 for pressure and temperature and
// 0x8000 for humidity, which decode() turns into an empty value.
enum class Bme280Oversampling : std::uint8_t {
  Skipped = 0,
  X1 = 1,
  X2 = 2,
  X4 = 3,
  X8 = 4,
  X16 = 5,
};

// IIR filter coefficient codes (BMP280 3.3.3 table 6 and 4.3.5, BME280 5.4.6
// table 28). Every code above 4 is 16 too.
enum class Bme280Filter : std::uint8_t {
  Off = 0,
  Coefficient2 = 1,
  Coefficient4 = 2,
  Coefficient8 = 3,
  Coefficient16 = 4,
};

// t_sb codes. Codes 6 and 7 mean 2000 ms and 4000 ms on the BMP280 but 10 ms
// and 20 ms on the BME280, so they are named by code.
enum class Bme280Standby : std::uint8_t {
  Ms0p5 = 0,
  Ms62p5 = 1,
  Ms125 = 2,
  Ms250 = 3,
  Ms500 = 4,
  Ms1000 = 5,
  Code6 = 6,
  Code7 = 7,
};

// mode[1:0] (BMP280 3.6 table 10, BME280 5.4.5 table 25). 01 and 10 are both
// forced mode, this header writes 01.
enum class Bme280Mode : std::uint8_t {
  Sleep = 0,
  Forced = 1,
  Normal = 3,
};

// Measurement settings. The defaults are the lowest setting that measures
// every channel. `humidity` is ignored on the BMP280. `standby` matters only
// in normal mode.
struct Bme280Config {
  Bme280Oversampling temperature = Bme280Oversampling::X1;
  Bme280Oversampling pressure = Bme280Oversampling::X1;
  Bme280Oversampling humidity = Bme280Oversampling::X1;
  Bme280Filter filter = Bme280Filter::Off;
  Bme280Standby standby = Bme280Standby::Ms0p5;
};

// The three control bytes for one config and mode. ctrl_hum is 0 on the
// BMP280, which has no such register.
struct Bme280Registers {
  std::uint8_t ctrl_hum = 0;  // 0xF2, osrs_h[2:0]
  std::uint8_t ctrl_meas = 0; // 0xF4, osrs_t[7:5] osrs_p[4:2] mode[1:0]
  std::uint8_t config = 0;    // 0xF5, t_sb[7:5] filter[4:2], spi3w_en 0
};

// Typical and maximum conversion time of one measurement.
struct Bme280MeasurementTime {
  std::uint32_t typical_us = 0;
  std::uint32_t max_us = 0;
};

// Trimming words (BMP280 3.11.2 table 17, BME280 4.2.2 table 16), with the
// signedness the tables give. The humidity words are 0 on the BMP280.
struct Bme280Calibration {
  std::uint16_t t1 = 0;
  std::int16_t t2 = 0;
  std::int16_t t3 = 0;
  std::uint16_t p1 = 0;
  std::int16_t p2 = 0;
  std::int16_t p3 = 0;
  std::int16_t p4 = 0;
  std::int16_t p5 = 0;
  std::int16_t p6 = 0;
  std::int16_t p7 = 0;
  std::int16_t p8 = 0;
  std::int16_t p9 = 0;
  std::uint8_t h1 = 0;
  std::int16_t h2 = 0;
  std::uint8_t h3 = 0;
  std::int16_t h4 = 0; // 12-bit, sign extended
  std::int16_t h5 = 0; // 12-bit, sign extended
  std::int8_t h6 = 0;
};

// Raw ADC words from the data burst at 0xF7 (BMP280 4.3.6 and 4.3.7, BME280
// 5.4.7 to 5.4.9). Pressure and temperature are 20-bit, humidity 16-bit.
struct Bme280Raw {
  std::uint32_t pressure = 0;
  std::uint32_t temperature = 0;
  std::uint16_t humidity = 0x8000; // the skipped value on the BMP280
};

// Exact integer temperature output and the t_fine value the pressure and
// humidity formulas need.
struct Bme280Temperature {
  std::int32_t centi_c = 0; // 0.01 °C, "5123" is 51.23 °C
  std::int32_t t_fine = 0;
};

// One decoded measurement. A value is empty when its channel was skipped,
// when the variant has no such channel, when the formula overflowed on a
// corrupt calibration word or when it fell outside the range in
// bosch_common.h. Pressure and humidity need a temperature, so a temperature
// out of range empties all three. `out_of_range` is set when decode()
// dropped a value for its range. The raw words are kept for diagnostics.
struct Bme280Values {
  Bme280Raw raw{};
  std::optional<float> temperature_c;
  std::optional<float> pressure_hpa;
  std::optional<float> relative_humidity_percent;
  bool out_of_range = false;
};

// The status register 0xF3 (BMP280 4.3.3, BME280 5.4.4).
struct Bme280Status {
  std::uint8_t raw = 0;
  // A conversion is running.
  [[nodiscard]] constexpr bool measuring() const noexcept {
    return (raw & 0x08) != 0;
  }
  // The NVM trimming words are being copied, do not read them yet.
  [[nodiscard]] constexpr bool im_update() const noexcept {
    return (raw & 0x01) != 0;
  }
};

class Bme280 {
public:
  static constexpr std::array<std::uint8_t, 2> kAddresses{0x76, 0x77};
  static constexpr std::uint8_t kRegCalibration0 = 0x88; // to 0xA1
  static constexpr std::size_t kCalibration0Size = 26;
  static constexpr std::uint8_t kRegChipId = 0xD0;
  static constexpr std::uint8_t kRegReset = 0xE0;
  static constexpr std::uint8_t kRegCalibration1 = 0xE1; // to 0xE7, BME280
  static constexpr std::size_t kCalibration1Size = 7;
  static constexpr std::uint8_t kRegCtrlHum = 0xF2;
  static constexpr std::uint8_t kRegStatus = 0xF3;
  static constexpr std::uint8_t kRegCtrlMeas = 0xF4;
  static constexpr std::uint8_t kRegConfig = 0xF5;
  static constexpr std::uint8_t kRegData = 0xF7; // to 0xFC, 0xFE on BME280
  static constexpr std::uint8_t kResetWord = 0xB6;
  static constexpr std::uint8_t kChipIdBmp280 = 0x58;
  static constexpr std::uint8_t kChipIdBme280 = 0x60;
  static constexpr std::uint32_t kSkippedPressureTemperature = 0x80000;
  static constexpr std::uint16_t kSkippedHumidity = 0x8000;
  // Time from VDD and VDDIO above their minimum to the first communication
  // (BMP280 1 table 2, BME280 1.1 table 1). The soft reset runs the complete
  // power-on reset procedure (BMP280 4.3.2, BME280 5.4.2), so wait this long
  // after soft_reset() too and then poll im_update().
  static constexpr std::uint32_t kStartupMs = 2;
  // Humidity in Q22.10 never exceeds 100 %RH (BME280 4.2.3).
  static constexpr std::int64_t kHumidityQ22p10Max = 419430400;
  // What decode() reports, the operating range of -40 to 85 °C and 300 to
  // 1100 hPa (key features and operating conditions of both datasheets)
  // widened by the margin in bosch_common.h.
  static constexpr std::int32_t kMinTemperatureCentiC =
      kBoschMinTemperatureCentiC;
  static constexpr std::int32_t kMaxTemperatureCentiC =
      kBoschMaxTemperatureCentiC;
  static constexpr std::int32_t kMinPressurePa = kBoschMinPressurePa;
  static constexpr std::int32_t kMaxPressurePa = kBoschMaxPressurePa1100;

  constexpr Bme280(const BoschIo &io, const Bme280Identity &identity) noexcept
      : io_(io), identity_(identity) {}

  [[nodiscard]] constexpr const Bme280Identity &identity() const noexcept {
    return identity_;
  }

  // One read of register 0xD0. The read first writes 0xD0 as the register
  // pointer. A BMx280 takes no setting from that, but every other device at
  // the address receives the byte. A TI TCA9548A I2C switch at 0x76 or 0x77
  // stores it as its channel mask, so this call leaves its channels 4, 6 and
  // 7 selected together. **Never call this at an address that may hold an
  // I2C switch, unless the board selects its channel again afterwards.**
  // bosch_identify.h has the details and tells this family apart from the
  // BME68x and the BMP3xx. Call this one only when the board is known to
  // carry a BMP280 or a BME280. A BMP390 has 0x60 at register 0x00 and its
  // datasheet gives no value for 0xD0.
  [[nodiscard]] static std::expected<Bme280Identity, Bme280Error>
  identify(const BoschIo &io, std::uint8_t address) noexcept {
    if (address != kAddresses[0] && address != kAddresses[1])
      return std::unexpected(Bme280Error::InvalidAddress);
    if (io.read == nullptr)
      return std::unexpected(Bme280Error::IoUnset);
    std::array<std::uint8_t, 1> id{};
    if (!io.read(io.context, address, kRegChipId, id))
      return std::unexpected(Bme280Error::ReadFailed);
    const auto variant = variant_from_chip_id(id[0]);
    if (!variant)
      return std::unexpected(Bme280Error::UnknownChipId);
    return Bme280Identity{.variant = *variant, .address = address,
                          .chip_id = id[0]};
  }

  [[nodiscard]] static constexpr std::optional<Bme280Variant>
  variant_from_chip_id(std::uint8_t chip_id) noexcept {
    for (const auto &capability : kBme280Capabilities)
      if (capability.chip_id == chip_id)
        return capability.variant;
    return std::nullopt;
  }

  [[nodiscard]] std::expected<Bme280Status, Bme280Error>
  read_status() const noexcept {
    std::array<std::uint8_t, 1> status{};
    if (const auto error = read_block(kRegStatus, status))
      return std::unexpected(*error);
    return Bme280Status{.raw = status[0]};
  }

  // Reads the status register first and refuses with NvmCopying while
  // im_update is set, because the trimming words are then being copied from
  // the NVM (BMP280 4.3.3, BME280 5.4.4). The part copies them at power-on
  // reset and before every conversion, so call this in sleep mode, before
  // configure() starts a measurement. Then reads 0x88 to 0xA1 and, on the
  // BME280, 0xE1 to 0xE7. Read it once after start-up. The words never
  // change.
  [[nodiscard]] std::expected<Bme280Calibration, Bme280Error>
  read_calibration() const noexcept {
    const auto status = read_status();
    if (!status)
      return std::unexpected(status.error());
    if (status->im_update())
      return std::unexpected(Bme280Error::NvmCopying);
    std::array<std::uint8_t, kCalibration0Size> block0{};
    std::array<std::uint8_t, kCalibration1Size> block1{};
    if (const auto error = read_block(kRegCalibration0, block0))
      return std::unexpected(*error);
    if (identity_.variant == Bme280Variant::Bme280)
      if (const auto error = read_block(kRegCalibration1, block1))
        return std::unexpected(*error);
    return parse_calibration(identity_.variant, block0, block1);
  }

  // One burst read of the data registers, as BMP280 3.9 and BME280 4 ask, so
  // the shadowing keeps the words of one measurement together.
  [[nodiscard]] std::expected<Bme280Raw, Bme280Error> read_raw() const noexcept {
    std::array<std::uint8_t, 8> data{};
    const std::size_t size =
        identity_.variant == Bme280Variant::Bme280 ? 8 : 6;
    if (const auto error =
            read_block(kRegData, std::span<std::uint8_t>{data}.first(size)))
      return std::unexpected(*error);
    return parse_raw(identity_.variant, data);
  }

  [[nodiscard]] std::expected<Bme280Values, Bme280Error>
  read(const Bme280Calibration &calibration) const noexcept {
    const auto raw = read_raw();
    if (!raw)
      return std::unexpected(raw.error());
    return decode(identity_.variant, calibration, *raw);
  }

  // Writes ctrl_meas in sleep mode first, because config writes in normal
  // mode may be ignored (BMP280 4.3.5, BME280 5.4.6). Then ctrl_hum on the
  // BME280, then config, then ctrl_meas with the mode, because a ctrl_hum
  // change takes effect only after a ctrl_meas write (BME280 5.4.3). Forced
  // mode starts one measurement and the part returns to sleep. Wait
  // measurement_time().max_us or poll measuring() before read().
  [[nodiscard]] std::expected<void, Bme280Error>
  configure(const Bme280Config &config, Bme280Mode mode) const noexcept {
    const auto sleep = encode(identity_.variant, config, Bme280Mode::Sleep);
    const auto target = encode(identity_.variant, config, mode);
    if (const auto error = write_byte(kRegCtrlMeas, sleep.ctrl_meas))
      return std::unexpected(*error);
    if (identity_.variant == Bme280Variant::Bme280)
      if (const auto error = write_byte(kRegCtrlHum, target.ctrl_hum))
        return std::unexpected(*error);
    if (const auto error = write_byte(kRegConfig, target.config))
      return std::unexpected(*error);
    if (const auto error = write_byte(kRegCtrlMeas, target.ctrl_meas))
      return std::unexpected(*error);
    return {};
  }

  // Writes 0xB6 to 0xE0. Wait kStartupMs before the next access.
  [[nodiscard]] std::expected<void, Bme280Error> soft_reset() const noexcept {
    if (const auto error = write_byte(kRegReset, kResetWord))
      return std::unexpected(*error);
    return {};
  }

  [[nodiscard]] static constexpr Bme280Registers
  encode(Bme280Variant variant, const Bme280Config &config,
         Bme280Mode mode) noexcept {
    const auto code = [](auto value) {
      return static_cast<std::uint8_t>(std::to_underlying(value) & 0x07);
    };
    return {
        .ctrl_hum = variant == Bme280Variant::Bme280 ? code(config.humidity)
                                                     : std::uint8_t{0},
        .ctrl_meas = static_cast<std::uint8_t>(
            (code(config.temperature) << 5) | (code(config.pressure) << 2) |
            (std::to_underlying(mode) & 0x03)),
        .config = static_cast<std::uint8_t>((code(config.standby) << 5) |
                                            (code(config.filter) << 2)),
    };
  }

  // Oversampling factor of a code, 0 when skipped.
  [[nodiscard]] static constexpr std::uint32_t
  oversampling_factor(Bme280Oversampling oversampling) noexcept {
    const auto code = std::to_underlying(oversampling);
    return code == 0 ? 0u : 1u << (code > 5 ? 4 : code - 1);
  }

  // BME280 9.1. typ = 1 + 2 T + (2 P + 0.5) + (2 H + 0.5) ms and max = 1.25
  // + 2.3 T + (2.3 P + 0.575) + (2.3 H + 0.575) ms, where T, P and H are the
  // oversampling factors and a bracket counts only when its channel runs.
  [[nodiscard]] static constexpr Bme280MeasurementTime
  measurement_time(Bme280Variant variant, const Bme280Config &config) noexcept {
    const auto t = oversampling_factor(config.temperature);
    const auto p = oversampling_factor(config.pressure);
    const auto h = variant == Bme280Variant::Bme280
                       ? oversampling_factor(config.humidity)
                       : 0u;
    Bme280MeasurementTime time{.typical_us = 1000 + 2000 * t,
                               .max_us = 1250 + 2300 * t};
    if (p != 0) {
      time.typical_us += 2000 * p + 500;
      time.max_us += 2300 * p + 575;
    }
    if (h != 0) {
      time.typical_us += 2000 * h + 500;
      time.max_us += 2300 * h + 575;
    }
    return time;
  }

  // Normal mode period, measurement time plus standby (BMP280 3.8.2, BME280
  // 9.3). The output data rate is its inverse.
  [[nodiscard]] static constexpr Bme280MeasurementTime
  normal_period(Bme280Variant variant, const Bme280Config &config) noexcept {
    const auto measure = measurement_time(variant, config);
    const auto standby = bme280_capabilities(variant)
                             .standby_us[std::to_underlying(config.standby) & 7];
    return {.typical_us = measure.typical_us + standby,
            .max_us = measure.max_us + standby};
  }

  // `block0` is 0x88 to 0xA1. `block1` is 0xE1 to 0xE7 and is ignored on the
  // BMP280, where 0xA0 and 0xA1 are reserved too. InvalidCalibration when
  // par_t1 or par_p1 reads 0x0000 or 0xFFFF, which also covers a blank
  // `block0`, or when the BME280 `block1` reads all 0x00 or all 0xFF.
  [[nodiscard]] static constexpr std::expected<Bme280Calibration, Bme280Error>
  parse_calibration(Bme280Variant variant,
                    std::span<const std::uint8_t, kCalibration0Size> block0,
                    std::span<const std::uint8_t, kCalibration1Size> block1)
      noexcept {
    using bosch_detail::s16_le;
    using bosch_detail::u16_le;
    Bme280Calibration c{
        .t1 = u16_le(block0[0], block0[1]),
        .t2 = s16_le(block0[2], block0[3]),
        .t3 = s16_le(block0[4], block0[5]),
        .p1 = u16_le(block0[6], block0[7]),
        .p2 = s16_le(block0[8], block0[9]),
        .p3 = s16_le(block0[10], block0[11]),
        .p4 = s16_le(block0[12], block0[13]),
        .p5 = s16_le(block0[14], block0[15]),
        .p6 = s16_le(block0[16], block0[17]),
        .p7 = s16_le(block0[18], block0[19]),
        .p8 = s16_le(block0[20], block0[21]),
        .p9 = s16_le(block0[22], block0[23]),
    };
    if (variant == Bme280Variant::Bme280) {
      // dig_H4 is 0xE4 bits 11:4 and 0xE5 bits 3:0. dig_H5 is 0xE6 bits 11:4
      // and 0xE5 bits 7:4. Both are signed, so the high byte carries the
      // sign (BME280 table 16).
      c.h1 = block0[25];
      c.h2 = s16_le(block1[0], block1[1]);
      c.h3 = block1[2];
      c.h4 = static_cast<std::int16_t>(bosch_detail::s8(block1[3]) * 16 +
                                       (block1[4] & 0x0F));
      c.h5 = static_cast<std::int16_t>(bosch_detail::s8(block1[5]) * 16 +
                                       (block1[4] >> 4));
      c.h6 = bosch_detail::s8(block1[6]);
      if (bosch_detail::blank_block(block1))
        return std::unexpected(Bme280Error::InvalidCalibration);
    }
    if (bosch_detail::stuck_word(c.t1) || bosch_detail::stuck_word(c.p1))
      return std::unexpected(Bme280Error::InvalidCalibration);
    return c;
  }

  // `data` is the burst from 0xF7. Bytes 6 and 7 are humidity on the BME280
  // and are ignored on the BMP280.
  [[nodiscard]] static constexpr Bme280Raw
  parse_raw(Bme280Variant variant,
            std::span<const std::uint8_t, 8> data) noexcept {
    const auto word20 = [](std::uint8_t msb, std::uint8_t lsb,
                           std::uint8_t xlsb) {
      return (static_cast<std::uint32_t>(msb) << 12) |
             (static_cast<std::uint32_t>(lsb) << 4) |
             (static_cast<std::uint32_t>(xlsb) >> 4);
    };
    return {
        .pressure = word20(data[0], data[1], data[2]),
        .temperature = word20(data[3], data[4], data[5]),
        .humidity = variant == Bme280Variant::Bme280
                        ? static_cast<std::uint16_t>((data[6] << 8) | data[7])
                        : kSkippedHumidity,
    };
  }

  // BMP280 3.11.3 and BME280 4.2.3, BMx280_compensate_T_int32. The products
  // run in checked 64-bit, see bosch_common.h. Empty on the skipped value.
  [[nodiscard]] static constexpr std::optional<Bme280Temperature>
  compensate_temperature(const Bme280Calibration &c,
                         std::uint32_t adc_t) noexcept {
    if (adc_t == kSkippedPressureTemperature)
      return std::nullopt;
    bosch_detail::Checked k;
    const std::int64_t adc = adc_t;
    const auto var1 =
        k.shr(k.mul(k.sub(adc >> 3, k.shl(c.t1, 1)), c.t2), 11);
    const auto d = k.sub(adc >> 4, c.t1);
    const auto var2 = k.shr(k.mul(k.shr(k.mul(d, d), 12), c.t3), 14);
    const auto t_fine = k.add(var1, var2);
    const auto t = k.shr(k.add(k.mul(t_fine, 5), 128), 8);
    k.require(t_fine >= std::numeric_limits<std::int32_t>::min() &&
              t_fine <= std::numeric_limits<std::int32_t>::max());
    if (!k.ok())
      return std::nullopt;
    return Bme280Temperature{.centi_c = static_cast<std::int32_t>(t),
                             .t_fine = static_cast<std::int32_t>(t_fine)};
  }

  // BMP280 3.11.3 and BME280 4.2.3, BMx280_compensate_P_int64. Pa in Q24.8,
  // "24674867" is 96386.2 Pa. Where the datasheet returns 0 to avoid a
  // division by zero, this returns empty.
  [[nodiscard]] static constexpr std::optional<std::uint32_t>
  compensate_pressure_q24_8(const Bme280Calibration &c, std::int32_t t_fine,
                            std::uint32_t adc_p) noexcept {
    if (adc_p == kSkippedPressureTemperature)
      return std::nullopt;
    bosch_detail::Checked k;
    auto var1 = k.sub(t_fine, 128000);
    auto var2 = k.mul(k.mul(var1, var1), c.p6);
    var2 = k.add(var2, k.shl(k.mul(var1, c.p5), 17));
    var2 = k.add(var2, k.shl(c.p4, 35));
    var1 = k.add(k.shr(k.mul(k.mul(var1, var1), c.p3), 8),
                 k.shl(k.mul(var1, c.p2), 12));
    var1 = k.shr(k.mul(k.add(std::int64_t{1} << 47, var1), c.p1), 33);
    k.require(var1 != 0);
    auto p = k.sub(1048576, adc_p);
    p = k.div(k.mul(k.sub(k.shl(p, 31), var2), 3125), var1);
    var1 = k.shr(k.mul(k.mul(c.p9, k.shr(p, 13)), k.shr(p, 13)), 25);
    var2 = k.shr(k.mul(c.p8, p), 19);
    p = k.add(k.shr(k.add(k.add(p, var1), var2), 8), k.shl(c.p7, 4));
    k.require(p >= 0 && p <= std::numeric_limits<std::uint32_t>::max());
    if (!k.ok())
      return std::nullopt;
    return static_cast<std::uint32_t>(p);
  }

  // BME280 4.2.3, bme280_compensate_H_int32. %RH in Q22.10, "47445" is
  // 46.333 %RH. Clamped to 0 and 100 %RH as the datasheet does.
  [[nodiscard]] static constexpr std::optional<std::uint32_t>
  compensate_humidity_q22_10(const Bme280Calibration &c, std::int32_t t_fine,
                             std::uint16_t adc_h) noexcept {
    if (adc_h == kSkippedHumidity)
      return std::nullopt;
    bosch_detail::Checked k;
    auto v = k.sub(t_fine, 76800);
    const auto left = k.shr(
        k.add(k.sub(k.sub(k.shl(adc_h, 14), k.shl(c.h4, 20)), k.mul(c.h5, v)),
              16384),
        15);
    const auto inner = k.shr(
        k.mul(k.shr(k.mul(v, c.h6), 10),
              k.add(k.shr(k.mul(v, c.h3), 11), 32768)),
        10);
    const auto right =
        k.shr(k.add(k.mul(k.add(inner, 2097152), c.h2), 8192), 14);
    v = k.mul(left, right);
    v = k.sub(v, k.shr(k.mul(k.shr(k.mul(k.shr(v, 15), k.shr(v, 15)), 7),
                             c.h1),
                       4));
    if (!k.ok())
      return std::nullopt;
    v = v < 0 ? 0 : v;
    v = v > kHumidityQ22p10Max ? kHumidityQ22p10Max : v;
    return static_cast<std::uint32_t>(v >> 12);
  }

  [[nodiscard]] static constexpr Bme280Values
  decode(Bme280Variant variant, const Bme280Calibration &calibration,
         const Bme280Raw &raw) noexcept {
    Bme280Values values;
    values.raw = raw;
    const auto temperature =
        compensate_temperature(calibration, raw.temperature);
    if (!temperature)
      return values;
    if (temperature->centi_c < kMinTemperatureCentiC ||
        temperature->centi_c > kMaxTemperatureCentiC) {
      values.out_of_range = true;
      return values;
    }
    values.temperature_c = static_cast<float>(temperature->centi_c) / 100.0f;
    if (const auto pressure = compensate_pressure_q24_8(
            calibration, temperature->t_fine, raw.pressure)) {
      // Q24.8 Pa, compared in the same unit.
      if (*pressure < std::uint32_t{kMinPressurePa} * 256 ||
          *pressure > std::uint32_t{kMaxPressurePa} * 256)
        values.out_of_range = true;
      else
        values.pressure_hpa = static_cast<float>(*pressure) / 25600.0f;
    }
    if (variant == Bme280Variant::Bme280)
      if (const auto humidity = compensate_humidity_q22_10(
              calibration, temperature->t_fine, raw.humidity))
        values.relative_humidity_percent =
            static_cast<float>(*humidity) / 1024.0f;
    return values;
  }

private:
  [[nodiscard]] std::optional<Bme280Error>
  read_block(std::uint8_t reg, std::span<std::uint8_t> data) const noexcept {
    if (io_.read == nullptr)
      return Bme280Error::IoUnset;
    if (!io_.read(io_.context, identity_.address, reg, data))
      return Bme280Error::ReadFailed;
    return std::nullopt;
  }

  [[nodiscard]] std::optional<Bme280Error>
  write_byte(std::uint8_t reg, std::uint8_t value) const noexcept {
    if (io_.write == nullptr)
      return Bme280Error::WriteUnset;
    const std::array<std::uint8_t, 1> data{value};
    if (!io_.write(io_.context, identity_.address, reg, data))
      return Bme280Error::WriteFailed;
    return std::nullopt;
  }

  BoschIo io_;
  Bme280Identity identity_;
};

// identify() uses the capability table, so the named chip ids must match it.
static_assert(kBme280Capabilities[0].chip_id == Bme280::kChipIdBmp280 &&
              kBme280Capabilities[1].chip_id == Bme280::kChipIdBme280);

} // namespace embedded_sensor_codecs
