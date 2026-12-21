#pragma once

// Bosch Sensortec BMP388 and BMP390 over I2C, header only and bus agnostic.
// The two parts share one register map. Written from the BMP388 datasheet
// BST-BMP388-DS001-07 (revision 1.7, November 2020) and the BMP390 datasheet
// BST-BMP390-DS002-07 (revision 1.7, March 2021). No Bosch driver code is
// copied.
//
// Addresses (BMP388 5.2, BMP390 5.2). 0x76 with SDO to GND, 0x77 with SDO to
// VDDIO. CHIP_ID at 0x00 reads 0x50 on the BMP388 and 0x60 on the BMP390
// (BMP388 4.2 and 4.3.1, BMP390 4.2 and 4.3.1). The BMP390 adds REV_ID at
// 0x01, which reads 0x01. On the BMP388 0x01 is reserved.
//
// Compensation. Both datasheets publish only a single precision floating
// point version (BMP388 9.1 to 9.3, BMP390 8.4 to 8.6), and it is
// implemented here as printed, in float. The ESP32-S3 has a single precision
// FPU, so this runs in hardware there.
//
// Measurement time (BMP388 3.9.2, BMP390 3.9.2). Tconv = 234 + press_en (392
// + 2^osr_p 2000) + temp_en (313 + 2^osr_t 2000) us on the BMP388 and 234 +
// press_en (392 + 2^osr_p 2020) + temp_en (163 + 2^osr_t 2020) us on the
// BMP390. Both formulas give a typical time only. Both datasheets print the
// same table 22 and 23, which matches the BMP390 formula. For x1 and x1 the
// BMP388 formula gives 4939 us and the BMP388 table 4.82 ms, so one of the
// two BMP388 sources is wrong, and this header uses its formula. The table
// maximum is up to 18 % above the typical time. Poll drdy_press and
// drdy_temp in STATUS instead of trusting a wait.

#include "embedded_sensor_codecs/bosch_common.h"
#include "embedded_sensor_codecs/version.h"

#include <array>
#include <limits>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string_view>
#include <utility>

namespace embedded_sensor_codecs {

// Explicit values, 0 is never used.
enum class Bmp3xxVariant : std::uint8_t {
  Bmp388 = 1,
  Bmp390 = 2,
};

[[nodiscard]] constexpr std::string_view
bmp3xx_variant_name(Bmp3xxVariant variant) noexcept {
  switch (variant) {
  case Bmp3xxVariant::Bmp388:
    return "bmp388";
  case Bmp3xxVariant::Bmp390:
    return "bmp390";
  }
  return "unknown";
}

// Why a BMP388 or BMP390 call failed. Success is the value side of
// std::expected.
enum class [[nodiscard]] Bmp3xxError : std::uint8_t {
  IoUnset = 1,        // no read callback, no bus traffic at all
  ReadFailed = 2,     // a read got a NACK, a bus error or too few bytes
  WriteUnset = 3,     // no write callback, nothing was written
  WriteFailed = 4,    // a write got a NACK or a bus error
  UnknownChipId = 5,  // 0x00 holds neither 0x50 nor 0x60
  InvalidAddress = 6, // not 0x76 or 0x77, no bus traffic at all
  OdrTooFast = 7,     // normal mode period not longer than one conversion
  // par_t1 or par_t2 reads 0x0000 or 0xFFFF, a blank NVM or a stuck bus,
  // see stuck_word() in bosch_common.h.
  InvalidCalibration = 8,
};

[[nodiscard]] constexpr const char *
bmp3xx_error_name(Bmp3xxError error) noexcept {
  switch (error) {
  case Bmp3xxError::IoUnset:
    return "io-unset";
  case Bmp3xxError::ReadFailed:
    return "read-failed";
  case Bmp3xxError::WriteUnset:
    return "write-unset";
  case Bmp3xxError::WriteFailed:
    return "write-failed";
  case Bmp3xxError::UnknownChipId:
    return "unknown-chip-id";
  case Bmp3xxError::InvalidAddress:
    return "invalid-address";
  case Bmp3xxError::OdrTooFast:
    return "odr-too-fast";
  case Bmp3xxError::InvalidCalibration:
    return "invalid-calibration";
  }
  return "unknown";
}

struct Bmp3xxIdentity {
  Bmp3xxVariant variant = Bmp3xxVariant::Bmp388;
  std::uint8_t address = 0;
  std::uint8_t chip_id = 0; // register 0x00
  // REV_ID at 0x01, the ASIC mask revision (BMP390 4.3.2, 0x01 at reset).
  // identify() fills it on a BMP390 and leaves it empty on a BMP388, where
  // 0x01 is reserved, or when that read fails.
  std::optional<std::uint8_t> rev_id;
};

// What one variant can do, and the constants of its conversion time formula
// in microseconds.
struct Bmp3xxCapabilities {
  Bmp3xxVariant variant = Bmp3xxVariant::Bmp388;
  std::uint8_t chip_id = 0;
  bool rev_id = false; // REV_ID at 0x01
  std::uint32_t tconv_base_us = 234;
  std::uint32_t tconv_pressure_us = 392;
  std::uint32_t tconv_temperature_us = 0;
  std::uint32_t tconv_per_sample_us = 0;
};

inline constexpr std::array<Bmp3xxCapabilities, 2> kBmp3xxCapabilities{{
    {.variant = Bmp3xxVariant::Bmp388,
     .chip_id = 0x50,
     .rev_id = false,
     .tconv_base_us = 234,
     .tconv_pressure_us = 392,
     .tconv_temperature_us = 313,
     .tconv_per_sample_us = 2000},
    {.variant = Bmp3xxVariant::Bmp390,
     .chip_id = 0x60,
     .rev_id = true,
     .tconv_base_us = 234,
     .tconv_pressure_us = 392,
     .tconv_temperature_us = 163,
     .tconv_per_sample_us = 2020},
}};

[[nodiscard]] constexpr const Bmp3xxCapabilities &
bmp3xx_capabilities(Bmp3xxVariant variant) noexcept {
  return variant == Bmp3xxVariant::Bmp390 ? kBmp3xxCapabilities[1]
                                          : kBmp3xxCapabilities[0];
}

// osr_p and osr_t codes (BMP390 4.3.18 table 43).
enum class Bmp3xxOversampling : std::uint8_t {
  X1 = 0,
  X2 = 1,
  X4 = 2,
  X8 = 3,
  X16 = 4,
  X32 = 5,
};

// iir_filter codes and their coefficients (BMP390 4.3.21 table 46, BMP390
// 3.4.3).
enum class Bmp3xxFilter : std::uint8_t {
  Off = 0,
  Coefficient1 = 1,
  Coefficient3 = 2,
  Coefficient7 = 3,
  Coefficient15 = 4,
  Coefficient31 = 5,
  Coefficient63 = 6,
  Coefficient127 = 7,
};

// odr_sel codes, named after the datasheet rate in Hz (BMP390 4.3.20 table
// 45). The sampling period is 5 ms times 2^code. The table prints 127 as the
// prescaler of code 0x07, a typo for 128, as its 640 ms period shows.
enum class Bmp3xxOdr : std::uint8_t {
  Hz200 = 0,
  Hz100 = 1,
  Hz50 = 2,
  Hz25 = 3,
  Hz12p5 = 4,
  Hz6p25 = 5,
  Hz3p1 = 6,
  Hz1p5 = 7,
  Hz0p78 = 8,
  Hz0p39 = 9,
  Hz0p2 = 10,
  Hz0p1 = 11,
  Hz0p05 = 12,
  Hz0p02 = 13,
  Hz0p01 = 14,
  Hz0p006 = 15,
  Hz0p003 = 16,
  Hz0p0015 = 17,
};

// mode bits 5:4 of PWR_CTRL (BMP390 4.3.17 table 42). 01 and 10 are both
// forced mode, this header writes 01.
enum class Bmp3xxMode : std::uint8_t {
  Sleep = 0,
  Forced = 1,
  Normal = 3,
};

// Measurement settings. The defaults are the "ultra low power" row of BMP390
// table 23. `odr` matters only in normal mode.
struct Bmp3xxConfig {
  bool pressure_enabled = true;
  bool temperature_enabled = true;
  Bmp3xxOversampling pressure = Bmp3xxOversampling::X1;
  Bmp3xxOversampling temperature = Bmp3xxOversampling::X1;
  Bmp3xxFilter filter = Bmp3xxFilter::Off;
  Bmp3xxOdr odr = Bmp3xxOdr::Hz200;
};

// The control bytes for one config and mode.
struct Bmp3xxRegisters {
  std::uint8_t pwr_ctrl = 0; // 0x1B, mode[5:4] temp_en[1] press_en[0]
  std::uint8_t osr = 0;      // 0x1C, osr_t[5:3] osr_p[2:0]
  std::uint8_t odr = 0;      // 0x1D, odr_sel[4:0]
  std::uint8_t config = 0;   // 0x1F, iir_filter[3:1]
};

// NVM trimming words as stored (BMP388 3.11.1 table 23, BMP390 3.11.1 table
// 24), with the size and sign the tables give.
struct Bmp3xxCalibration {
  std::uint16_t t1 = 0;
  std::uint16_t t2 = 0;
  std::int8_t t3 = 0;
  std::int16_t p1 = 0;
  std::int16_t p2 = 0;
  std::int8_t p3 = 0;
  std::int8_t p4 = 0;
  std::uint16_t p5 = 0;
  std::uint16_t p6 = 0;
  std::int8_t p7 = 0;
  std::int8_t p8 = 0;
  std::int16_t p9 = 0;
  std::int8_t p10 = 0;
  std::int8_t p11 = 0;
};

// The trimming words scaled to float as BMP388 9.1 and BMP390 8.4 give.
struct Bmp3xxCoefficients {
  float t1 = 0.0f;
  float t2 = 0.0f;
  float t3 = 0.0f;
  float p1 = 0.0f;
  float p2 = 0.0f;
  float p3 = 0.0f;
  float p4 = 0.0f;
  float p5 = 0.0f;
  float p6 = 0.0f;
  float p7 = 0.0f;
  float p8 = 0.0f;
  float p9 = 0.0f;
  float p10 = 0.0f;
  float p11 = 0.0f;
};

// One burst from STATUS at 0x03 to DATA_5 at 0x09. The 24-bit words are
// little-endian (BMP390 4.3.5 and 4.3.6). The datasheets define no skipped
// or invalid value for them. Reading a data register clears its drdy bit.
struct Bmp3xxRaw {
  std::uint8_t status = 0;
  std::uint32_t pressure = 0;
  std::uint32_t temperature = 0;

  [[nodiscard]] constexpr bool cmd_ready() const noexcept {
    return (status & 0x10) != 0;
  }
  [[nodiscard]] constexpr bool pressure_ready() const noexcept {
    return (status & 0x20) != 0;
  }
  [[nodiscard]] constexpr bool temperature_ready() const noexcept {
    return (status & 0x40) != 0;
  }
};

// One decoded measurement. A value is empty when the formula gives no finite
// number or when it falls outside the range in bosch_common.h, which also
// sets `out_of_range`. Pressure needs the temperature of the same burst, so
// a temperature out of range empties both. Drop a value whose channel was
// disabled in PWR_CTRL, this decode cannot tell.
struct Bmp3xxValues {
  Bmp3xxRaw raw{};
  std::optional<float> temperature_c;
  std::optional<float> pressure_hpa;
  bool out_of_range = false;
};

class Bmp3xx {
public:
  static constexpr std::array<std::uint8_t, 2> kAddresses{0x76, 0x77};
  static constexpr std::uint8_t kRegChipId = 0x00;
  static constexpr std::uint8_t kRegRevId = 0x01; // BMP390 only
  static constexpr std::uint8_t kRegErr = 0x02;   // clear on read
  static constexpr std::uint8_t kRegStatus = 0x03;
  static constexpr std::uint8_t kRegPwrCtrl = 0x1B;
  static constexpr std::uint8_t kRegOsr = 0x1C;
  static constexpr std::uint8_t kRegOdr = 0x1D;
  static constexpr std::uint8_t kRegConfig = 0x1F;
  static constexpr std::uint8_t kRegCalibration = 0x31; // to 0x45
  static constexpr std::size_t kCalibrationSize = 21;
  static constexpr std::uint8_t kRegCmd = 0x7E;
  static constexpr std::uint8_t kCmdSoftReset = 0xB6;
  static constexpr std::uint8_t kChipIdBmp388 = 0x50;
  static constexpr std::uint8_t kChipIdBmp390 = 0x60;
  static constexpr std::uint32_t kOdrBasePeriodUs = 5000;
  // Time to first communication after power-up (BMP388 and BMP390 1, table
  // 2). The datasheets give no time for the soft reset. Completion sets
  // por_detected in EVENT (BMP390 3.2), so wait at least this long and then
  // poll cmd_ready().
  static constexpr std::uint32_t kStartupMs = 2;
  // What decode() reports, the operating range of -40 to 85 °C and 300 to
  // 1250 hPa (key features and operating conditions of both datasheets)
  // widened by the margin in bosch_common.h.
  static constexpr float kMinTemperatureC =
      static_cast<float>(kBoschMinTemperatureCentiC) / 100.0f;
  static constexpr float kMaxTemperatureC =
      static_cast<float>(kBoschMaxTemperatureCentiC) / 100.0f;
  static constexpr float kMinPressurePa =
      static_cast<float>(kBoschMinPressurePa);
  static constexpr float kMaxPressurePa =
      static_cast<float>(kBoschMaxPressurePa1250);

  constexpr Bmp3xx(const BoschIo &io, const Bmp3xxIdentity &identity) noexcept
      : io_(io), identity_(identity) {}

  [[nodiscard]] constexpr const Bmp3xxIdentity &identity() const noexcept {
    return identity_;
  }

  // A read of CHIP_ID at 0x00, then of REV_ID at 0x01 on a BMP390 only.
  // Each read first writes its register number. A BMP3xx takes no setting
  // from that, but every other device at the address receives the byte. A
  // TI TCA9548A I2C switch at 0x76 or 0x77 stores it as its channel mask, so
  // it is left with every channel off and the board's selection is lost. It
  // reads back 0x00, which names no part, so the REV_ID read never runs
  // there. **Never call this at an address that may hold an I2C switch,
  // unless the board selects its channel again afterwards.**
  // bosch_identify.h has the details and tells this family apart from the
  // BMx280 and the BME68x. Call this one only when the board is known to
  // carry a BMP388 or a BMP390. A BME280 has 0x60 at 0xD0 and its datasheet
  // gives no value for 0x00.
  [[nodiscard]] static std::expected<Bmp3xxIdentity, Bmp3xxError>
  identify(const BoschIo &io, std::uint8_t address) noexcept {
    if (address != kAddresses[0] && address != kAddresses[1])
      return std::unexpected(Bmp3xxError::InvalidAddress);
    if (io.read == nullptr)
      return std::unexpected(Bmp3xxError::IoUnset);
    std::array<std::uint8_t, 1> id{};
    if (!io.read(io.context, address, kRegChipId, id))
      return std::unexpected(Bmp3xxError::ReadFailed);
    const auto variant = variant_from_chip_id(id[0]);
    if (!variant)
      return std::unexpected(Bmp3xxError::UnknownChipId);
    return Bmp3xxIdentity{.variant = *variant,
                          .address = address,
                          .chip_id = id[0],
                          .rev_id = read_rev_id(io, address, *variant)};
  }

  // REV_ID of a BMP390, one read of 0x01. Empty on a BMP388, where 0x01 is
  // reserved, and when the read fails.
  [[nodiscard]] static std::optional<std::uint8_t>
  read_rev_id(const BoschIo &io, std::uint8_t address,
              Bmp3xxVariant variant) noexcept {
    if (io.read == nullptr || !bmp3xx_capabilities(variant).rev_id)
      return std::nullopt;
    std::array<std::uint8_t, 1> rev{};
    if (!io.read(io.context, address, kRegRevId, rev))
      return std::nullopt;
    return rev[0];
  }

  [[nodiscard]] static constexpr std::optional<Bmp3xxVariant>
  variant_from_chip_id(std::uint8_t chip_id) noexcept {
    for (const auto &capability : kBmp3xxCapabilities)
      if (capability.chip_id == chip_id)
        return capability.variant;
    return std::nullopt;
  }

  // Reads 0x31 to 0x45 in one burst. The words never change.
  [[nodiscard]] std::expected<Bmp3xxCalibration, Bmp3xxError>
  read_calibration() const noexcept {
    std::array<std::uint8_t, kCalibrationSize> block{};
    if (const auto error = read_block(kRegCalibration, block))
      return std::unexpected(*error);
    return parse_calibration(block);
  }

  // One burst from 0x03 to 0x09. BMP390 3.10 recommends one burst from
  // press_xlsb (0x04) to temp_msb (0x09). This one starts a byte earlier
  // to take STATUS along.
  [[nodiscard]] std::expected<Bmp3xxRaw, Bmp3xxError> read_raw() const noexcept {
    std::array<std::uint8_t, 7> data{};
    if (const auto error = read_block(kRegStatus, data))
      return std::unexpected(*error);
    return parse_raw(data);
  }

  [[nodiscard]] std::expected<Bmp3xxValues, Bmp3xxError>
  read(const Bmp3xxCoefficients &coefficients) const noexcept {
    const auto raw = read_raw();
    if (!raw)
      return std::unexpected(raw.error());
    return decode(coefficients, *raw);
  }

  // ERR_REG. Bit 0 fatal_err, bit 1 cmd_err and bit 2 conf_err. The last two
  // clear on read (BMP390 4.3.3).
  [[nodiscard]] std::expected<std::uint8_t, Bmp3xxError>
  read_error_register() const noexcept {
    std::array<std::uint8_t, 1> err{};
    if (const auto error = read_block(kRegErr, err))
      return std::unexpected(*error);
    return err[0];
  }

  // Puts the part to sleep, writes OSR, ODR and CONFIG, then PWR_CTRL with
  // the mode. The BMP3xx datasheets give no order. This one follows the
  // BMP280 and BME280 (BME280 5.4.6), where writes to config in normal mode
  // may be ignored and writes in sleep mode are not. Normal mode is refused
  // unless the sampling period is longer than one typical conversion, see
  // period_holds_conversion(). The part may flag such a setting as conf_err
  // (BMP390 4.3.3), which the datasheet does not spell out.
  [[nodiscard]] std::expected<void, Bmp3xxError>
  configure(const Bmp3xxConfig &config, Bmp3xxMode mode) const noexcept {
    if (mode == Bmp3xxMode::Normal &&
        !period_holds_conversion(
            sampling_period_us(config.odr),
            measurement_time_us(identity_.variant, config)))
      return std::unexpected(Bmp3xxError::OdrTooFast);
    const auto target = encode(config, mode);
    const std::array<std::pair<std::uint8_t, std::uint8_t>, 5> writes{{
        {kRegPwrCtrl, 0x00},
        {kRegOsr, target.osr},
        {kRegOdr, target.odr},
        {kRegConfig, target.config},
        {kRegPwrCtrl, target.pwr_ctrl},
    }};
    for (const auto &[reg, value] : writes)
      if (const auto error = write_byte(reg, value))
        return std::unexpected(*error);
    return {};
  }

  // Writes softreset 0xB6 to CMD at 0x7E (BMP390 4.3.23 table 48).
  [[nodiscard]] std::expected<void, Bmp3xxError> soft_reset() const noexcept {
    if (const auto error = write_byte(kRegCmd, kCmdSoftReset))
      return std::unexpected(*error);
    return {};
  }

  [[nodiscard]] static constexpr Bmp3xxRegisters
  encode(const Bmp3xxConfig &config, Bmp3xxMode mode) noexcept {
    const auto code = [](auto value, unsigned mask) {
      return static_cast<std::uint8_t>(std::to_underlying(value) & mask);
    };
    return {
        .pwr_ctrl = static_cast<std::uint8_t>(
            (code(mode, 0x03) << 4) | (config.temperature_enabled ? 0x02 : 0) |
            (config.pressure_enabled ? 0x01 : 0)),
        .osr = static_cast<std::uint8_t>((code(config.temperature, 0x07) << 3) |
                                         code(config.pressure, 0x07)),
        .odr = code(config.odr, 0x1F),
        .config = static_cast<std::uint8_t>(code(config.filter, 0x07) << 1),
    };
  }

  // Typical conversion time Tconv in microseconds, see the top of this file.
  [[nodiscard]] static constexpr std::uint32_t
  measurement_time_us(Bmp3xxVariant variant,
                      const Bmp3xxConfig &config) noexcept {
    const auto &c = bmp3xx_capabilities(variant);
    std::uint32_t time = c.tconv_base_us;
    if (config.pressure_enabled)
      time += c.tconv_pressure_us +
              (c.tconv_per_sample_us
               << (std::to_underlying(config.pressure) & 0x07));
    if (config.temperature_enabled)
      time += c.tconv_temperature_us +
              (c.tconv_per_sample_us
               << (std::to_underlying(config.temperature) & 0x07));
    return time;
  }

  // Normal mode sampling period, 5 ms times 2^odr_sel (BMP390 3.3.3 and
  // table 45).
  [[nodiscard]] static constexpr std::uint32_t
  sampling_period_us(Bmp3xxOdr odr) noexcept {
    const auto code = std::to_underlying(odr);
    return kOdrBasePeriodUs << (code > 17 ? 17 : code);
  }

  // A normal mode period holds a conversion only when it is strictly longer.
  // BMP390 3.9.2 gives the highest rate as the inverse of the conversion
  // time, and the Bosch Sensor API refuses a period equal to the conversion
  // time too, accepting only "meas_t < odr_duration" (bmp3.c lines 2130 to
  // 2146 at commit db4cf8e). With the current constants no period equals a
  // conversion time, so this is the boundary the tests pin.
  [[nodiscard]] static constexpr bool
  period_holds_conversion(std::uint32_t period_us,
                          std::uint32_t conversion_us) noexcept {
    return conversion_us < period_us;
  }

  // The fastest odr_sel whose period holds one typical conversion, the
  // ceil(log2(200 Hz / f_max)) of BMP390 3.9.2, with the strict boundary of
  // period_holds_conversion().
  [[nodiscard]] static constexpr Bmp3xxOdr
  fastest_odr(Bmp3xxVariant variant, const Bmp3xxConfig &config) noexcept {
    const auto time = measurement_time_us(variant, config);
    std::uint8_t code = 0;
    while (code < 17 &&
           !period_holds_conversion(kOdrBasePeriodUs << code, time))
      ++code;
    return static_cast<Bmp3xxOdr>(code);
  }

  // `block` is 0x31 to 0x45. Index = address - 0x31. InvalidCalibration when
  // NVM_PAR_T1 or NVM_PAR_T2 reads 0x0000 or 0xFFFF, which also covers a
  // blank block.
  [[nodiscard]] static constexpr std::expected<Bmp3xxCalibration, Bmp3xxError>
  parse_calibration(std::span<const std::uint8_t, kCalibrationSize> block)
      noexcept {
    using bosch_detail::s16_le;
    using bosch_detail::s8;
    using bosch_detail::u16_le;
    const Bmp3xxCalibration c{
        .t1 = u16_le(block[0], block[1]),
        .t2 = u16_le(block[2], block[3]),
        .t3 = s8(block[4]),
        .p1 = s16_le(block[5], block[6]),
        .p2 = s16_le(block[7], block[8]),
        .p3 = s8(block[9]),
        .p4 = s8(block[10]),
        .p5 = u16_le(block[11], block[12]),
        .p6 = u16_le(block[13], block[14]),
        .p7 = s8(block[15]),
        .p8 = s8(block[16]),
        .p9 = s16_le(block[17], block[18]),
        .p10 = s8(block[19]),
        .p11 = s8(block[20]),
    };
    if (bosch_detail::stuck_word(c.t1) || bosch_detail::stuck_word(c.t2))
      return std::unexpected(Bmp3xxError::InvalidCalibration);
    return c;
  }

  // BMP388 9.1 and BMP390 8.4. PAR_T1 = NVM_PAR_T1 / 2^-8, PAR_T2 /
  // 2^30, PAR_T3 / 2^48, PAR_P1 = (NVM_PAR_P1 - 2^14) / 2^20, PAR_P2 =
  // (NVM_PAR_P2 - 2^14) / 2^29, PAR_P3 / 2^32, PAR_P4 / 2^37, PAR_P5 / 2^-3,
  // PAR_P6 / 2^6, PAR_P7 / 2^8, PAR_P8 / 2^15, PAR_P9 / 2^48, PAR_P10 / 2^48
  // and PAR_P11 / 2^65. Every divisor is a power of two, so the scaling is
  // exact in float.
  [[nodiscard]] static constexpr Bmp3xxCoefficients
  coefficients(const Bmp3xxCalibration &c) noexcept {
    const auto scale = [](float value, int exponent) {
      float factor = 1.0f;
      for (int i = 0; i < (exponent < 0 ? -exponent : exponent); ++i)
        factor *= 2.0f;
      return exponent < 0 ? value * factor : value / factor;
    };
    return {
        .t1 = scale(c.t1, -8),
        .t2 = scale(c.t2, 30),
        .t3 = scale(c.t3, 48),
        .p1 = scale(static_cast<float>(c.p1 - 16384), 20),
        .p2 = scale(static_cast<float>(c.p2 - 16384), 29),
        .p3 = scale(c.p3, 32),
        .p4 = scale(c.p4, 37),
        .p5 = scale(c.p5, -3),
        .p6 = scale(c.p6, 6),
        .p7 = scale(c.p7, 8),
        .p8 = scale(c.p8, 15),
        .p9 = scale(c.p9, 48),
        .p10 = scale(c.p10, 48),
        .p11 = scale(c.p11, 65),
    };
  }

  // `data` is the burst from 0x03, STATUS then DATA_0 to DATA_5.
  [[nodiscard]] static constexpr Bmp3xxRaw
  parse_raw(std::span<const std::uint8_t, 7> data) noexcept {
    const auto word24 = [&](std::size_t at) {
      return static_cast<std::uint32_t>(data[at]) |
             (static_cast<std::uint32_t>(data[at + 1]) << 8) |
             (static_cast<std::uint32_t>(data[at + 2]) << 16);
    };
    return {.status = data[0], .pressure = word24(1), .temperature = word24(4)};
  }

  // BMP388 9.2 and BMP390 8.5. Returns t_lin, the temperature in °C, which
  // the pressure formula needs too.
  [[nodiscard]] static constexpr float
  compensate_temperature(const Bmp3xxCoefficients &c,
                         std::uint32_t uncomp_temp) noexcept {
    const float partial_data1 = static_cast<float>(uncomp_temp) - c.t1;
    const float partial_data2 = partial_data1 * c.t2;
    return partial_data2 + (partial_data1 * partial_data1) * c.t3;
  }

  // BMP388 9.3 and BMP390 8.6, in Pa. `t_lin` is the result of
  // compensate_temperature().
  [[nodiscard]] static constexpr float
  compensate_pressure(const Bmp3xxCoefficients &c, float t_lin,
                      std::uint32_t uncomp_press) noexcept {
    const float up = static_cast<float>(uncomp_press);
    float partial_data1 = c.p6 * t_lin;
    float partial_data2 = c.p7 * (t_lin * t_lin);
    float partial_data3 = c.p8 * (t_lin * t_lin * t_lin);
    const float partial_out1 =
        c.p5 + partial_data1 + partial_data2 + partial_data3;
    partial_data1 = c.p2 * t_lin;
    partial_data2 = c.p3 * (t_lin * t_lin);
    partial_data3 = c.p4 * (t_lin * t_lin * t_lin);
    const float partial_out2 =
        up * (c.p1 + partial_data1 + partial_data2 + partial_data3);
    partial_data1 = up * up;
    partial_data2 = c.p9 + c.p10 * t_lin;
    partial_data3 = partial_data1 * partial_data2;
    const float partial_data4 = partial_data3 + (up * up * up) * c.p11;
    return partial_out1 + partial_out2 + partial_data4;
  }

  [[nodiscard]] static constexpr Bmp3xxValues
  decode(const Bmp3xxCoefficients &coefficients, const Bmp3xxRaw &raw) noexcept {
    Bmp3xxValues values;
    values.raw = raw;
    const float t_lin = compensate_temperature(coefficients, raw.temperature);
    if (!finite(t_lin))
      return values;
    if (t_lin < kMinTemperatureC || t_lin > kMaxTemperatureC) {
      values.out_of_range = true;
      return values;
    }
    values.temperature_c = t_lin;
    const float pressure =
        compensate_pressure(coefficients, t_lin, raw.pressure);
    if (!finite(pressure))
      return values;
    if (pressure < kMinPressurePa || pressure > kMaxPressurePa)
      values.out_of_range = true;
    else
      values.pressure_hpa = pressure / 100.0f;
    return values;
  }

private:
  // std::isfinite is not constexpr in C++23 on every standard library.
  [[nodiscard]] static constexpr bool finite(float value) noexcept {
    return value == value && value <= std::numeric_limits<float>::max() &&
           value >= -std::numeric_limits<float>::max();
  }

  [[nodiscard]] std::optional<Bmp3xxError>
  read_block(std::uint8_t reg, std::span<std::uint8_t> data) const noexcept {
    if (io_.read == nullptr)
      return Bmp3xxError::IoUnset;
    if (!io_.read(io_.context, identity_.address, reg, data))
      return Bmp3xxError::ReadFailed;
    return std::nullopt;
  }

  [[nodiscard]] std::optional<Bmp3xxError>
  write_byte(std::uint8_t reg, std::uint8_t value) const noexcept {
    if (io_.write == nullptr)
      return Bmp3xxError::WriteUnset;
    const std::array<std::uint8_t, 1> data{value};
    if (!io_.write(io_.context, identity_.address, reg, data))
      return Bmp3xxError::WriteFailed;
    return std::nullopt;
  }

  BoschIo io_;
  Bmp3xxIdentity identity_;
};

// identify() uses the capability table, so the named chip ids must match it.
static_assert(kBmp3xxCapabilities[0].chip_id == Bmp3xx::kChipIdBmp388 &&
              kBmp3xxCapabilities[1].chip_id == Bmp3xx::kChipIdBmp390);

} // namespace embedded_sensor_codecs
