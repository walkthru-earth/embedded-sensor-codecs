#pragma once

// Sensirion SHT2x (SHT20, SHT21, SHT25) and the parts that took over its
// command set, TE (MEAS) HTU21D and Silicon Labs Si7013, Si7020 and Si7021,
// over I2C at 0x40, and 0x41 for a Si7013 with AD0 high. Header only and bus
// agnostic. Written from
//   SHT20, SHT21 and SHT25 datasheets version 5 (October 2022), sections 5
//   and 6, tables 6 to 8,
//   Sensirion application notes "SHT2x CRC Calculation" and "SHT2x
//   Electronic Identification Code" version 1.1 (October 2009),
//   HTU21D(F) datasheet HPC199_6 (October 2014), which adds the
//   "Diagnostic Status" paragraph, and HPC199_3 (October 2013),
//   Si7021-A20 datasheet revision 1.2, sections 5 and 6, tables 2 and 11
//   to 13,
//   Si7013-A20 datasheet revision 1.1 (June 2015, 45 pages), table 2,
//   section 5 with tables 13 and 14, section 5.6 with table 20 and user
//   register 3 (6.1). Revision 1.3 pages 1 to 25 agree where both were read.
// No vendor driver code is copied.
//
// Framing. A command is one byte, or two for the electronic id and the
// firmware revision. A measurement reply is two data bytes, MSB first, and a
// CRC-8 (polynomial 0x31, init 0x00) over them. The two low bits of the LSB
// are status bits. Bit 1 is 1 for humidity and 0 for temperature, and both
// are cleared before the conversion (SHT21 datasheet 6, Si7021-A20 5.1.2).
// This driver uses the no hold master commands only. The sensor NACKs the
// read header until the result is ready (SHT21 datasheet 5.4, Si7021-A20
// 5.1).
//
// Diagnostic words. The HTU21D marks two words that are not measurements
// (HPC199_6 "Diagnostic Status"). All bits 0, status 00, is an open
// circuit. All bits 1, status 11, is a short circuit. Both are read as
// diagnostics for the HTU21D and for Sht2xCompatible, which may be a
// HTU21D. Their values stay empty and the raw word is kept. The SHT2x and
// Si70xx documents define no such words, so for those parts the words
// decode as values.
//
// Heater. None of the SHT2x, HTU21D or Si70xx datasheets read gives a duty
// cycle or on-time limit for the heater, so this header sets none. The
// heater commands write the user register and, on a Si70xx, the heater
// control register. identify() never sends them.
//
// Who can be told apart. Only the Si70xx parts name themselves, in byte
// SNB_3 of the electronic id (Si7021-A20 5.3). SHT20, SHT21, SHT25 and the
// HTU21D share the address, the commands and the formulas, and none of the
// documents read gives a way to tell them apart, so identify() reports
// Sht2xVariant::Sht2xCompatible for all four. Any SNB_3 other than the
// three Si70xx values falls back to Sht2xCompatible too. That covers a
// Si7006, which reports 0x06, and engineering samples, which report 0x00
// or 0xFF (Si7021-A20 5.3). The fallback is safe because Sht2xCompatible
// uses the longest waits and no Si70xx-only command. climate_identify.h holds
// identify_0x40(), which also checks for a TI HDC1080.

#include "embedded_sensor_codecs/climate_common.h"
#include "embedded_sensor_codecs/version.h"

#include <array>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string_view>

namespace embedded_sensor_codecs {

// Released values never change. 0 is never used, the firmware keeps it for
// unknown.
enum class Sht2xVariant : std::uint8_t {
  // SHT20, SHT21, SHT25 or HTU21D, member unknown. identify() returns it for
  // every part that answers the electronic id without a Si70xx id byte.
  Sht2xCompatible = 1,
  Sht20 = 2,
  Sht21 = 3,
  Sht25 = 4,
  Htu21d = 5,
  Si7013 = 6,
  Si7020 = 7,
  Si7021 = 8,
};

[[nodiscard]] constexpr std::string_view
sht2x_variant_name(Sht2xVariant variant) noexcept {
  switch (variant) {
  case Sht2xVariant::Sht2xCompatible:
    return "SHT2x-compatible";
  case Sht2xVariant::Sht20:
    return "SHT20";
  case Sht2xVariant::Sht21:
    return "SHT21";
  case Sht2xVariant::Sht25:
    return "SHT25";
  case Sht2xVariant::Htu21d:
    return "HTU21D";
  case Sht2xVariant::Si7013:
    return "Si7013";
  case Sht2xVariant::Si7020:
    return "Si7020";
  case Sht2xVariant::Si7021:
    return "Si7021";
  }
  return "unknown";
}

enum class [[nodiscard]] Sht2xError : std::uint8_t {
  IoUnset = 1,   // a callback is missing, no bus traffic at all
  WriteNack = 2, // the command write failed, sensor absent
  ReadNack = 3,  // the read failed, sensor busy or absent
  Crc = 4,       // a reply failed its CRC-8
  // The status bit names the other quantity, so the reply belongs to an
  // older command
  WrongQuantity = 5,
  NotSupported = 6, // the variant has no such command (Si70xx only)
  BadArgument = 7,  // a heater level above 15
  // identify() got an electronic id that passed no CRC reading, so the part
  // at 0x40 is not one of these. At 0x41, a part that is not a Si7013.
  Unrecognized = 8,
  // Not 0x40 or 0x41, or 0x41 for a variant other than Si7013, no bus
  // traffic
  BadAddress = 9,
  // identify() read 0x00 in all 14 electronic id bytes, data and CRC alike.
  // With CRC init 0x00 such a reply passes every CRC, so it is refused
  // before the CRC checks, see identify()
  ZeroId = 10,
};

[[nodiscard]] constexpr const char *
sht2x_error_name(Sht2xError error) noexcept {
  switch (error) {
  case Sht2xError::IoUnset:
    return "io-unset";
  case Sht2xError::WriteNack:
    return "write-nack";
  case Sht2xError::ReadNack:
    return "read-nack";
  case Sht2xError::Crc:
    return "crc";
  case Sht2xError::WrongQuantity:
    return "wrong-quantity";
  case Sht2xError::NotSupported:
    return "not-supported";
  case Sht2xError::BadArgument:
    return "bad-argument";
  case Sht2xError::Unrecognized:
    return "unrecognized";
  case Sht2xError::BadAddress:
    return "bad-address";
  case Sht2xError::ZeroId:
    return "zero-id";
  }
  return "unknown";
}

// The four resolution settings of the user register, bits 7 and 0 (SHT21
// table 8, Si7021-A20 register 1). The enum value plus one is not the bit
// pattern, use sht2x_resolution_bits().
enum class Sht2xResolution : std::uint8_t {
  Rh12T14 = 1, // bits 00, the reset value
  Rh8T12 = 2,  // bits 01
  Rh10T13 = 3, // bits 10
  Rh11T11 = 4, // bits 11
};

// Per-variant facts. Times are the datasheet maximum rounded up to whole
// milliseconds and are indexed by Sht2xResolution minus one.
struct Sht2xVariantInfo {
  Sht2xVariant variant = Sht2xVariant::Sht2xCompatible;
  std::uint16_t power_up_ms = 0;
  std::uint16_t soft_reset_ms = 0;
  std::array<std::uint16_t, 4> humidity_ms{};
  std::array<std::uint16_t, 4> temperature_ms{};
  // Heater control register, firmware revision and 0xE0 (Si70xx only).
  bool silabs_commands = false;
  // True when the times come from this part's own datasheet. False when the
  // part has no datasheet in the sources and the longest time known for the
  // family stands in.
  bool times_from_datasheet = false;
};

// Rows in Sht2xVariant order.
//   SHT20, SHT21 and SHT25 datasheets version 5 table 7 (identical), power
//   up 15 ms (section 5.1) and soft reset 15 ms (section 5.5).
//   HTU21D datasheet HPC199_3, measurement times table and section "soft
//   reset", power up 15 ms.
//   Si7021-A20 table 2. A humidity measurement also converts temperature
//   (note 1), so the humidity time is tCONV(RH) + tCONV(T) at the paired
//   resolution. Power up is the full temperature range maximum.
//   Si7013-A20 table 2 gives the same conversion, power up (25 ms at 25 C,
//   80 ms full range) and reset (15 ms) times as the Si7021, so its row is
//   the Si7021 row.
//   Si7020 has no datasheet in the sources. Its row takes the longest value
//   known for the family, the SHT2x times and the Si7021 power up, and says
//   so in times_from_datasheet.
// Sht2xCompatible may be any of SHT20, SHT21, SHT25 or HTU21D, so it takes
// the SHT2x times, which are the longer.
static constexpr std::array<Sht2xVariantInfo, 8> kSht2xVariants{{
    {.variant = Sht2xVariant::Sht2xCompatible,
     .power_up_ms = 15,
     .soft_reset_ms = 15,
     .humidity_ms = {29, 4, 9, 15},
     .temperature_ms = {85, 22, 43, 11},
     .silabs_commands = false,
     .times_from_datasheet = true},
    {.variant = Sht2xVariant::Sht20,
     .power_up_ms = 15,
     .soft_reset_ms = 15,
     .humidity_ms = {29, 4, 9, 15},
     .temperature_ms = {85, 22, 43, 11},
     .silabs_commands = false,
     .times_from_datasheet = true},
    {.variant = Sht2xVariant::Sht21,
     .power_up_ms = 15,
     .soft_reset_ms = 15,
     .humidity_ms = {29, 4, 9, 15},
     .temperature_ms = {85, 22, 43, 11},
     .silabs_commands = false,
     .times_from_datasheet = true},
    {.variant = Sht2xVariant::Sht25,
     .power_up_ms = 15,
     .soft_reset_ms = 15,
     .humidity_ms = {29, 4, 9, 15},
     .temperature_ms = {85, 22, 43, 11},
     .silabs_commands = false,
     .times_from_datasheet = true},
    {.variant = Sht2xVariant::Htu21d,
     .power_up_ms = 15,
     .soft_reset_ms = 15,
     .humidity_ms = {16, 3, 5, 8},
     .temperature_ms = {50, 13, 25, 7},
     .silabs_commands = false,
     .times_from_datasheet = true},
    {.variant = Sht2xVariant::Si7013,
     .power_up_ms = 80,
     .soft_reset_ms = 15,
     .humidity_ms = {23, 7, 11, 10},
     .temperature_ms = {11, 4, 7, 3},
     .silabs_commands = true,
     .times_from_datasheet = true},
    {.variant = Sht2xVariant::Si7020,
     .power_up_ms = 80,
     .soft_reset_ms = 15,
     .humidity_ms = {29, 4, 9, 15},
     .temperature_ms = {85, 22, 43, 11},
     .silabs_commands = true,
     .times_from_datasheet = false},
    // 12+10.8, 3.1+3.8, 4.5+6.2, 7+2.4 and 10.8, 3.8, 6.2, 2.4 ms, the same
    // in Si7021-A20 and Si7013-A20 table 2
    {.variant = Sht2xVariant::Si7021,
     .power_up_ms = 80,
     .soft_reset_ms = 15,
     .humidity_ms = {23, 7, 11, 10},
     .temperature_ms = {11, 4, 7, 3},
     .silabs_commands = true,
     .times_from_datasheet = true},
}};

[[nodiscard]] constexpr const Sht2xVariantInfo &
sht2x_variant_info(Sht2xVariant variant) noexcept {
  const std::size_t index = static_cast<std::size_t>(variant) - 1;
  return index < kSht2xVariants.size() ? kSht2xVariants[index]
                                       : kSht2xVariants[0];
}

// Every member measures temperature and humidity.
[[nodiscard]] constexpr ClimateCapabilities
sht2x_capabilities(Sht2xVariant) noexcept {
  return {.temperature_c = true, .relative_humidity_percent = true};
}

// User register bits 7 and 0 for a resolution.
[[nodiscard]] constexpr std::uint8_t
sht2x_resolution_bits(Sht2xResolution resolution) noexcept {
  switch (resolution) {
  case Sht2xResolution::Rh12T14:
    return 0x00;
  case Sht2xResolution::Rh8T12:
    return 0x01;
  case Sht2xResolution::Rh10T13:
    return 0x80;
  case Sht2xResolution::Rh11T11:
    return 0x81;
  }
  return 0x00;
}

// User register, SHT21 datasheet table 8 and Si7021-A20 register 1. Every
// write must keep the reserved bits as read, so the encoders change only
// their own bits of a value read first.
struct Sht2xUserRegister {
  std::uint8_t raw = 0;

  static constexpr std::uint8_t kResolutionMask = 0x81;
  static constexpr std::uint8_t kLowSupply = 0x40; // SHT2x below 2.25 V
  static constexpr std::uint8_t kHeaterOn = 0x04;

  [[nodiscard]] constexpr Sht2xResolution resolution() const noexcept {
    switch (raw & kResolutionMask) {
    case 0x01:
      return Sht2xResolution::Rh8T12;
    case 0x80:
      return Sht2xResolution::Rh10T13;
    case 0x81:
      return Sht2xResolution::Rh11T11;
    default:
      return Sht2xResolution::Rh12T14;
    }
  }
  [[nodiscard]] constexpr bool low_supply() const noexcept {
    return (raw & kLowSupply) != 0;
  }
  [[nodiscard]] constexpr bool heater_on() const noexcept {
    return (raw & kHeaterOn) != 0;
  }
  [[nodiscard]] constexpr Sht2xUserRegister
  with_resolution(Sht2xResolution resolution) const noexcept {
    return {.raw = static_cast<std::uint8_t>(
                (raw & ~kResolutionMask) | sht2x_resolution_bits(resolution))};
  }
  // Heater encoder. SHT21 about 5.5 mW for 0.5 to 1.5 C (table 8 note).
  // Si70xx current set by the heater control register. No datasheet read
  // gives a duty cycle or on-time limit, see the header comment.
  [[nodiscard]] constexpr Sht2xUserRegister
  with_heater(bool on) const noexcept {
    return {.raw = static_cast<std::uint8_t>(on ? (raw | kHeaterOn)
                                                : (raw & ~kHeaterOn))};
  }
};

enum class Sht2xQuantity : std::uint8_t { Temperature = 1, Humidity = 2 };

// The 64-bit serial number. SHT2x order SNA_1 SNA_0 SNB_3 to SNB_0 SNC_1
// SNC_0 (application note figure 2). Si70xx order SNA_3 to SNA_0, SNB_3 to
// SNB_0 (Si7021-A20 5.3).
struct Sht2xIdentity {
  Sht2xVariant variant = Sht2xVariant::Sht2xCompatible;
  std::uint64_t serial = 0;
  // Si70xx firmware revision, 0xFF for 1.0 and 0x20 for 2.0 (Si7021-A20
  // 5.4). Empty for the others.
  std::optional<std::uint8_t> firmware_revision;
};

// One temperature and one humidity measurement. Raw words keep the two
// status bits. A diagnostic word (see the header comment) leaves its value
// empty. relative_humidity_percent is the formula value and may lie a
// little outside 0 to 100, see crop_relative_humidity_percent().
struct Sht2xValues {
  std::array<std::uint16_t, 2> raw{}; // temperature word, humidity word
  std::optional<float> temperature_c;
  std::optional<float> relative_humidity_percent;
};

class Sht2x {
public:
  // 0x40 for every part (SHT21 datasheet 5.3, HTU21D, Si7021-A20 table
  // 11). A Si7013 uses 0x41 when its AD0/VOUT pin is high at power up
  // (Si7013-A20 section 5, table 13). No other part here uses 0x41.
  static constexpr std::array<std::uint8_t, 2> kAddresses{0x40, 0x41};
  static constexpr std::uint8_t kAddress = 0x40;
  static constexpr std::uint8_t kAddressSi7013Ad0High = 0x41;

  [[nodiscard]] static constexpr bool
  valid_address(std::uint8_t address) noexcept {
    return address == kAddress || address == kAddressSi7013Ad0High;
  }
  // 0x41 is valid only for a Si7013.
  [[nodiscard]] static constexpr bool
  valid_address(std::uint8_t address, Sht2xVariant variant) noexcept {
    return address == kAddress || (address == kAddressSi7013Ad0High &&
                                   variant == Sht2xVariant::Si7013);
  }

  // SHT21 datasheet table 6 and Si7021-A20 table 11.
  static constexpr std::uint8_t kMeasureTemperatureHold = 0xE3;
  static constexpr std::uint8_t kMeasureHumidityHold = 0xE5;
  static constexpr std::uint8_t kMeasureTemperature = 0xF3; // no hold
  static constexpr std::uint8_t kMeasureHumidity = 0xF5;    // no hold
  static constexpr std::uint8_t kWriteUserRegister = 0xE6;
  static constexpr std::uint8_t kReadUserRegister = 0xE7;
  static constexpr std::uint8_t kSoftReset = 0xFE;
  // Si7021-A20 table 11 only.
  static constexpr std::uint8_t kReadTemperatureFromHumidity = 0xE0;
  static constexpr std::uint8_t kWriteHeaterControl = 0x51;
  static constexpr std::uint8_t kReadHeaterControl = 0x11;
  static constexpr std::array<std::uint8_t, 2> kReadFirmwareRevision{0x84,
                                                                     0xB8};
  // Electronic id, SHT2x application note figure 1 and Si7021-A20 5.3.
  static constexpr std::array<std::uint8_t, 2> kReadIdFirst{0xFA, 0x0F};
  static constexpr std::array<std::uint8_t, 2> kReadIdSecond{0xFC, 0xC9};
  // SNB_3 values, Si7021-A20 5.3.
  static constexpr std::uint8_t kIdSi7013 = 0x0D;
  static constexpr std::uint8_t kIdSi7020 = 0x14;
  static constexpr std::uint8_t kIdSi7021 = 0x15;
  // Firmware revision values, Si7021-A20 5.4.
  static constexpr std::uint8_t kFirmware1p0 = 0xFF;
  static constexpr std::uint8_t kFirmware2p0 = 0x20;
  // Electronic id and firmware reads finish within 100 us (Si7021-A20 table
  // 2 note 4). The SHT2x note gives no time. 1 ms is a project choice.
  static constexpr std::uint16_t kIdWaitMs = 1;
  // Heater levels 0 to 15, 3.09 mA to 94.20 mA typical (Si7021-A20 table
  // 13, Si7013-A20 table 20, the same currents).
  static constexpr std::uint8_t kHeaterLevelMax = 15;

  // CRC-8 init 0x00 (SHT2x CRC application note, Si7021-A20 5.1).
  static constexpr std::uint8_t kCrcInit = 0x00;

  // Temperature, SHT21 datasheet 6.2 and Si7021-A20 5.1.2. The status bits
  // are cleared first. Word 0x0000 gives -46.85 C. On a part without
  // diagnostic words, a Si70xx or a known SHT2x member, that word decodes as
  // a value, because no document read calls it invalid and refusing it
  // could drop a real reading. A bus held low reads 0x00 0x00 0x00, whose
  // CRC passes, and then the humidity read of measure() names temperature
  // in its status bit and fails with WrongQuantity. A temperature read alone
  // through measure_word() cannot tell, so check the humidity read too.
  [[nodiscard]] static constexpr float
  temperature_c(std::uint16_t word) noexcept {
    const auto ticks = static_cast<float>(word & 0xFFFCu);
    return -46.85f + 175.72f * ticks / 65536.0f;
  }
  // Relative humidity, SHT21 datasheet 6.1 and Si7021-A20 5.1.1.
  [[nodiscard]] static constexpr float
  relative_humidity_percent(std::uint16_t word) noexcept {
    const auto ticks = static_cast<float>(word & 0xFFFCu);
    return -6.0f + 125.0f * ticks / 65536.0f;
  }

  // HTU21D diagnostic words, HPC199_6 "Diagnostic Status".
  static constexpr std::uint16_t kDiagnosticOpenCircuit = 0x0000;
  static constexpr std::uint16_t kDiagnosticShortCircuit = 0xFFFF;

  // True for the variants whose datasheet defines the diagnostic words, the
  // HTU21D and Sht2xCompatible, which may be a HTU21D.
  [[nodiscard]] static constexpr bool
  has_diagnostic_words(Sht2xVariant variant) noexcept {
    return variant == Sht2xVariant::Htu21d ||
           variant == Sht2xVariant::Sht2xCompatible;
  }
  [[nodiscard]] static constexpr bool
  diagnostic_word(std::uint16_t word, Sht2xVariant variant) noexcept {
    return has_diagnostic_words(variant) &&
           (word == kDiagnosticOpenCircuit || word == kDiagnosticShortCircuit);
  }

  // A 3-byte measurement reply. Checks the CRC and that status bit 1 names
  // the quantity asked for. A diagnostic word of `variant` is returned
  // as it is, since its status bits name no quantity.
  [[nodiscard]] static constexpr std::expected<std::uint16_t, Sht2xError>
  decode_word(std::span<const std::uint8_t, 3> bytes, Sht2xQuantity quantity,
              Sht2xVariant variant = Sht2xVariant::Sht2xCompatible) noexcept {
    if (climate_crc8(bytes.first<2>(), kCrcInit) != bytes[2])
      return std::unexpected(Sht2xError::Crc);
    const auto word = static_cast<std::uint16_t>((bytes[0] << 8) | bytes[1]);
    if (diagnostic_word(word, variant))
      return word;
    const bool humidity = (word & 0x0002u) != 0;
    if (humidity != (quantity == Sht2xQuantity::Humidity))
      return std::unexpected(Sht2xError::WrongQuantity);
    return word;
  }

  // Values from two words that decode_word() accepted. A diagnostic word
  // leaves its value empty and keeps the raw word.
  [[nodiscard]] static constexpr Sht2xValues
  decode_values(std::uint16_t temperature_word, std::uint16_t humidity_word,
                Sht2xVariant variant) noexcept {
    Sht2xValues values{.raw = {temperature_word, humidity_word},
                       .temperature_c = std::nullopt,
                       .relative_humidity_percent = std::nullopt};
    if (!diagnostic_word(temperature_word, variant))
      values.temperature_c = temperature_c(temperature_word);
    if (!diagnostic_word(humidity_word, variant))
      values.relative_humidity_percent =
          relative_humidity_percent(humidity_word);
    return values;
  }

  // Second electronic id access, 6 bytes. The SHT2x note and the Si7021
  // datasheet place a CRC after bytes 0 and 1 and after bytes 3 and 4, but
  // neither says which bytes the second CRC covers. The CRC is accepted when
  // it matches bytes 3 and 4 alone, or the four data bytes so far, or all
  // five bytes before it. Bytes 0 and 1 are SNB_3 SNB_2 on a Si70xx and
  // SNC_1 SNC_0 on an SHT2x.
  [[nodiscard]] static constexpr bool
  id_second_valid(std::span<const std::uint8_t, 6> bytes) noexcept {
    if (climate_crc8(bytes.first<2>(), kCrcInit) != bytes[2])
      return false;
    const std::array<std::uint8_t, 4> data{bytes[0], bytes[1], bytes[3],
                                           bytes[4]};
    return climate_crc8(bytes.subspan<3, 2>(), kCrcInit) == bytes[5] ||
           climate_crc8(std::span<const std::uint8_t, 4>(data), kCrcInit) ==
               bytes[5] ||
           climate_crc8(bytes.first<5>(), kCrcInit) == bytes[5];
  }

  // First electronic id access, 8 bytes, a CRC after each data byte. As
  // above, the coverage is not stated, so each CRC is accepted when it
  // matches its own byte, or the data bytes so far, or all bytes before it.
  [[nodiscard]] static constexpr bool
  id_first_valid(std::span<const std::uint8_t, 8> bytes) noexcept {
    std::uint8_t data_so_far = kCrcInit;
    std::uint8_t all_so_far = kCrcInit;
    for (std::size_t i = 0; i < 4; ++i) {
      const std::uint8_t data = bytes[i * 2];
      const std::uint8_t crc = bytes[i * 2 + 1];
      data_so_far = climate_crc8_step(data_so_far, data);
      all_so_far = climate_crc8_step(all_so_far, data);
      const bool ok = climate_crc8_step(kCrcInit, data) == crc ||
                      data_so_far == crc || all_so_far == crc;
      if (!ok)
        return false;
      all_so_far = climate_crc8_step(all_so_far, crc);
    }
    return true;
  }

  // The variant named by SNB_3, the first byte of the second access, or
  // Sht2xCompatible for any other value.
  [[nodiscard]] static constexpr Sht2xVariant
  variant_from_id(std::uint8_t snb3) noexcept {
    switch (snb3) {
    case kIdSi7013:
      return Sht2xVariant::Si7013;
    case kIdSi7020:
      return Sht2xVariant::Si7020;
    case kIdSi7021:
      return Sht2xVariant::Si7021;
    default:
      return Sht2xVariant::Sht2xCompatible;
    }
  }

  // The 64-bit serial from both accesses, in the order of the variant's
  // document.
  [[nodiscard]] static constexpr std::uint64_t
  serial_from_id(std::span<const std::uint8_t, 8> first,
                 std::span<const std::uint8_t, 6> second,
                 bool silabs) noexcept {
    const std::array<std::uint8_t, 8> bytes =
        silabs ? std::array<std::uint8_t, 8>{first[0],  first[2],  first[4],
                                             first[6],  second[0], second[1],
                                             second[3], second[4]}
               : std::array<std::uint8_t, 8>{second[3], second[4], first[0],
                                             first[2],  first[4],  first[6],
                                             second[0], second[1]};
    std::uint64_t serial = 0;
    for (const std::uint8_t byte : bytes)
      serial = (serial << 8) | byte;
    return serial;
  }

  // Heater control register value for a level, keeping bits 7 to 4 as read
  // (Si7021-A20 register 2, Si7013-A20 user register 3, HEATER[3:0] in D3
  // to D0, D7 to D4 reserved, reset 0x00).
  [[nodiscard]] static constexpr std::expected<std::uint8_t, Sht2xError>
  heater_control(std::uint8_t current, std::uint8_t level) noexcept {
    if (level > kHeaterLevelMax)
      return std::unexpected(Sht2xError::BadArgument);
    return static_cast<std::uint8_t>((current & 0xF0u) | level);
  }

  // Reads the electronic id at `address` and returns the variant and the
  // 64-bit serial. At 0x41 only a Si7013 is accepted, anything else gives
  // Unrecognized.
  //   1. write 0xFC 0xC9, read 6. A CRC that fits no reading gives
  //      Unrecognized.
  //   2. write 0xFA 0x0F, read 8. When all 14 bytes of both reads are 0x00
  //      the result is ZeroId. The CRC is a CRC-8 with init 0x00, and the
  //      CRC of any run of 0x00 bytes is 0x00, so an all-zero reply passes
  //      every CRC of both accesses. It is what a bus with SDA held low, or
  //      a part that ACKs and returns zeros, gives. A zero serial needs all
  //      14 bytes to be 0x00, so refusing them refuses exactly a zero
  //      serial. Neither the SHT2x eID note nor Si7021-A20 5.3 says a
  //      serial of zero cannot occur, so this is a project rule. No other
  //      id is ruled out by those documents.
  //   3. Only when SNB_3 names a Si70xx, write 0x84 0xB8 and read 1. A
  //      revision other than 0xFF or 0x20, or a NACK, gives Sht2xCompatible.
  // Nothing is configured. Step 3 exists because an SHT2x serial byte SNC_1
  // could hold 0x0D, 0x14 or 0x15 by chance, so the id byte alone is not
  // proof. The SHT2x documents do not say what an SHT2x does with 0x84 0xB8,
  // which is the one risk left. The HTU21D datasheets HPC199_3 and HPC199_6
  // mention an electronic id but do not give its commands, so a HTU21D that
  // NACKs step 1 is reported as WriteNack. What these writes do to a TI HDC1080
  // or INA219 at 0x40 is in climate_identify.h. Any other device at 0x40 also
  // receives these writes, so call this only when the board says 0x40 is
  // free. A part with a writable register 0xFC, such as an ES7210 audio
  // codec, would take step 1 as a register write.
  [[nodiscard]] static std::expected<Sht2xIdentity, Sht2xError>
  identify(const ClimateIo &io, std::uint8_t address = kAddress) noexcept {
    if (!climate_io_ready(io))
      return std::unexpected(Sht2xError::IoUnset);
    if (!valid_address(address))
      return std::unexpected(Sht2xError::BadAddress);
    std::array<std::uint8_t, 6> second{};
    if (!io.write(io.context, address, kReadIdSecond))
      return std::unexpected(Sht2xError::WriteNack);
    io.delay_ms(io.context, kIdWaitMs);
    if (!io.read(io.context, address, second))
      return std::unexpected(Sht2xError::ReadNack);
    if (!id_second_valid(second))
      return std::unexpected(Sht2xError::Unrecognized);
    std::array<std::uint8_t, 8> first{};
    if (!io.write(io.context, address, kReadIdFirst))
      return std::unexpected(Sht2xError::WriteNack);
    io.delay_ms(io.context, kIdWaitMs);
    if (!io.read(io.context, address, first))
      return std::unexpected(Sht2xError::ReadNack);
    if (all_zero(first) && all_zero(second))
      return std::unexpected(Sht2xError::ZeroId);
    if (!id_first_valid(first))
      return std::unexpected(Sht2xError::Unrecognized);

    Sht2xVariant variant = variant_from_id(second[0]);
    std::optional<std::uint8_t> firmware;
    if (variant != Sht2xVariant::Sht2xCompatible) {
      std::array<std::uint8_t, 1> revision{};
      bool answered = io.write(io.context, address, kReadFirmwareRevision);
      if (answered) {
        io.delay_ms(io.context, kIdWaitMs);
        answered = io.read(io.context, address, revision);
      }
      if (answered &&
          (revision[0] == kFirmware1p0 || revision[0] == kFirmware2p0))
        firmware = revision[0];
      else
        variant = Sht2xVariant::Sht2xCompatible;
    }
    if (!valid_address(address, variant))
      return std::unexpected(Sht2xError::Unrecognized);
    const bool silabs = variant != Sht2xVariant::Sht2xCompatible;
    return Sht2xIdentity{.variant = variant,
                         .serial = serial_from_id(first, second, silabs),
                         .firmware_revision = firmware};
  }

  // Borrows `io` for the driver's life. `variant` sets the waits and which
  // commands are allowed. Sht2xCompatible is always safe at 0x40. Every call
  // returns BadAddress when `address` does not fit `variant`, 0x41 needs
  // Si7013.
  constexpr Sht2x(const ClimateIo &io,
                  Sht2xVariant variant = Sht2xVariant::Sht2xCompatible,
                  std::uint8_t address = kAddress) noexcept
      : io_(io), variant_(variant), address_(address) {}

  // One temperature then one humidity measurement at `resolution`, which
  // must match the user register (reset value Rh12T14).
  [[nodiscard]] std::expected<Sht2xValues, Sht2xError>
  measure(Sht2xResolution resolution = Sht2xResolution::Rh12T14) noexcept {
    const auto temperature =
        measure_word(Sht2xQuantity::Temperature, resolution);
    if (!temperature)
      return std::unexpected(temperature.error());
    const auto humidity = measure_word(Sht2xQuantity::Humidity, resolution);
    if (!humidity)
      return std::unexpected(humidity.error());
    return decode_values(*temperature, *humidity, variant_);
  }

  // One no hold measurement. Returns the raw word with its status bits, or
  // a diagnostic word as it came.
  [[nodiscard]] std::expected<std::uint16_t, Sht2xError>
  measure_word(Sht2xQuantity quantity, Sht2xResolution resolution) noexcept {
    if (const auto ok = ready(); !ok)
      return std::unexpected(ok.error());
    const Sht2xVariantInfo &info = sht2x_variant_info(variant_);
    const std::size_t index = static_cast<std::size_t>(resolution) - 1;
    const bool humidity = quantity == Sht2xQuantity::Humidity;
    const std::array<std::uint8_t, 1> command{humidity ? kMeasureHumidity
                                                       : kMeasureTemperature};
    const std::uint16_t wait =
        index < 4
            ? (humidity ? info.humidity_ms[index] : info.temperature_ms[index])
            : (humidity ? info.humidity_ms[0] : info.temperature_ms[0]);
    if (!io_.write(io_.context, address_, command))
      return std::unexpected(Sht2xError::WriteNack);
    io_.delay_ms(io_.context, wait);
    std::array<std::uint8_t, 3> bytes{};
    if (!io_.read(io_.context, address_, bytes))
      return std::unexpected(Sht2xError::ReadNack);
    return decode_word(bytes, quantity, variant_);
  }

  [[nodiscard]] std::expected<Sht2xUserRegister, Sht2xError>
  read_user_register() noexcept {
    const auto value = read_byte(kReadUserRegister);
    if (!value)
      return std::unexpected(value.error());
    return Sht2xUserRegister{.raw = *value};
  }

  // Writes the user register. Use a value made from read_user_register()
  // with the encoders above. This changes the part's resolution and heater.
  [[nodiscard]] std::expected<void, Sht2xError>
  write_user_register(Sht2xUserRegister value) noexcept {
    return write_byte(kWriteUserRegister, value.raw);
  }

  // Si70xx only.
  [[nodiscard]] std::expected<std::uint8_t, Sht2xError>
  read_heater_control() noexcept {
    if (!sht2x_variant_info(variant_).silabs_commands)
      return std::unexpected(Sht2xError::NotSupported);
    return read_byte(kReadHeaterControl);
  }

  // Si70xx only. Reads the register, sets the level, writes it back. The
  // heater runs only while the user register heater bit is set. No duty
  // limit is documented. Si7021-A20 register 2 gives the bits. The Si7013
  // uses the same 0x51 and 0x11 commands (Si7013-A20 table 14, "Write/Read
  // Heater Setup (User register 3)") and the same layout, HEATER[3:0] in D3
  // to D0 with D7 to D4 reserved (Si7013-A20 5.6, table 20, user register
  // 3).
  [[nodiscard]] std::expected<void, Sht2xError>
  set_heater_level(std::uint8_t level) noexcept {
    const auto current = read_heater_control();
    if (!current)
      return std::unexpected(current.error());
    const auto value = heater_control(*current, level);
    if (!value)
      return std::unexpected(value.error());
    return write_byte(kWriteHeaterControl, *value);
  }

  // Soft reset, then waits the variant's reset time. Resets the user
  // register except the heater bit (SHT21 datasheet 5.5).
  [[nodiscard]] std::expected<void, Sht2xError> soft_reset() noexcept {
    if (const auto ok = ready(); !ok)
      return std::unexpected(ok.error());
    const std::array<std::uint8_t, 1> command{kSoftReset};
    if (!io_.write(io_.context, address_, command))
      return std::unexpected(Sht2xError::WriteNack);
    io_.delay_ms(io_.context, sht2x_variant_info(variant_).soft_reset_ms);
    return {};
  }

private:
  template <std::size_t N>
  [[nodiscard]] static constexpr bool
  all_zero(const std::array<std::uint8_t, N> &bytes) noexcept {
    for (const std::uint8_t byte : bytes)
      if (byte != 0)
        return false;
    return true;
  }

  [[nodiscard]] std::expected<void, Sht2xError> ready() const noexcept {
    if (!climate_io_ready(io_))
      return std::unexpected(Sht2xError::IoUnset);
    if (!valid_address(address_, variant_))
      return std::unexpected(Sht2xError::BadAddress);
    return {};
  }

  [[nodiscard]] std::expected<std::uint8_t, Sht2xError>
  read_byte(std::uint8_t command) noexcept {
    if (const auto ok = ready(); !ok)
      return std::unexpected(ok.error());
    const std::array<std::uint8_t, 1> bytes{command};
    if (!io_.write(io_.context, address_, bytes))
      return std::unexpected(Sht2xError::WriteNack);
    std::array<std::uint8_t, 1> value{};
    if (!io_.read(io_.context, address_, value))
      return std::unexpected(Sht2xError::ReadNack);
    return value[0];
  }

  [[nodiscard]] std::expected<void, Sht2xError>
  write_byte(std::uint8_t command, std::uint8_t value) noexcept {
    if (const auto ok = ready(); !ok)
      return std::unexpected(ok.error());
    const std::array<std::uint8_t, 2> bytes{command, value};
    if (!io_.write(io_.context, address_, bytes))
      return std::unexpected(Sht2xError::WriteNack);
    return {};
  }

  ClimateIo io_;
  Sht2xVariant variant_;
  std::uint8_t address_;
};

} // namespace embedded_sensor_codecs
