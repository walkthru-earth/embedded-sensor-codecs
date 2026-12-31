#pragma once

// Sensirion SEN6x environmental sensor node over I2C, header only and bus
// agnostic. Written from the SEN6x datasheet, version 1.0 (October 2026),
// sections 1, 4.1 to 4.8 and 8. No Sensirion driver code is copied.
//
// Framing (datasheet 4.6 and 4.7). A command is a 16-bit id sent MSB first
// with no CRC. Every data word is two bytes, MSB first, followed by a CRC-8
// (polynomial 0x31, init 0xFF, no final XOR). The controller writes the
// command, waits the execution time, then reads N words of 3 bytes. The
// sensor does not stretch the clock, it NACKs the address while busy.
//
// The family. SEN62, SEN63C, SEN65, SEN66, SEN68 and SEN69C share the address
// 0x6B and the framing. Table 27 lists which commands each one takes. The
// measured values and raw values commands and layouts differ per variant
// (tables 31 to 36, 4.8.10 to 4.8.12), the VOC and NOx commands exist only on
// SEN65, SEN66, SEN68 and SEN69C, and the CO2 commands only on SEN63C, SEN66
// and SEN69C. Sen6x::kLayouts holds one descriptor per variant with all of
// that, checked at build time, and identify() picks it.
//
// Command gating. The datasheet does not say what a member does with a
// command id it does not list, or with a firmware gated command on older
// firmware. It might NACK, return stale bytes or ignore it. So after
// identify() or assume_variant() the driver never sends a command the
// variant does not list, and never sends a firmware gated command below its
// threshold or while the firmware version is unknown. It returns
// Sen6xError::NotSupported with no bus traffic instead. Before any
// identification the 1.0.0 calls are not gated, as in 1.0.0. The newer
// read_values(), read_raw_values(), perform_co2_factory_reset() and
// sht_heater_measurements() need a known variant and return NotSupported
// until then. Measurement and idle mode are not tracked, the caller keeps to
// the mode table 27 gives.
//
// SEN60 is not here. It was a different device at 0x6C with its own commands,
// and datasheet version 1.0 section 8 says version 0.91 removed it.
//
// The SEN63C read and decode (read_sen63c_values, decode_sen63c,
// Sen63cValues) stay as they were. read_values() and decode_values() cover
// every variant, SEN63C included.

#include "embedded_sensor_codecs/sensirion_crc.h"
#include "embedded_sensor_codecs/version.h"

#include <array>
#include <bit>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <initializer_list>
#include <optional>
#include <span>
#include <string_view>
#include <utility>

namespace embedded_sensor_codecs {

// One callback call is one whole I2C transaction to a 7-bit address. `write`
// sends `data` after the address header and `read` fills `data`. Both return
// false on any NACK or bus error, and `read` also returns false when it got
// fewer bytes than asked. `delay_ms` blocks the calling task.
struct Sen6xIo {
  void *context = nullptr;
  bool (*write)(void *context, std::uint8_t address,
                std::span<const std::uint8_t> data) = nullptr;
  bool (*read)(void *context, std::uint8_t address,
               std::span<std::uint8_t> data) = nullptr;
  void (*delay_ms)(void *context, std::uint32_t milliseconds) = nullptr;
};

// Why a SEN6x call failed. Success is the value side of std::expected.
enum class [[nodiscard]] Sen6xError : std::uint8_t {
  IoUnset = 1,        // a callback is missing, no bus traffic at all
  WriteNack = 2,      // the command write failed, sensor busy or absent
  ReadNack = 3,       // the response read failed
  Crc = 4,            // a received word failed its CRC-8
  BadText = 5,        // a string reply holds a byte outside printable ASCII
  RestartTooSoon = 6, // start refused inside the 24 s CO2 conditioning window
  OutOfRange = 7,     // an argument outside the datasheet range, no bus traffic
  // A CO2 calibration write inside the 24 s CO2 conditioning window, no bus
  // traffic
  ConditioningWindow = 8,
  // A device answered at 0x6B, but neither its product type nor its product
  // name says SEN6x, see identify()
  UnknownVariant = 9,
  // The identified variant does not list the command, its firmware is below
  // the command's threshold or not known, or the call needs a variant and
  // none is known. No bus traffic.
  NotSupported = 10,
};

[[nodiscard]] constexpr const char *
sen6x_error_name(Sen6xError error) noexcept {
  switch (error) {
  case Sen6xError::IoUnset:
    return "io-unset";
  case Sen6xError::WriteNack:
    return "write-nack";
  case Sen6xError::ReadNack:
    return "read-nack";
  case Sen6xError::Crc:
    return "crc";
  case Sen6xError::BadText:
    return "bad-text";
  case Sen6xError::RestartTooSoon:
    return "restart-too-soon";
  case Sen6xError::OutOfRange:
    return "out-of-range";
  case Sen6xError::ConditioningWindow:
    return "conditioning-window";
  case Sen6xError::UnknownVariant:
    return "unknown-variant";
  case Sen6xError::NotSupported:
    return "not-supported";
  }
  return "unknown";
}

// CRC-8 of one data word, datasheet 4.6. crc({0xBE, 0xEF}) is 0x92. Kept
// for existing callers. It is sensirion_crc8 from sensirion_crc.h.
[[nodiscard]] constexpr std::uint8_t
sen6x_crc8(std::span<const std::uint8_t, 2> word) noexcept {
  return sensirion_crc8(word);
}

// One command id and its execution time from datasheet table 27.
struct Sen6xCommand {
  std::uint16_t id = 0;
  std::uint16_t execution_ms = 0;
};

// SEN63C measured values, 0x0471, datasheet table 32. Each quantity is empty
// when the sensor reports its unknown sentinel (0xFFFF for the uint16 PM
// words, 0x7FFF for the int16 RH, T and CO2 words). CO2 stays 0x7FFF for up
// to 24 s after a start. Raw words are kept for diagnostics.
struct Sen63cValues {
  std::array<std::uint16_t, 7> raw{};
  std::optional<float> pm1_ug_m3;
  std::optional<float> pm25_ug_m3;
  std::optional<float> pm4_ug_m3;
  std::optional<float> pm10_ug_m3;
  std::optional<float> relative_humidity_percent;
  std::optional<float> temperature_c;
  std::optional<std::int16_t> co2_ppm;
};

// Number concentrations, 0x0316, datasheet table 40, in particles per cm3.
// Each value is empty on the 0xFFFF sentinel.
struct Sen6xNumberConcentrations {
  std::array<std::uint16_t, 5> raw{};
  std::optional<float> pm0p5_per_cm3;
  std::optional<float> pm1_per_cm3;
  std::optional<float> pm2p5_per_cm3;
  std::optional<float> pm4_per_cm3;
  std::optional<float> pm10_per_cm3;
};

// Device status register, datasheet 4.3. Error bits are sticky until Read And
// Clear Device Status or a reset. The fan speed warning clears itself.
struct Sen6xStatus {
  std::uint32_t raw = 0;

  static constexpr std::uint32_t kFanSpeedWarning = 1u << 21; // not sticky
  static constexpr std::uint32_t kCo2Error1 = 1u << 12;       // SEN63C, SEN69C
  static constexpr std::uint32_t kPmError = 1u << 11;
  static constexpr std::uint32_t kHchoError = 1u << 10; // SEN68, SEN69C
  static constexpr std::uint32_t kCo2Error2 = 1u << 9;  // SEN66 only
  static constexpr std::uint32_t kGasError = 1u << 7;   // VOC and NOx
  static constexpr std::uint32_t kRhtError = 1u << 6;
  static constexpr std::uint32_t kFanError = 1u << 4;
  // Error bits each variant can raise, from the "Applies to" line of
  // datasheet 4.3.2 to 4.3.8. PM, RH&T and FAN apply to every variant.
  static constexpr std::uint32_t kSen62Errors =
      kPmError | kRhtError | kFanError;
  static constexpr std::uint32_t kSen63cErrors =
      kCo2Error1 | kPmError | kRhtError | kFanError;
  static constexpr std::uint32_t kSen65Errors =
      kPmError | kGasError | kRhtError | kFanError;
  static constexpr std::uint32_t kSen66Errors =
      kPmError | kCo2Error2 | kGasError | kRhtError | kFanError;
  static constexpr std::uint32_t kSen68Errors =
      kPmError | kHchoError | kGasError | kRhtError | kFanError;
  static constexpr std::uint32_t kSen69cErrors =
      kCo2Error1 | kPmError | kHchoError | kGasError | kRhtError | kFanError;

  constexpr bool fan_speed_warning() const noexcept {
    return (raw & kFanSpeedWarning) != 0;
  }
  // CO2-1, the bit of SEN63C and SEN69C (4.3.2). SEN66 uses co2_2_error().
  constexpr bool co2_error() const noexcept { return (raw & kCo2Error1) != 0; }
  constexpr bool co2_2_error() const noexcept {
    return (raw & kCo2Error2) != 0;
  }
  constexpr bool pm_error() const noexcept { return (raw & kPmError) != 0; }
  constexpr bool hcho_error() const noexcept { return (raw & kHchoError) != 0; }
  constexpr bool gas_error() const noexcept { return (raw & kGasError) != 0; }
  constexpr bool rht_error() const noexcept { return (raw & kRhtError) != 0; }
  constexpr bool fan_error() const noexcept { return (raw & kFanError) != 0; }
  constexpr bool sen63c_error() const noexcept {
    return (raw & kSen63cErrors) != 0;
  }
  // True when any bit of `errors` is set. Pass Sen6xLayout::status_errors to
  // test only the bits that variant can raise.
  constexpr bool any_error(std::uint32_t errors) const noexcept {
    return (raw & errors) != 0;
  }
};

// Set Temperature Offset Parameters, 0x60B2, datasheet 4.8.14 table 41. The
// compensated temperature is T + slope * T + offset, in the slot given. The
// five slots add up. Volatile, a reset puts every slot back to zero.
struct Sen6xTemperatureOffset {
  std::int16_t offset_x200 = 0;      // offset in C times 200
  std::int16_t slope_x10000 = 0;     // normalized slope times 10000
  std::uint16_t time_constant_s = 0; // 0 applies within the next second
  std::uint16_t slot = 0;            // 0 to 4
};

// Firmware version, 0xD100, datasheet table 48. Ordered by major then minor,
// as the firmware thresholds of tables 51, 52 and 60 compare them.
struct Sen6xVersion {
  std::uint8_t major = 0;
  std::uint8_t minor = 0;

  friend constexpr bool operator==(const Sen6xVersion &,
                                   const Sen6xVersion &) = default;
  friend constexpr std::strong_ordering
  operator<=>(const Sen6xVersion &, const Sen6xVersion &) = default;
};

// A string reply (product name, product type or serial number), up to 32
// printable ASCII characters. `chars` is always NUL terminated.
struct Sen6xText {
  std::array<char, 33> chars{};
  std::size_t size = 0;
  constexpr std::string_view view() const noexcept {
    return {chars.data(), size};
  }
  constexpr const char *c_str() const noexcept { return chars.data(); }
};

// The members at 0x6B, from the product overview and table 69 of datasheet
// version 1.0. The numbers never change once released. 0 is never used, the
// firmware keeps it for unknown.
enum class Sen6xVariant : std::uint8_t {
  Sen62 = 1,
  Sen63c = 2,
  Sen65 = 3,
  Sen66 = 4,
  Sen68 = 5,
  Sen69c = 6,
};

[[nodiscard]] constexpr std::string_view
sen6x_variant_name(Sen6xVariant variant) noexcept {
  switch (variant) {
  case Sen6xVariant::Sen62:
    return "SEN62";
  case Sen6xVariant::Sen63c:
    return "SEN63C";
  case Sen6xVariant::Sen65:
    return "SEN65";
  case Sen6xVariant::Sen66:
    return "SEN66";
  case Sen6xVariant::Sen68:
    return "SEN68";
  case Sen6xVariant::Sen69c:
    return "SEN69C";
  }
  return "unknown";
}

// What one word of a measured values or raw values reply carries.
enum class Sen6xQuantity : std::uint8_t {
  Pm1 = 1,
  Pm25 = 2,
  Pm4 = 3,
  Pm10 = 4,
  RelativeHumidity = 5,
  Temperature = 6,
  VocIndex = 7,
  NoxIndex = 8,
  Hcho = 9,
  Co2 = 10,
  VocRaw = 11, // raw values only, ticks
  NoxRaw = 12, // raw values only, ticks
  Co2Raw = 13, // SEN66 raw values only, ppm, not interpolated
};

// One reply word. The value is the word as int16 or uint16, divided by
// `divisor`. `sentinel` is the unknown value the datasheet gives, 0x7FFF for
// every int16 word and 0xFFFF for every uint16 word.
struct Sen6xField {
  Sen6xQuantity quantity{};
  bool is_signed = false;
  std::uint16_t divisor = 1;
  std::uint16_t sentinel = 0xFFFF;
};

// Which quantities a variant can fill. Every variant reads number
// concentrations with 0x0316 (table 27, table 40) and PM, RH and T in words
// 0 to 5 of its measured values (tables 31 to 36).
struct Sen6xCapabilities {
  bool pm_mass = false;
  bool pm_number = false;
  bool relative_humidity = false;
  bool temperature = false;
  bool voc_index = false;
  bool nox_index = false;
  bool hcho = false;
  bool co2 = false;
};

// The command groups of table 27 beyond the commands every member takes.
// `voc_nox` is 0x60D0, 0x6181 and 0x60E1 (SEN65, SEN66, SEN68, SEN69C).
// `co2` is 0x6707, 0x6754, 0x6711, 0x6720 and 0x6736 (SEN63C, SEN66,
// SEN69C).
struct Sen6xCommandGroups {
  bool voc_nox = false;
  bool co2 = false;
};

// The lowest firmware version that takes a command, datasheet 4.8.24, 4.8.25
// and 4.8.33. {0, 0} means every version.
struct Sen6xFirmwareGates {
  // Get SHT Heater Measurements (0x6790) and the 20 ms Activate SHT Heater.
  // Older firmware lacks 0x6790 and needs 1300 ms after 0x6765, table 51.
  Sen6xVersion sht_heater_measurements{};
  // Perform CO2 Sensor Factory Reset (0x6754), table 60. SEN66 from 1.2,
  // SEN63C and SEN69C in every version.
  Sen6xVersion co2_factory_reset{};
};

// The longest measured values reply, SEN69C, table 36.
inline constexpr std::size_t kSen6xMaxValueWords = 10;
// The longest raw values reply, SEN66, 4.8.12.
inline constexpr std::size_t kSen6xMaxRawWords = 5;
// PM1, PM2.5, PM4, PM10, RH and T, words 0 to 5 of every measured layout.
inline constexpr std::size_t kSen6xCommonWords = 6;
// RH and T, words 0 and 1 of every raw layout, 4.8.10 to 4.8.12.
inline constexpr std::size_t kSen6xCommonRawWords = 2;

// One descriptor per variant. Every field of a reply is listed with its own
// type, divisor and sentinel, because the same quantity is typed differently
// across variants. CO2 is uint16 with 0xFFFF on SEN66 (table 34) and int16
// with 0x7FFF on SEN63C and SEN69C (tables 32 and 36).
struct Sen6xLayout {
  Sen6xVariant variant = Sen6xVariant::Sen62;
  // The product type as datasheet table 43 prints it, "0x" and 8 digits. A
  // sensor may send only the digits, see variant_from_product_type().
  std::string_view product_type{};
  // Read Measured Values of this variant, table 27, tables 31 to 36.
  Sen6xCommand values_command{};
  std::size_t value_words = 0;
  std::array<Sen6xField, kSen6xMaxValueWords> value_fields{};
  // Read Measured Raw Values of this variant, 4.8.10 to 4.8.12.
  Sen6xCommand raw_command{};
  std::size_t raw_words = 0;
  std::array<Sen6xField, kSen6xMaxRawWords> raw_fields{};
  Sen6xCommandGroups groups{};
  // Status error bits the variant can raise, datasheet 4.3.
  std::uint32_t status_errors = 0;
  // True for SEN63C and SEN69C, which condition their CO2 sensor for 24 s
  // after each start, datasheet 4.8.1.
  bool co2_conditioning = false;
  Sen6xFirmwareGates firmware{};
  Sen6xCapabilities capabilities{};
};

namespace detail {
// Never defined and never constexpr. sen6x_checked_layout() calls one only
// for a broken descriptor, which ends constant evaluation, so the build
// stops with the name in the diagnostic.
void sen6x_layout_word_count_out_of_range();
void sen6x_layout_common_words_out_of_order();
void sen6x_layout_sentinel_mismatch();
void sen6x_layout_field_past_end();
void sen6x_layout_field_repeated();
void sen6x_layout_field_wrong_kind();
void sen6x_layout_capability_mismatch();

// Field descriptions from tables 31 to 36 and 4.8.10 to 4.8.12.
[[nodiscard]] constexpr Sen6xField sen6x_field(Sen6xQuantity quantity,
                                               bool is_signed,
                                               std::uint16_t divisor) noexcept {
  return {.quantity = quantity,
          .is_signed = is_signed,
          .divisor = divisor,
          .sentinel = static_cast<std::uint16_t>(is_signed ? 0x7FFF : 0xFFFF)};
}
inline constexpr Sen6xField kSen6xPm1 =
    sen6x_field(Sen6xQuantity::Pm1, false, 10);
inline constexpr Sen6xField kSen6xPm25 =
    sen6x_field(Sen6xQuantity::Pm25, false, 10);
inline constexpr Sen6xField kSen6xPm4 =
    sen6x_field(Sen6xQuantity::Pm4, false, 10);
inline constexpr Sen6xField kSen6xPm10 =
    sen6x_field(Sen6xQuantity::Pm10, false, 10);
inline constexpr Sen6xField kSen6xRh =
    sen6x_field(Sen6xQuantity::RelativeHumidity, true, 100);
inline constexpr Sen6xField kSen6xT =
    sen6x_field(Sen6xQuantity::Temperature, true, 200);
inline constexpr Sen6xField kSen6xVoc =
    sen6x_field(Sen6xQuantity::VocIndex, true, 10);
inline constexpr Sen6xField kSen6xNox =
    sen6x_field(Sen6xQuantity::NoxIndex, true, 10);
inline constexpr Sen6xField kSen6xHcho =
    sen6x_field(Sen6xQuantity::Hcho, false, 10);
inline constexpr Sen6xField kSen6xCo2I16 =
    sen6x_field(Sen6xQuantity::Co2, true, 1);
inline constexpr Sen6xField kSen6xCo2U16 =
    sen6x_field(Sen6xQuantity::Co2, false, 1);
inline constexpr Sen6xField kSen6xVocRaw =
    sen6x_field(Sen6xQuantity::VocRaw, false, 1);
inline constexpr Sen6xField kSen6xNoxRaw =
    sen6x_field(Sen6xQuantity::NoxRaw, false, 1);
inline constexpr Sen6xField kSen6xCo2Raw =
    sen6x_field(Sen6xQuantity::Co2Raw, false, 1);

[[nodiscard]] constexpr bool sen6x_measured_quantity(Sen6xQuantity q) noexcept {
  return std::to_underlying(q) >= std::to_underlying(Sen6xQuantity::Pm1) &&
         std::to_underlying(q) <= std::to_underlying(Sen6xQuantity::Co2);
}
[[nodiscard]] constexpr bool sen6x_raw_quantity(Sen6xQuantity q) noexcept {
  return q == Sen6xQuantity::RelativeHumidity ||
         q == Sen6xQuantity::Temperature ||
         (std::to_underlying(q) >= std::to_underlying(Sen6xQuantity::VocRaw) &&
          std::to_underlying(q) <= std::to_underlying(Sen6xQuantity::Co2Raw));
}

template <std::size_t N>
consteval void sen6x_check_fields(const std::array<Sen6xField, N> &fields,
                                  std::size_t words, bool raw) {
  for (std::size_t i = 0; i < N; ++i) {
    const Sen6xField &field = fields[i];
    if (i >= words) {
      if (std::to_underlying(field.quantity) != 0)
        sen6x_layout_field_past_end();
      continue;
    }
    if (raw ? !sen6x_raw_quantity(field.quantity)
            : !sen6x_measured_quantity(field.quantity))
      sen6x_layout_field_wrong_kind();
    if (field.divisor == 0 ||
        field.sentinel != (field.is_signed ? 0x7FFF : 0xFFFF))
      sen6x_layout_sentinel_mismatch();
    for (std::size_t j = 0; j < i; ++j)
      if (fields[j].quantity == field.quantity)
        sen6x_layout_field_repeated();
  }
}

template <std::size_t N>
[[nodiscard]] consteval bool sen6x_has(const std::array<Sen6xField, N> &fields,
                                       std::size_t words, Sen6xQuantity q) {
  for (std::size_t i = 0; i < words && i < N; ++i)
    if (fields[i].quantity == q)
      return true;
  return false;
}

[[nodiscard]] consteval bool sen6x_same_field(const Sen6xField &a,
                                              const Sen6xField &b) {
  return a.quantity == b.quantity && a.is_signed == b.is_signed &&
         a.divisor == b.divisor && a.sentinel == b.sentinel;
}
} // namespace detail

// Refuses at build time a descriptor whose word counts fall outside the
// datasheet replies, whose words 0 to 5 are not PM1, PM2.5, PM4, PM10, RH
// and T as tables 31 to 36 give them, whose raw words 0 and 1 are not RH and
// T, whose sentinels disagree with their types, which repeats a quantity,
// lists a field past its reply or a raw quantity among measured values, or
// whose capabilities and command groups disagree with its fields.
[[nodiscard]] consteval Sen6xLayout sen6x_checked_layout(Sen6xLayout layout) {
  if (layout.value_words < kSen6xCommonWords ||
      layout.value_words > kSen6xMaxValueWords ||
      layout.raw_words < kSen6xCommonRawWords ||
      layout.raw_words > kSen6xMaxRawWords)
    detail::sen6x_layout_word_count_out_of_range();
  const std::array<Sen6xField, kSen6xCommonWords> common{
      detail::kSen6xPm1,  detail::kSen6xPm25, detail::kSen6xPm4,
      detail::kSen6xPm10, detail::kSen6xRh,   detail::kSen6xT};
  for (std::size_t i = 0; i < common.size(); ++i)
    if (!detail::sen6x_same_field(layout.value_fields[i], common[i]))
      detail::sen6x_layout_common_words_out_of_order();
  if (!detail::sen6x_same_field(layout.raw_fields[0], detail::kSen6xRh) ||
      !detail::sen6x_same_field(layout.raw_fields[1], detail::kSen6xT))
    detail::sen6x_layout_common_words_out_of_order();
  detail::sen6x_check_fields(layout.value_fields, layout.value_words, false);
  detail::sen6x_check_fields(layout.raw_fields, layout.raw_words, true);
  // consteval, because GCC 13 has no P2564. Without it the lambda is not an
  // immediate function, and its call of sen6x_has() must be a constant alone.
  const auto has = [&](Sen6xQuantity q) consteval {
    return detail::sen6x_has(layout.value_fields, layout.value_words, q);
  };
  const auto &caps = layout.capabilities;
  if (!caps.pm_mass || !caps.pm_number || !caps.relative_humidity ||
      !caps.temperature || caps.voc_index != has(Sen6xQuantity::VocIndex) ||
      caps.nox_index != has(Sen6xQuantity::NoxIndex) ||
      caps.hcho != has(Sen6xQuantity::Hcho) ||
      caps.co2 != has(Sen6xQuantity::Co2) ||
      layout.groups.voc_nox != caps.voc_index ||
      layout.groups.co2 != caps.co2 || (layout.co2_conditioning && !caps.co2))
    detail::sen6x_layout_capability_mismatch();
  return layout;
}

// Measured values of any variant. Each quantity is empty when the variant
// does not measure it, or when the sensor sent the field's unknown sentinel.
// `raw` keeps the reply words for provenance, the first `words` of them.
struct Sen6xValues {
  Sen6xVariant variant = Sen6xVariant::Sen62;
  std::array<std::uint16_t, kSen6xMaxValueWords> raw{};
  std::size_t words = 0;
  std::optional<float> pm1_ug_m3{};
  std::optional<float> pm25_ug_m3{};
  std::optional<float> pm4_ug_m3{};
  std::optional<float> pm10_ug_m3{};
  std::optional<float> relative_humidity_percent{};
  std::optional<float> temperature_c{};
  std::optional<float> voc_index{};
  std::optional<float> nox_index{};
  // Formaldehyde in ppb, value / 10, tables 35 and 36.
  std::optional<float> hcho_ppb{};
  // int32 holds both the int16 and the uint16 CO2 word without loss.
  std::optional<std::int32_t> co2_ppm{};
};

// Raw values of any variant, 4.8.10 to 4.8.12. RH and T are scaled as in the
// measured values. VOC and NOx are raw sensor ticks. CO2 is the SEN66 raw
// CO2 in ppm, not interpolated, updated every 5 s.
struct Sen6xRawValues {
  Sen6xVariant variant = Sen6xVariant::Sen62;
  std::array<std::uint16_t, kSen6xMaxRawWords> raw{};
  std::size_t words = 0;
  std::optional<float> relative_humidity_percent{};
  std::optional<float> temperature_c{};
  std::optional<std::uint16_t> voc_ticks{};
  std::optional<std::uint16_t> nox_ticks{};
  std::optional<std::uint16_t> co2_ppm{};
};

// Get SHT Heater Measurements, 0x6790, table 52. Both are empty (0x7FFF)
// until the heating cycle has finished.
struct Sen6xHeaterValues {
  std::array<std::uint16_t, 2> raw{};
  std::optional<float> relative_humidity_percent{};
  std::optional<float> temperature_c{};
};

// What identify() read. `variant` is empty for a SEN6x family member whose
// product type matched none of table 43, named by a product name starting
// with "SEN6". The texts are kept as read, for provenance. `product_type`
// is empty when its read failed. `product_name` is read only when the type
// did not name a variant. `serial_number` (0xD033, table 45) and `firmware`
// (0xD100, table 48) are empty when their read failed.
struct Sen6xIdentity {
  std::optional<Sen6xVariant> variant{};
  std::optional<Sen6xText> product_type{};
  std::optional<Sen6xText> product_name{};
  std::optional<Sen6xText> serial_number{};
  std::optional<Sen6xVersion> firmware{};
};

class Sen6x {
public:
  static constexpr std::uint8_t kAddress = 0x6B;
  // Every address the family uses, datasheet 4.4 table 26. One, it is fixed.
  static constexpr std::array<std::uint8_t, 1> kAddresses{kAddress};
  // Power on until I2C communication may start, datasheet table 1.
  static constexpr std::uint32_t kPowerUpMs = 100;
  // After a start the SEN63C and the SEN69C condition their CO2 sensor for
  // 24 s, datasheet 4.8.1. Inside that window they must not be started
  // again, and after a stop they must not take Set CO2 Sensor Automatic Self
  // Calibration, Perform Forced CO2 Recalibration or Perform CO2 Sensor
  // Factory Reset. The driver keeps the window for SEN63C, SEN69C and any
  // sensor whose variant is not known, never for SEN62, SEN65, SEN66 or SEN68.
  static constexpr std::uint32_t kCo2ConditioningMs = 24000;
  // The NOx index word stays at 0x7FFF for up to 11 s after power on or a
  // device reset, tables 33 to 36.
  static constexpr std::uint32_t kNoxFirstValueMs = 11000;
  // The SEN66 CO2 word stays at 0xFFFF for up to 6 s after a start, table 34.
  static constexpr std::uint32_t kSen66Co2FirstValueMs = 6000;
  // The HCHO word stays at 0xFFFF for up to 60 s after power on or a device
  // reset, tables 35 and 36 (for SEN69C after the first measurement).
  static constexpr std::uint32_t kHchoFirstValueMs = 60000;
  // Start-up times until specifications are met. VOC index under 1 h and NOx
  // index under 6 h (table 4), HCHO 10 min (table 7).
  static constexpr std::uint32_t kVocStartupS = 3600;
  static constexpr std::uint32_t kNoxStartupS = 21600;
  static constexpr std::uint32_t kHchoStartupS = 600;
  // First results after a start take about 1.1 s, datasheet 4.8.1.
  static constexpr std::uint32_t kFirstResultMs = 1100;
  // The fan runs at full speed for 10 s after Start Fan Cleaning. Wait that
  // long before starting a measurement, datasheet 4.8.23.
  static constexpr std::uint32_t kFanCleaningMs = 10000;
  // PM start-up time until specifications are met, datasheet table 2.
  static constexpr std::uint32_t kPmStartupS = 30;
  // Wait this long after Activate SHT Heater before a start, 4.8.24.
  static constexpr std::uint32_t kShtHeaterSettleMs = 20000;
  // Get SHT Heater Measurements may be polled this often, 4.8.25.
  static constexpr std::uint32_t kShtHeaterPollMs = 50;

  // Datasheet table 27.
  static constexpr Sen6xCommand kStartContinuousMeasurement{0x0021, 50};
  static constexpr Sen6xCommand kStopMeasurement{0x0104, 1400};
  static constexpr Sen6xCommand kGetDataReady{0x0202, 20};
  static constexpr Sen6xCommand kReadMeasuredValuesSen62{0x04A3, 20};
  static constexpr Sen6xCommand kReadMeasuredValuesSen63c{0x0471, 20};
  static constexpr Sen6xCommand kReadMeasuredValuesSen65{0x0446, 20};
  static constexpr Sen6xCommand kReadMeasuredValuesSen66{0x0300, 20};
  static constexpr Sen6xCommand kReadMeasuredValuesSen68{0x0467, 20};
  static constexpr Sen6xCommand kReadMeasuredValuesSen69c{0x04B5, 20};
  static constexpr Sen6xCommand kReadRawValuesSen62Sen63c{0x0492, 20};
  static constexpr Sen6xCommand kReadRawValuesSen65Sen68Sen69c{0x0455, 20};
  static constexpr Sen6xCommand kReadRawValuesSen66{0x0405, 20};
  static constexpr Sen6xCommand kReadNumberConcentrations{0x0316, 20};
  static constexpr Sen6xCommand kGetProductType{0xD002, 20};
  static constexpr Sen6xCommand kGetProductName{0xD014, 20};
  static constexpr Sen6xCommand kGetSerialNumber{0xD033, 20};
  static constexpr Sen6xCommand kReadDeviceStatus{0xD206, 20};
  static constexpr Sen6xCommand kReadAndClearDeviceStatus{0xD210, 20};
  static constexpr Sen6xCommand kGetVersion{0xD100, 20};
  static constexpr Sen6xCommand kDeviceReset{0xD304, 1200};
  static constexpr Sen6xCommand kStartFanCleaning{0x5607, 20};
  // Table 51 gives 20 ms from the firmware of Sen6xFirmwareGates and
  // 1300 ms on older firmware.
  static constexpr Sen6xCommand kActivateShtHeater{0x6765, 20};
  static constexpr Sen6xCommand kActivateShtHeaterOlderFirmware{0x6765, 1300};
  static constexpr Sen6xCommand kGetShtHeaterMeasurements{0x6790, 20};
  static constexpr Sen6xCommand kSetTemperatureOffset{0x60B2, 20};
  static constexpr Sen6xCommand kPerformCo2FactoryReset{0x6754, 1400};
  static constexpr Sen6xCommand kSetCo2AutoCalibration{0x6711, 20};
  static constexpr Sen6xCommand kSetSensorAltitude{0x6736, 20};

  // Valid Set Sensor Altitude input, datasheet 4.8.39.
  static constexpr std::uint16_t kMaxAltitudeM = 3000;
  static constexpr std::uint16_t kTemperatureOffsetSlots = 5;

  static constexpr std::uint16_t kUnknownU16 = 0xFFFF;
  static constexpr std::uint16_t kUnknownI16 = 0x7FFF;

  // A product name with this prefix marks a family member when its product
  // type matched nothing. A project heuristic. Table 44 publishes no product
  // names, and only "SEN63C" was seen on a bench (OpenSensor CrowPanel,
  // 2026-11-17, firmware 5.3). A name never selects a variant.
  static constexpr std::string_view kFamilyNamePrefix = "SEN6";

  // What table 43 prints before the 8 digits of every product type.
  static constexpr std::string_view kProductTypePrefix = "0x";

  // One descriptor per variant, in Sen6xVariant order. Command ids and
  // groups from table 27, product types from table 43, fields from tables
  // 31 to 36 and 4.8.10 to 4.8.12, error bits from 4.3, firmware gates from
  // tables 51, 52 and 60. sen6x_checked_layout() refuses a broken entry at
  // build time.
  static constexpr std::array<Sen6xLayout, 6> kLayouts{
      sen6x_checked_layout({
          .variant = Sen6xVariant::Sen62,
          .product_type = "0x00085800",
          .values_command = kReadMeasuredValuesSen62,
          .value_words = 6,
          .value_fields = {detail::kSen6xPm1, detail::kSen6xPm25,
                           detail::kSen6xPm4, detail::kSen6xPm10,
                           detail::kSen6xRh, detail::kSen6xT},
          .raw_command = kReadRawValuesSen62Sen63c,
          .raw_words = 2,
          .raw_fields = {detail::kSen6xRh, detail::kSen6xT},
          .groups = {.voc_nox = false, .co2 = false},
          .status_errors = Sen6xStatus::kSen62Errors,
          .co2_conditioning = false,
          .firmware = {.sht_heater_measurements = {.major = 6, .minor = 0},
                       .co2_factory_reset = {}},
          .capabilities = {.pm_mass = true,
                           .pm_number = true,
                           .relative_humidity = true,
                           .temperature = true,
                           .voc_index = false,
                           .nox_index = false,
                           .hcho = false,
                           .co2 = false},
      }),
      sen6x_checked_layout({
          .variant = Sen6xVariant::Sen63c,
          .product_type = "0x00085700",
          .values_command = kReadMeasuredValuesSen63c,
          .value_words = 7,
          .value_fields = {detail::kSen6xPm1, detail::kSen6xPm25,
                           detail::kSen6xPm4, detail::kSen6xPm10,
                           detail::kSen6xRh, detail::kSen6xT,
                           detail::kSen6xCo2I16},
          .raw_command = kReadRawValuesSen62Sen63c,
          .raw_words = 2,
          .raw_fields = {detail::kSen6xRh, detail::kSen6xT},
          .groups = {.voc_nox = false, .co2 = true},
          .status_errors = Sen6xStatus::kSen63cErrors,
          .co2_conditioning = true,
          .firmware = {.sht_heater_measurements = {.major = 5, .minor = 0},
                       .co2_factory_reset = {}},
          .capabilities = {.pm_mass = true,
                           .pm_number = true,
                           .relative_humidity = true,
                           .temperature = true,
                           .voc_index = false,
                           .nox_index = false,
                           .hcho = false,
                           .co2 = true},
      }),
      sen6x_checked_layout({
          .variant = Sen6xVariant::Sen65,
          .product_type = "0x00085200",
          .values_command = kReadMeasuredValuesSen65,
          .value_words = 8,
          .value_fields = {detail::kSen6xPm1, detail::kSen6xPm25,
                           detail::kSen6xPm4, detail::kSen6xPm10,
                           detail::kSen6xRh, detail::kSen6xT, detail::kSen6xVoc,
                           detail::kSen6xNox},
          .raw_command = kReadRawValuesSen65Sen68Sen69c,
          .raw_words = 4,
          .raw_fields = {detail::kSen6xRh, detail::kSen6xT,
                         detail::kSen6xVocRaw, detail::kSen6xNoxRaw},
          .groups = {.voc_nox = true, .co2 = false},
          .status_errors = Sen6xStatus::kSen65Errors,
          .co2_conditioning = false,
          .firmware = {.sht_heater_measurements = {.major = 5, .minor = 0},
                       .co2_factory_reset = {}},
          .capabilities = {.pm_mass = true,
                           .pm_number = true,
                           .relative_humidity = true,
                           .temperature = true,
                           .voc_index = true,
                           .nox_index = true,
                           .hcho = false,
                           .co2 = false},
      }),
      sen6x_checked_layout({
          .variant = Sen6xVariant::Sen66,
          .product_type = "0x00085300",
          .values_command = kReadMeasuredValuesSen66,
          .value_words = 9,
          .value_fields = {detail::kSen6xPm1, detail::kSen6xPm25,
                           detail::kSen6xPm4, detail::kSen6xPm10,
                           detail::kSen6xRh, detail::kSen6xT, detail::kSen6xVoc,
                           detail::kSen6xNox, detail::kSen6xCo2U16},
          .raw_command = kReadRawValuesSen66,
          .raw_words = 5,
          .raw_fields = {detail::kSen6xRh, detail::kSen6xT,
                         detail::kSen6xVocRaw, detail::kSen6xNoxRaw,
                         detail::kSen6xCo2Raw},
          .groups = {.voc_nox = true, .co2 = true},
          .status_errors = Sen6xStatus::kSen66Errors,
          .co2_conditioning = false,
          .firmware = {.sht_heater_measurements = {.major = 4, .minor = 0},
                       .co2_factory_reset = {.major = 1, .minor = 2}},
          .capabilities = {.pm_mass = true,
                           .pm_number = true,
                           .relative_humidity = true,
                           .temperature = true,
                           .voc_index = true,
                           .nox_index = true,
                           .hcho = false,
                           .co2 = true},
      }),
      sen6x_checked_layout({
          .variant = Sen6xVariant::Sen68,
          .product_type = "0x00085400",
          .values_command = kReadMeasuredValuesSen68,
          .value_words = 9,
          .value_fields = {detail::kSen6xPm1, detail::kSen6xPm25,
                           detail::kSen6xPm4, detail::kSen6xPm10,
                           detail::kSen6xRh, detail::kSen6xT, detail::kSen6xVoc,
                           detail::kSen6xNox, detail::kSen6xHcho},
          .raw_command = kReadRawValuesSen65Sen68Sen69c,
          .raw_words = 4,
          .raw_fields = {detail::kSen6xRh, detail::kSen6xT,
                         detail::kSen6xVocRaw, detail::kSen6xNoxRaw},
          .groups = {.voc_nox = true, .co2 = false},
          .status_errors = Sen6xStatus::kSen68Errors,
          .co2_conditioning = false,
          .firmware = {.sht_heater_measurements = {.major = 7, .minor = 0},
                       .co2_factory_reset = {}},
          .capabilities = {.pm_mass = true,
                           .pm_number = true,
                           .relative_humidity = true,
                           .temperature = true,
                           .voc_index = true,
                           .nox_index = true,
                           .hcho = true,
                           .co2 = false},
      }),
      sen6x_checked_layout({
          .variant = Sen6xVariant::Sen69c,
          .product_type = "0x00085900",
          .values_command = kReadMeasuredValuesSen69c,
          .value_words = 10,
          .value_fields = {detail::kSen6xPm1, detail::kSen6xPm25,
                           detail::kSen6xPm4, detail::kSen6xPm10,
                           detail::kSen6xRh, detail::kSen6xT, detail::kSen6xVoc,
                           detail::kSen6xNox, detail::kSen6xHcho,
                           detail::kSen6xCo2I16},
          .raw_command = kReadRawValuesSen65Sen68Sen69c,
          .raw_words = 4,
          .raw_fields = {detail::kSen6xRh, detail::kSen6xT,
                         detail::kSen6xVocRaw, detail::kSen6xNoxRaw},
          .groups = {.voc_nox = true, .co2 = true},
          .status_errors = Sen6xStatus::kSen69cErrors,
          .co2_conditioning = true,
          .firmware = {.sht_heater_measurements = {.major = 9, .minor = 0},
                       .co2_factory_reset = {}},
          .capabilities = {.pm_mass = true,
                           .pm_number = true,
                           .relative_humidity = true,
                           .temperature = true,
                           .voc_index = true,
                           .nox_index = true,
                           .hcho = true,
                           .co2 = true},
      }),
  };

  // The descriptor of `variant`, empty for a number outside Sen6xVariant.
  [[nodiscard]] static constexpr std::optional<Sen6xLayout>
  layout(Sen6xVariant variant) noexcept {
    for (const auto &entry : kLayouts)
      if (entry.variant == variant)
        return entry;
    return std::nullopt;
  }

  // What `variant` can fill, all false for a number outside Sen6xVariant.
  [[nodiscard]] static constexpr Sen6xCapabilities
  capabilities(Sen6xVariant variant) noexcept {
    const auto found = layout(variant);
    return found ? found->capabilities : Sen6xCapabilities{};
  }

  // The variant whose product type is exactly `type`, if any. Two forms are
  // published. Datasheet table 43 prints "0x00085700" for the SEN63C, and
  // Sensirion's C and Python drivers list "00085700", for every member alike.
  // One SEN63C with sensor firmware 5.2 sent "00085700" on 2026-12-21 UTC
  // (OpenSensor bench, ESP32-S3). The other five members are not measured.
  // Both forms match for every member, as a whole text and nothing else.
  [[nodiscard]] static constexpr std::optional<Sen6xVariant>
  variant_from_product_type(std::string_view type) noexcept {
    for (const auto &entry : kLayouts)
      if (type == entry.product_type ||
          type == entry.product_type.substr(kProductTypePrefix.size()))
        return entry.variant;
    return std::nullopt;
  }

  // True when `status` holds an error bit `variant` can raise.
  [[nodiscard]] static constexpr bool
  variant_error(Sen6xStatus status, Sen6xVariant variant) noexcept {
    const auto found = layout(variant);
    return found && status.any_error(found->status_errors);
  }

  explicit constexpr Sen6x(const Sen6xIo &io) noexcept : io_(io) {}

  // Finds which member answers at 0x6B. Reads only, touches no
  // configuration, and works in idle and measurement mode (table 27).
  //
  // 1. Get Product Type (0xD002). The write ACK shows that a device answers
  //    at 0x6B, so there is no separate probe. A reply equal to one of the
  //    six strings of table 43, with or without its 0x, names the variant,
  //    see variant_from_product_type(). One write and one read.
  //    A failed read (NACK, short read or CRC error) is tried once more, so
  //    one bus glitch does not cost the variant. A text that matches nothing
  //    is not tried again.
  // 2. Only when both type reads fail or the text matches nothing, Get
  //    Product Name (0xD014). Datasheet version 0.92 (December 2025) added
  //    0xD002, and whether older sensor firmware answers it is not
  //    documented. A name starting with kFamilyNamePrefix gives a family
  //    member whose variant is not known. Any other name gives
  //    UnknownVariant, and a failed name read returns its own error. A name
  //    never names a variant, since the datasheet publishes no product names.
  // 3. For any family member, Get Serial Number (0xD033) and Get Version
  //    (0xD100). Each is left empty in the identity when its read fails,
  //    and neither failure fails identify(). The version opens the firmware
  //    gated commands.
  //
  // A real member whose type reads failed twice comes back with neither
  // `variant` nor `product_type`. The board should then call identify()
  // again, since that member takes only the commands every member lists.
  //
  // On success the driver remembers the result and gates every later
  // command by it (see the top of this file). A family member with no known
  // variant takes only the commands every member lists. Every identify()
  // first forgets the earlier variant and firmware version, so a version
  // read from another sensor never opens a gate. A failed identify() leaves
  // the 1.0.0 calls ungated again.
  //
  // Other devices at 0x6B. The QMI8658A IMU answers at 0x6B when its SA0 pin
  // is low (QMI8658A datasheet rev A, section 1.6), as on the Waveshare
  // ESP32-S3-ePaper-3.97. Each command write here is two bytes, which that
  // IMU takes as register address 0xD0 and one data byte. Its register map
  // (table 19) ends at 0x60 and says nothing about that address, so what
  // such a write does there is not documented. Put a SEN6x on its own bus,
  // or do not call identify() where such a device may sit. A read from a
  // non-Sensirion device almost surely fails its CRC.
  [[nodiscard]] std::expected<Sen6xIdentity, Sen6xError> identify() noexcept {
    identified_ = false;
    variant_ = kNoVariant;
    firmware_.reset();
    Sen6xIdentity identity;
    auto type = product_type();
    if (!type && type.error() != Sen6xError::IoUnset)
      type = product_type();
    if (type) {
      identity.product_type = *type;
      identity.variant = variant_from_product_type(type->view());
    }
    if (!identity.variant) {
      const auto name = product_name();
      if (!name)
        return std::unexpected(name.error());
      identity.product_name = *name;
      if (!name->view().starts_with(kFamilyNamePrefix))
        return std::unexpected(Sen6xError::UnknownVariant);
    }
    identified_ = true;
    variant_ = identity.variant.value_or(kNoVariant);
    if (const auto serial = serial_number(); serial)
      identity.serial_number = *serial;
    if (const auto read = version(); read)
      identity.firmware = *read;
    return identity;
  }

  // For a board that knows its part without identify(). Gates the commands
  // as identify() would. A number outside Sen6xVariant is refused and
  // changes nothing. On success it forgets any earlier firmware version, so
  // call version() after it to open the firmware gated commands.
  [[nodiscard]] std::expected<void, Sen6xError>
  assume_variant(Sen6xVariant variant) noexcept {
    if (!layout(variant))
      return std::unexpected(Sen6xError::OutOfRange);
    identified_ = true;
    variant_ = variant;
    firmware_.reset();
    return {};
  }

  // The variant identify() or assume_variant() found, empty when none did.
  [[nodiscard]] constexpr std::optional<Sen6xVariant> variant() const noexcept {
    if (variant_ == kNoVariant)
      return std::nullopt;
    return variant_;
  }
  // The firmware version the last successful version() read, since the last
  // identify() or assume_variant().
  [[nodiscard]] constexpr std::optional<Sen6xVersion>
  firmware() const noexcept {
    return firmware_;
  }

  // Reads the measured values of the identified variant with its own
  // command and layout. NotSupported when no variant is known.
  [[nodiscard]] std::expected<Sen6xValues, Sen6xError> read_values() noexcept {
    const auto found = known_layout();
    if (!found)
      return std::unexpected(Sen6xError::NotSupported);
    std::array<std::uint16_t, kSen6xMaxValueWords> words{};
    if (const auto got = read_word_list(
            found->values_command,
            std::span<std::uint16_t>(words).first(found->value_words));
        !got)
      return std::unexpected(got.error());
    return decode_values(*found, words);
  }

  // Reads the raw values of the identified variant, 4.8.10 to 4.8.12.
  // Measurement mode. NotSupported when no variant is known.
  [[nodiscard]] std::expected<Sen6xRawValues, Sen6xError>
  read_raw_values() noexcept {
    const auto found = known_layout();
    if (!found)
      return std::unexpected(Sen6xError::NotSupported);
    std::array<std::uint16_t, kSen6xMaxRawWords> words{};
    if (const auto got = read_word_list(
            found->raw_command,
            std::span<std::uint16_t>(words).first(found->raw_words));
        !got)
      return std::unexpected(got.error());
    return decode_raw_values(*found, words);
  }

  // Milliseconds left in the CO2 conditioning window of the last start
  // attempt that reached the bus, 0 outside it, before any start, or for a
  // variant that has no such window.
  [[nodiscard]] constexpr std::uint32_t
  conditioning_left_ms(std::uint32_t now_ms) const noexcept {
    if (!co2_window_applies() || !started_ ||
        restart_allowed(last_start_ms_, now_ms))
      return 0;
    return kCo2ConditioningMs - (now_ms - last_start_ms_);
  }

  // Starts continuous measurement. `now_ms` is a monotonic millisecond clock.
  // On SEN63C, SEN69C or an unknown variant, a start inside
  // kCo2ConditioningMs of the previous start attempt is refused with no bus
  // traffic, because a restart there raises a sticky CO2 error. Every attempt
  // that reaches the bus opens a new window, even a failed one, since the
  // sensor may have taken the command.
  [[nodiscard]] std::expected<void, Sen6xError>
  start_continuous_measurement(std::uint32_t now_ms) noexcept {
    if (!io_ready())
      return std::unexpected(Sen6xError::IoUnset);
    if (conditioning_left_ms(now_ms) != 0)
      return std::unexpected(Sen6xError::RestartTooSoon);
    last_start_ms_ = now_ms;
    started_ = true;
    return send(kStartContinuousMeasurement);
  }

  // Stops measurement and waits the 1400 ms a new start needs.
  [[nodiscard]] std::expected<void, Sen6xError> stop_measurement() noexcept {
    return send(kStopMeasurement);
  }

  // For a warm MCU reboot while the sensor kept its power. The sensor may
  // still be measuring from before the reboot, and no command reports the
  // mode. A power cycle of the sensor rail is the clean way out when the
  // board has one. Otherwise call this. It sends Stop Measurement and waits
  // the 1400 ms of table 29, then treats `now_ms` as a start, because the
  // last real start is unknown and may fall inside the CO2 conditioning
  // window (4.8.1). So on SEN63C, SEN69C and an unknown variant the next
  // start waits kCo2ConditioningMs from `now_ms`.
  //
  // Table 27 lists Stop Measurement for measurement mode only. What it does
  // to a sensor already idle is not documented, so its result is returned
  // as it is and a WriteNack here does not prove the sensor absent. The
  // 1400 ms wait runs even after a WriteNack, because a sensor busy with
  // another command NACKs too and may still need the time.
  [[nodiscard]] std::expected<void, Sen6xError>
  stop_after_warm_reboot(std::uint32_t now_ms) noexcept {
    if (!io_ready())
      return std::unexpected(Sen6xError::IoUnset);
    last_start_ms_ = now_ms;
    started_ = true;
    const auto sent = send(kStopMeasurement);
    if (!sent && sent.error() == Sen6xError::WriteNack)
      io_.delay_ms(io_.context, kStopMeasurement.execution_ms);
    return sent;
  }

  // True when new measured values are ready. False when none are, or when no
  // measurement runs. Reading the values clears the flag.
  [[nodiscard]] std::expected<bool, Sen6xError> data_ready() noexcept {
    const auto words = read_words<1>(kGetDataReady);
    if (!words)
      return std::unexpected(words.error());
    return ((*words)[0] & 0x00FFu) != 0;
  }

  // The SEN63C layout, as in 1.0.0. NotSupported once another variant is
  // identified or the variant is unknown.
  [[nodiscard]] std::expected<Sen63cValues, Sen6xError>
  read_sen63c_values() noexcept {
    if (identified_ && variant_ != Sen6xVariant::Sen63c)
      return std::unexpected(Sen6xError::NotSupported);
    const auto words = read_words<7>(kReadMeasuredValuesSen63c);
    if (!words)
      return std::unexpected(words.error());
    return decode_sen63c(*words);
  }

  [[nodiscard]] std::expected<Sen6xNumberConcentrations, Sen6xError>
  read_number_concentrations() noexcept {
    const auto words = read_words<5>(kReadNumberConcentrations);
    if (!words)
      return std::unexpected(words.error());
    return decode_number_concentrations(*words);
  }

  [[nodiscard]] std::expected<Sen6xStatus, Sen6xError>
  read_device_status() noexcept {
    return read_status(kReadDeviceStatus);
  }

  // Returns the status as it was before clearing every flag.
  [[nodiscard]] std::expected<Sen6xStatus, Sen6xError>
  read_and_clear_device_status() noexcept {
    return read_status(kReadAndClearDeviceStatus);
  }

  [[nodiscard]] std::expected<Sen6xText, Sen6xError> product_name() noexcept {
    return read_text(kGetProductName);
  }
  // The text as the sensor sent it. For a SEN63C that is "00085700" or
  // "0x00085700", see variant_from_product_type().
  [[nodiscard]] std::expected<Sen6xText, Sen6xError> product_type() noexcept {
    return read_text(kGetProductType);
  }
  [[nodiscard]] std::expected<Sen6xText, Sen6xError> serial_number() noexcept {
    return read_text(kGetSerialNumber);
  }

  // Also remembers the version for the firmware gates.
  [[nodiscard]] std::expected<Sen6xVersion, Sen6xError> version() noexcept {
    const auto words = read_words<1>(kGetVersion);
    if (!words)
      return std::unexpected(words.error());
    const Sen6xVersion read{.major =
                                static_cast<std::uint8_t>((*words)[0] >> 8),
                            .minor = static_cast<std::uint8_t>((*words)[0])};
    firmware_ = read;
    return read;
  }

  // Same effect as a power cycle. Idle mode only, waits 1200 ms.
  [[nodiscard]] std::expected<void, Sen6xError> device_reset() noexcept {
    return send(kDeviceReset);
  }

  // Idle mode only. The caller waits kFanCleaningMs before the next start.
  [[nodiscard]] std::expected<void, Sen6xError> start_fan_cleaning() noexcept {
    return send(kStartFanCleaning);
  }

  // Heats the SHT sensor at 200 mW for 1 s, 4.8.24. Idle mode only. Waits 20
  // ms when the variant and firmware are known to be at or above the gate of
  // table 51, otherwise the 1300 ms older firmware needs. The caller waits
  // kShtHeaterSettleMs before the next start.
  [[nodiscard]] std::expected<void, Sen6xError> activate_sht_heater() noexcept {
    return send(heater_gate_met() ? kActivateShtHeater
                                  : kActivateShtHeaterOlderFirmware);
  }

  // Get SHT Heater Measurements, 4.8.25. Idle mode only, after
  // activate_sht_heater(), polled every kShtHeaterPollMs until both values
  // are set. NotSupported unless the variant and a firmware version at or
  // above the gate of table 52 are known.
  [[nodiscard]] std::expected<Sen6xHeaterValues, Sen6xError>
  sht_heater_measurements() noexcept {
    if (!heater_gate_met())
      return std::unexpected(Sen6xError::NotSupported);
    const auto words = read_words<2>(kGetShtHeaterMeasurements);
    if (!words)
      return std::unexpected(words.error());
    return Sen6xHeaterValues{
        .raw = *words,
        .relative_humidity_percent = scaled_i16((*words)[0], 100.0f),
        .temperature_c = scaled_i16((*words)[1], 200.0f),
    };
  }

  // Any mode, datasheet 4.8.14. A slot above 4 is refused with no bus
  // traffic, the sensor would ignore it.
  [[nodiscard]] std::expected<void, Sen6xError>
  set_temperature_offset(const Sen6xTemperatureOffset &offset) noexcept {
    if (offset.slot >= kTemperatureOffsetSlots)
      return std::unexpected(Sen6xError::OutOfRange);
    return send_words(kSetTemperatureOffset,
                      std::array<std::uint16_t, 4>{
                          std::bit_cast<std::uint16_t>(offset.offset_x200),
                          std::bit_cast<std::uint16_t>(offset.slope_x10000),
                          offset.time_constant_s, offset.slot});
  }

  // Erases the CO2 sensor configuration and its FRC and ASC history, and on
  // SEN63C and SEN69C restarts the bypass phase, 4.8.33. Persistent. Idle
  // mode only, waits 1400 ms. Needs a known variant of the CO2 group, and on
  // SEN66 a known firmware of 1.2 or later (table 60). Refused inside the
  // CO2 conditioning window, 4.8.1.
  [[nodiscard]] std::expected<void, Sen6xError>
  perform_co2_factory_reset(std::uint32_t now_ms) noexcept {
    const auto found = known_layout();
    if (!found || !found->groups.co2 ||
        !firmware_at_least(found->firmware.co2_factory_reset))
      return std::unexpected(Sen6xError::NotSupported);
    if (!io_ready())
      return std::unexpected(Sen6xError::IoUnset);
    if (conditioning_left_ms(now_ms) != 0)
      return std::unexpected(Sen6xError::ConditioningWindow);
    return send(kPerformCo2FactoryReset);
  }

  // CO2 automatic self calibration on or off. Idle mode only and volatile,
  // the sensor turns it back on after a reset, datasheet 4.8.35. In the field
  // it must stay on. Inside the CO2 conditioning window of the last start it
  // is refused with no bus traffic, datasheet 4.8.1. `now_ms` is the clock
  // start_continuous_measurement() takes. CO2 group only once identified.
  [[nodiscard]] std::expected<void, Sen6xError>
  set_co2_auto_calibration(bool enabled, std::uint32_t now_ms) noexcept {
    if (!co2_group_allowed())
      return std::unexpected(Sen6xError::NotSupported);
    if (!io_ready())
      return std::unexpected(Sen6xError::IoUnset);
    if (conditioning_left_ms(now_ms) != 0)
      return std::unexpected(Sen6xError::ConditioningWindow);
    return send_words(kSetCo2AutoCalibration,
                      std::array<std::uint16_t, 1>{
                          static_cast<std::uint16_t>(enabled ? 1 : 0)});
  }

  // Altitude in metres for the CO2 pressure compensation, 0 to 3000. Idle
  // mode only and volatile, a reset puts back 0, datasheet 4.8.39. CO2 group
  // only once identified.
  [[nodiscard]] std::expected<void, Sen6xError>
  set_sensor_altitude(std::uint16_t metres) noexcept {
    if (!co2_group_allowed())
      return std::unexpected(Sen6xError::NotSupported);
    if (metres > kMaxAltitudeM)
      return std::unexpected(Sen6xError::OutOfRange);
    return send_words(kSetSensorAltitude, std::array<std::uint16_t, 1>{metres});
  }

  // The bytes of a write with data, the command then each word MSB first
  // with its CRC, datasheet 4.7.
  template <std::size_t N>
  [[nodiscard]] static constexpr std::array<std::uint8_t, 2 + N * 3>
  encode_write(std::uint16_t command,
               const std::array<std::uint16_t, N> &words) noexcept {
    std::array<std::uint8_t, 2 + N * 3> bytes{};
    bytes[0] = static_cast<std::uint8_t>(command >> 8);
    bytes[1] = static_cast<std::uint8_t>(command & 0xFFu);
    for (std::size_t i = 0; i < N; ++i) {
      const std::array<std::uint8_t, 2> word{
          static_cast<std::uint8_t>(words[i] >> 8),
          static_cast<std::uint8_t>(words[i] & 0xFFu)};
      bytes[2 + i * 3] = word[0];
      bytes[3 + i * 3] = word[1];
      bytes[4 + i * 3] = sen6x_crc8(word);
    }
    return bytes;
  }

  // Unsigned subtraction keeps this right across one clock wrap.
  [[nodiscard]] static constexpr bool
  restart_allowed(std::uint32_t start_ms, std::uint32_t now_ms) noexcept {
    return now_ms - start_ms >= kCo2ConditioningMs;
  }

  // One received word, its MSB, LSB and CRC.
  [[nodiscard]] static constexpr std::expected<std::uint16_t, Sen6xError>
  decode_word(std::span<const std::uint8_t, 3> bytes) noexcept {
    const std::array<std::uint8_t, 2> data{bytes[0], bytes[1]};
    if (sen6x_crc8(data) != bytes[2])
      return std::unexpected(Sen6xError::Crc);
    return static_cast<std::uint16_t>((bytes[0] << 8) | bytes[1]);
  }

  template <std::size_t N>
  [[nodiscard]] static constexpr std::expected<std::array<std::uint16_t, N>,
                                               Sen6xError>
  decode_words(std::span<const std::uint8_t, N * 3> bytes) noexcept {
    std::array<std::uint16_t, N> words{};
    for (std::size_t i = 0; i < N; ++i) {
      const auto word = decode_word(
          std::span<const std::uint8_t, 3>(bytes.subspan(i * 3, 3)));
      if (!word)
        return std::unexpected(word.error());
      words[i] = *word;
    }
    return words;
  }

  [[nodiscard]] static constexpr Sen63cValues
  decode_sen63c(const std::array<std::uint16_t, 7> &words) noexcept {
    return Sen63cValues{
        .raw = words,
        .pm1_ug_m3 = pm_mass(words[0]),
        .pm25_ug_m3 = pm_mass(words[1]),
        .pm4_ug_m3 = pm_mass(words[2]),
        .pm10_ug_m3 = pm_mass(words[3]),
        .relative_humidity_percent = scaled_i16(words[4], 100.0f),
        .temperature_c = scaled_i16(words[5], 200.0f),
        .co2_ppm = words[6] == kUnknownI16
                       ? std::nullopt
                       : std::optional<std::int16_t>(
                             std::bit_cast<std::int16_t>(words[6])),
    };
  }

  [[nodiscard]] static constexpr Sen6xNumberConcentrations
  decode_number_concentrations(
      const std::array<std::uint16_t, 5> &words) noexcept {
    return Sen6xNumberConcentrations{
        .raw = words,
        .pm0p5_per_cm3 = pm_mass(words[0]),
        .pm1_per_cm3 = pm_mass(words[1]),
        .pm2p5_per_cm3 = pm_mass(words[2]),
        .pm4_per_cm3 = pm_mass(words[3]),
        .pm10_per_cm3 = pm_mass(words[4]),
    };
  }

  // The value of one word under its field, empty on the field's sentinel.
  [[nodiscard]] static constexpr std::optional<std::int32_t>
  field_value(const Sen6xField &field, std::uint16_t word) noexcept {
    if (word == field.sentinel)
      return std::nullopt;
    if (field.is_signed)
      return static_cast<std::int32_t>(std::bit_cast<std::int16_t>(word));
    return static_cast<std::int32_t>(word);
  }

  // Decodes a measured values reply of any variant by its field list. Only
  // the first `layout.value_words` of `words` are read.
  [[nodiscard]] static constexpr Sen6xValues decode_values(
      const Sen6xLayout &layout,
      const std::array<std::uint16_t, kSen6xMaxValueWords> &words) noexcept {
    Sen6xValues values;
    values.variant = layout.variant;
    values.words = layout.value_words;
    for (std::size_t i = 0; i < layout.value_words && i < words.size(); ++i) {
      values.raw[i] = words[i];
      const Sen6xField &field = layout.value_fields[i];
      const auto value = field_value(field, words[i]);
      if (!value)
        continue;
      const float scaled =
          static_cast<float>(*value) / static_cast<float>(field.divisor);
      switch (field.quantity) {
      case Sen6xQuantity::Pm1:
        values.pm1_ug_m3 = scaled;
        break;
      case Sen6xQuantity::Pm25:
        values.pm25_ug_m3 = scaled;
        break;
      case Sen6xQuantity::Pm4:
        values.pm4_ug_m3 = scaled;
        break;
      case Sen6xQuantity::Pm10:
        values.pm10_ug_m3 = scaled;
        break;
      case Sen6xQuantity::RelativeHumidity:
        values.relative_humidity_percent = scaled;
        break;
      case Sen6xQuantity::Temperature:
        values.temperature_c = scaled;
        break;
      case Sen6xQuantity::VocIndex:
        values.voc_index = scaled;
        break;
      case Sen6xQuantity::NoxIndex:
        values.nox_index = scaled;
        break;
      case Sen6xQuantity::Hcho:
        values.hcho_ppb = scaled;
        break;
      case Sen6xQuantity::Co2:
        values.co2_ppm = *value;
        break;
      case Sen6xQuantity::VocRaw:
      case Sen6xQuantity::NoxRaw:
      case Sen6xQuantity::Co2Raw:
        break; // never in a measured layout, sen6x_checked_layout()
      }
    }
    return values;
  }

  // Decodes a raw values reply of any variant by its field list. Only the
  // first `layout.raw_words` of `words` are read.
  [[nodiscard]] static constexpr Sen6xRawValues decode_raw_values(
      const Sen6xLayout &layout,
      const std::array<std::uint16_t, kSen6xMaxRawWords> &words) noexcept {
    Sen6xRawValues values;
    values.variant = layout.variant;
    values.words = layout.raw_words;
    for (std::size_t i = 0; i < layout.raw_words && i < words.size(); ++i) {
      values.raw[i] = words[i];
      const Sen6xField &field = layout.raw_fields[i];
      const auto value = field_value(field, words[i]);
      if (!value)
        continue;
      const float scaled =
          static_cast<float>(*value) / static_cast<float>(field.divisor);
      switch (field.quantity) {
      case Sen6xQuantity::RelativeHumidity:
        values.relative_humidity_percent = scaled;
        break;
      case Sen6xQuantity::Temperature:
        values.temperature_c = scaled;
        break;
      case Sen6xQuantity::VocRaw:
        values.voc_ticks = words[i];
        break;
      case Sen6xQuantity::NoxRaw:
        values.nox_ticks = words[i];
        break;
      case Sen6xQuantity::Co2Raw:
        values.co2_ppm = words[i];
        break;
      default:
        break; // never in a raw layout, sen6x_checked_layout()
      }
    }
    return values;
  }

  // The number of words in the measured values reply of `variant`. A number
  // outside Sen6xVariant stops the build.
  [[nodiscard]] static consteval std::size_t value_words(Sen6xVariant variant) {
    const auto found = layout(variant);
    if (!found)
      detail::sen6x_layout_word_count_out_of_range();
    return found->value_words;
  }

  // Decodes the reply of one variant known at build time. The array must
  // have exactly that variant's word count, so passing a SEN63C reply to the
  // SEN66 decode does not compile.
  template <Sen6xVariant V>
  [[nodiscard]] static constexpr Sen6xValues decode_measured(
      const std::array<std::uint16_t, value_words(V)> &words) noexcept {
    std::array<std::uint16_t, kSen6xMaxValueWords> padded{};
    for (std::size_t i = 0; i < words.size(); ++i)
      padded[i] = words[i];
    return decode_values(*layout(V), padded);
  }

  // 16 words carry 32 characters, two per word, MSB first. The string ends
  // at the first NUL or after 32 characters.
  [[nodiscard]] static constexpr std::expected<Sen6xText, Sen6xError>
  decode_text(const std::array<std::uint16_t, 16> &words) noexcept {
    Sen6xText text;
    for (const std::uint16_t word : words) {
      for (const auto byte : {static_cast<std::uint8_t>(word >> 8),
                              static_cast<std::uint8_t>(word)}) {
        if (byte == 0)
          return text;
        if (byte < 0x20 || byte > 0x7E)
          return std::unexpected(Sen6xError::BadText);
        text.chars[text.size++] = static_cast<char>(byte);
      }
    }
    return text;
  }

private:
  // Value / 10 for the uint16 PM and number concentration words.
  [[nodiscard]] static constexpr std::optional<float>
  pm_mass(std::uint16_t word) noexcept {
    if (word == kUnknownU16)
      return std::nullopt;
    return static_cast<float>(word) / 10.0f;
  }

  [[nodiscard]] static constexpr std::optional<float>
  scaled_i16(std::uint16_t word, float scale) noexcept {
    if (word == kUnknownI16)
      return std::nullopt;
    return static_cast<float>(std::bit_cast<std::int16_t>(word)) / scale;
  }

  [[nodiscard]] constexpr bool io_ready() const noexcept {
    return io_.write != nullptr && io_.read != nullptr &&
           io_.delay_ms != nullptr;
  }

  [[nodiscard]] constexpr std::optional<Sen6xLayout>
  known_layout() const noexcept {
    if (variant_ == kNoVariant)
      return std::nullopt;
    return layout(variant_);
  }

  // SEN63C, SEN69C, or a sensor whose variant is not known.
  [[nodiscard]] constexpr bool co2_window_applies() const noexcept {
    const auto found = known_layout();
    return !found || found->co2_conditioning;
  }

  // Before any identification the 1.0.0 CO2 calls stay ungated.
  [[nodiscard]] constexpr bool co2_group_allowed() const noexcept {
    if (!identified_)
      return true;
    const auto found = known_layout();
    return found && found->groups.co2;
  }

  // {0, 0} needs no version read. Any other gate needs a known version.
  [[nodiscard]] constexpr bool
  firmware_at_least(Sen6xVersion gate) const noexcept {
    if (gate == Sen6xVersion{})
      return true;
    return firmware_ && *firmware_ >= gate;
  }

  [[nodiscard]] constexpr bool heater_gate_met() const noexcept {
    const auto found = known_layout();
    return found && firmware_ &&
           *firmware_ >= found->firmware.sht_heater_measurements;
  }

  // Writes the command and waits its execution time.
  [[nodiscard]] std::expected<void, Sen6xError>
  send(Sen6xCommand command) noexcept {
    if (!io_ready())
      return std::unexpected(Sen6xError::IoUnset);
    const std::array<std::uint8_t, 2> bytes{
        static_cast<std::uint8_t>(command.id >> 8),
        static_cast<std::uint8_t>(command.id & 0xFFu)};
    if (!io_.write(io_.context, kAddress, bytes))
      return std::unexpected(Sen6xError::WriteNack);
    io_.delay_ms(io_.context, command.execution_ms);
    return {};
  }

  // Writes the command with N data words and waits its execution time.
  template <std::size_t N>
  [[nodiscard]] std::expected<void, Sen6xError>
  send_words(Sen6xCommand command,
             const std::array<std::uint16_t, N> &words) noexcept {
    if (!io_ready())
      return std::unexpected(Sen6xError::IoUnset);
    const auto bytes = encode_write(command.id, words);
    if (!io_.write(io_.context, kAddress, bytes))
      return std::unexpected(Sen6xError::WriteNack);
    io_.delay_ms(io_.context, command.execution_ms);
    return {};
  }

  // Writes the command, waits its execution time, reads N words.
  template <std::size_t N>
  [[nodiscard]] std::expected<std::array<std::uint16_t, N>, Sen6xError>
  read_words(Sen6xCommand command) noexcept {
    if (const auto sent = send(command); !sent)
      return std::unexpected(sent.error());
    std::array<std::uint8_t, N * 3> bytes{};
    if (!io_.read(io_.context, kAddress, bytes))
      return std::unexpected(Sen6xError::ReadNack);
    return decode_words<N>(std::span<const std::uint8_t, N * 3>(bytes));
  }

  // Writes the command, waits its execution time, reads out.size() words,
  // at most kSen6xMaxValueWords.
  [[nodiscard]] std::expected<void, Sen6xError>
  read_word_list(Sen6xCommand command, std::span<std::uint16_t> out) noexcept {
    if (out.size() > kSen6xMaxValueWords)
      return std::unexpected(Sen6xError::OutOfRange);
    if (const auto sent = send(command); !sent)
      return std::unexpected(sent.error());
    std::array<std::uint8_t, kSen6xMaxValueWords * 3> buffer{};
    const auto bytes = std::span<std::uint8_t>(buffer).first(out.size() * 3);
    if (!io_.read(io_.context, kAddress, bytes))
      return std::unexpected(Sen6xError::ReadNack);
    for (std::size_t i = 0; i < out.size(); ++i) {
      const auto word = decode_word(
          std::span<const std::uint8_t, 3>(bytes.subspan(i * 3, 3)));
      if (!word)
        return std::unexpected(word.error());
      out[i] = *word;
    }
    return {};
  }

  [[nodiscard]] std::expected<Sen6xStatus, Sen6xError>
  read_status(Sen6xCommand command) noexcept {
    const auto words = read_words<2>(command);
    if (!words)
      return std::unexpected(words.error());
    return Sen6xStatus{.raw = (static_cast<std::uint32_t>((*words)[0]) << 16) |
                              (*words)[1]};
  }

  [[nodiscard]] std::expected<Sen6xText, Sen6xError>
  read_text(Sen6xCommand command) noexcept {
    const auto words = read_words<16>(command);
    if (!words)
      return std::unexpected(words.error());
    return decode_text(*words);
  }

  // Sen6xVariant has no 0, so 0 marks a variant that is not known.
  static constexpr Sen6xVariant kNoVariant{};

  Sen6xIo io_;
  // The last start attempt that reached the bus, meaningful only while
  // started_ is true. This and variant_ are plain value-initialized fields
  // rather than std::optional, because GCC 16 at -O3 with ASan reports
  // -Wmaybe-uninitialized for the payload of an empty optional member read
  // behind its has_value() check.
  std::uint32_t last_start_ms_ = 0;
  bool started_ = false;
  // True after a successful identify() or assume_variant(). With variant_
  // at kNoVariant it means a family member of unknown variant.
  bool identified_ = false;
  Sen6xVariant variant_ = kNoVariant;
  std::optional<Sen6xVersion> firmware_;
};

// kLayouts runs in Sen6xVariant order from 1, so the enum and the table
// cannot drift apart. Each product type appears once and is "0x" and 8
// characters, which variant_from_product_type() relies on.
static_assert([] {
  for (std::size_t i = 0; i < Sen6x::kLayouts.size(); ++i) {
    const auto &entry = Sen6x::kLayouts[i];
    if (std::to_underlying(entry.variant) != i + 1 ||
        entry.product_type.size() != Sen6x::kProductTypePrefix.size() + 8 ||
        !entry.product_type.starts_with(Sen6x::kProductTypePrefix))
      return false;
    for (std::size_t j = 0; j < i; ++j)
      if (Sen6x::kLayouts[j].product_type == entry.product_type)
        return false;
  }
  return true;
}());

} // namespace embedded_sensor_codecs
