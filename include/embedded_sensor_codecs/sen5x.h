#pragma once

// Sensirion SEN5x environmental sensor node (SEN50, SEN54, SEN55) over I2C,
// header only and bus agnostic. Written from these Sensirion documents. No
// Sensirion driver code is copied.
//
//  - Datasheet SEN5x, version 2, March 2022 (the "datasheet"), sections 1 to
//    6 and tables 1 to 12.
//  - Application note "Read Mass and Number Concentrations" (the "PM note"),
//    command 0x0413. The one page shows no date or version. The SEN55
//    product page lists it as 11/2022, and the PDF metadata says 2022-02-23.
//  - Application note "How to read RH/T, VOC, and NOx raw signals" (the "raw
//    note"), command 0x03D2. The one page shows no date. The file name says
//    v2 D1, the SEN55 product page lists it as 03/2023, and the PDF metadata
//    says 2023-06-28.
//  - The command comments of Sensirion's embedded-i2c-sen5x driver,
//    sen5x_i2c.h and sen5x_i2c.c at commit 890335056283 (2025-11-05) (the
//    "Sensirion driver"). Read for facts only, the member list of each
//    command, the unknown values and the waits.
//
// Interface (datasheet 6). Address 0x69, standard mode up to 100 kbit/s, no
// clock stretching. The SEL pin must be pulled to GND before or when the
// sensor powers up. That wiring is the caller's. The SPS30 uses the same
// address, so a bus holds one SEN5x or one SPS30, never both. See
// sensirion_0x69.h for telling them apart.
//
// Framing (datasheet 6, Checksum Calculation). A command is a 16-bit id sent
// MSB first with no CRC. Every data word is two bytes, MSB first, followed by
// a CRC-8 (sensirion_crc.h). The controller writes the command, waits the
// execution time, then reads N words of 3 bytes.
//
// Members (datasheet 1, table 1). All three share one measured values layout,
// so one decode serves them. Each member has a descriptor, kSen5xDescriptors.
// Every command carries the members that list it, and the driver sends a
// command only to a member that lists it. Any other call returns NotSupported
// with no bus traffic, because no source says how a SEN5x reacts to a command
// it does not have. A quantity a member does not measure is left empty by the
// decode, whatever word the sensor sent for it.
//
// Firmware gating. The PM note says 0x0413 is "Available in: >0.7". The
// datasheet gives no other command a firmware. The driver keeps the version
// that firmware_version() or identify() read, and sends 0x0413 only when
// that version is above 0.7. Without a stored version it returns
// NotSupported with no bus traffic, as Sen6x does for its firmware gated
// commands. A driver built with a member and never identified must call
// firmware_version() first. Every identify() first forgets the stored
// version, so a version read from another sensor never opens the gate.
//
// Unknown member. A product name of the published form "SEN5x" (6.1.14) that
// is none of SEN50, SEN54 and SEN55 is a SEN5x of unknown member. identify()
// reports the family with no variant and never maps the name to a member. An
// unknown member, and a driver before identify(), get only the commands and
// quantities every member has.
//
// Where the Sensirion driver and the datasheet differ.
//  - Unknown int16 words of 0x03C4. The datasheet says 0xFFFF, the Sensirion
//    driver header (sen5x_i2c.h, sen5x_read_measured_values) says 0x7FFF.
//    The decode takes both, see kMeasuredFormat.
//  - Waits. The datasheet gives under 20 ms for 0xD014 and 0xD033 and under
//    100 ms for 0xD304. The Sensirion driver waits 50, 50 and 200 ms. A
//    longer wait meets both, so this driver waits the longer one.
//  - 0xD100. The datasheet gives byte 0 as the firmware version and byte 1
//    as reserved. The Sensirion driver reads byte 1 as the minor version and
//    reads three more words. This driver reads the one word both describe.
//  - 0xD210. The datasheet has a write only clear. The Sensirion driver reads
//    the status back after it. This driver only writes.
//
// Not implemented. The temperature compensation (0x60B2), warm start
// (0x60C6), VOC tuning (0x60D0), RH/T acceleration (0x60F7) and VOC state
// (0x6181) commands, SEN54 and SEN55 only, and the NOx tuning (0x60E1), SEN55
// only, per the Sensirion driver. They change configuration, and no consumer
// needs them yet.

#include "embedded_sensor_codecs/sensirion_crc.h"
#include "embedded_sensor_codecs/version.h"

#include <array>
#include <bit>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string_view>
#include <utility>

namespace embedded_sensor_codecs {

// One callback call is one whole I2C transaction to a 7-bit address. `write`
// sends `data` after the address header and `read` fills all of `data`. Both
// return false on any NACK or bus error, and `read` also returns false when
// it got fewer bytes than asked. `delay_ms` blocks the calling task. The same
// layout as Sps30Io and Sen6xIo.
struct Sen5xIo {
  void *context = nullptr;
  bool (*write)(void *context, std::uint8_t address,
                std::span<const std::uint8_t> data) = nullptr;
  bool (*read)(void *context, std::uint8_t address,
               std::span<std::uint8_t> data) = nullptr;
  void (*delay_ms)(void *context, std::uint32_t milliseconds) = nullptr;
};

// Why a SEN5x call failed. Success is the value side of std::expected.
enum class [[nodiscard]] Sen5xError : std::uint8_t {
  IoUnset = 1,   // a callback is missing, no bus traffic at all
  WriteNack = 2, // the command write failed, sensor busy or absent
  ReadNack = 3,  // the response read failed or came back short
  Crc = 4,       // a received word failed its CRC-8
  BadText = 5,   // a string reply holds a byte outside printable ASCII
  // The product name read cleanly but is not of the SEN5x form, so this is
  // no SEN5x.
  UnknownProduct = 6,
  // The member does not list this command, the member is unknown and not
  // every member lists it, or the command needs a firmware version above
  // the stored one or none is stored. Nothing was sent.
  NotSupported = 7,
};

[[nodiscard]] constexpr const char *
sen5x_error_name(Sen5xError error) noexcept {
  switch (error) {
  case Sen5xError::IoUnset:
    return "io-unset";
  case Sen5xError::WriteNack:
    return "write-nack";
  case Sen5xError::ReadNack:
    return "read-nack";
  case Sen5xError::Crc:
    return "crc";
  case Sen5xError::BadText:
    return "bad-text";
  case Sen5xError::UnknownProduct:
    return "unknown-product";
  case Sen5xError::NotSupported:
    return "not-supported";
  }
  return "unknown";
}

// The members of datasheet table 1. The numbers are stored by consumers and
// never change. 0 is never used. An unknown member is an empty
// std::optional<Sen5xVariant>, never a guessed value.
enum class Sen5xVariant : std::uint8_t {
  Sen50 = 1,
  Sen54 = 2,
  Sen55 = 3,
};

// Which quantities a member fills, from datasheet table 1 and figure 5.
struct Sen5xCapabilities {
  bool pm_mass = false;   // PM1, PM2.5, PM4, PM10 in ug/m3
  bool pm_number = false; // PM0.5 to PM10 in #/cm3, PM note, firmware > 0.7
  bool typical_particle_size = false; // PM note, firmware > 0.7
  bool relative_humidity = false;
  bool temperature = false;
  bool voc_index = false;
  bool nox_index = false;
  // Start Measurement in RHT/Gas-Only Measurement Mode, 0x0037, figure 5.
  bool rht_gas_only_mode = false;

  constexpr bool operator==(const Sen5xCapabilities &) const = default;
};

// The members that list a command. Bit n is the member whose variant number
// is n, so bit 0 is never set.
using Sen5xMembers = std::uint8_t;
inline constexpr Sen5xMembers kSen5xAllMembers = 0b1110;
// SEN54 and SEN55, the members with RH, T and gas sensors.
inline constexpr Sen5xMembers kSen5xGasMembers = 0b1100;

// The firmware version word, 0xD100. Datasheet 6.1.16 names byte 0 the
// firmware version and byte 1 reserved. The Sensirion driver reads byte 1 as
// the minor version, so it is kept here under that name. Compares major
// first, then minor.
struct Sen5xVersion {
  std::uint8_t major = 0;
  std::uint8_t minor = 0;

  constexpr auto operator<=>(const Sen5xVersion &) const = default;
};

// One command, its execution time in milliseconds, the members that list it
// and the lowest firmware version that has it. {0, 0} means no gate.
struct Sen5xCommand {
  std::uint16_t id = 0;
  std::uint16_t execution_ms = 0;
  Sen5xMembers members = kSen5xAllMembers;
  Sen5xVersion min_firmware{};
};

// One member. `bit` is its bit in Sen5xMembers.
struct Sen5xDescriptor {
  Sen5xVariant variant{};
  std::string_view product_name;
  Sen5xMembers bit = 0;
  Sen5xCapabilities capabilities;
};

// Datasheet table 1, figure 1, figure 5 and 6.1.14.
inline constexpr std::array<Sen5xDescriptor, 3> kSen5xDescriptors{{
    {.variant = Sen5xVariant::Sen50,
     .product_name = "SEN50",
     .bit = 0b0010,
     .capabilities = {.pm_mass = true,
                      .pm_number = true,
                      .typical_particle_size = true}},
    {.variant = Sen5xVariant::Sen54,
     .product_name = "SEN54",
     .bit = 0b0100,
     .capabilities = {.pm_mass = true,
                      .pm_number = true,
                      .typical_particle_size = true,
                      .relative_humidity = true,
                      .temperature = true,
                      .voc_index = true,
                      .rht_gas_only_mode = true}},
    {.variant = Sen5xVariant::Sen55,
     .product_name = "SEN55",
     .bit = 0b1000,
     .capabilities = {.pm_mass = true,
                      .pm_number = true,
                      .typical_particle_size = true,
                      .relative_humidity = true,
                      .temperature = true,
                      .voc_index = true,
                      .nox_index = true,
                      .rht_gas_only_mode = true}},
}};

namespace detail {
// True when each descriptor's bit is 1 << its variant number, the rule
// Sen5xMembers and sen5x_supports() rely on, when no variant appears twice
// and when kSen5xAllMembers is exactly the union of the bits.
template <std::size_t N>
[[nodiscard]] constexpr bool
sen5x_descriptors_consistent(const std::array<Sen5xDescriptor, N> &table,
                             Sen5xMembers all_members) noexcept {
  Sen5xMembers seen = 0;
  for (std::size_t i = 0; i < N; ++i) {
    const auto number = std::to_underlying(table[i].variant);
    if (number < 1 || number > 7 || table[i].bit != (1u << number))
      return false;
    for (std::size_t j = 0; j < i; ++j)
      if (table[j].variant == table[i].variant)
        return false;
    seen = static_cast<Sen5xMembers>(seen | table[i].bit);
  }
  return seen == all_members;
}
} // namespace detail

static_assert(detail::sen5x_descriptors_consistent(kSen5xDescriptors,
                                                   kSen5xAllMembers),
              "sen5x_descriptor_table_inconsistent");

// What every member has, for an unknown member.
inline constexpr Sen5xCapabilities kSen5xFamilyCapabilities{
    .pm_mass = true, .pm_number = true, .typical_particle_size = true};

// The descriptor of a member, empty for a value outside the enum.
[[nodiscard]] constexpr std::optional<Sen5xDescriptor>
sen5x_descriptor(Sen5xVariant variant) noexcept {
  for (const auto &descriptor : kSen5xDescriptors) {
    if (descriptor.variant == variant)
      return descriptor;
  }
  return std::nullopt;
}

// The product name each member reports, datasheet 6.1.14.
[[nodiscard]] constexpr std::string_view
sen5x_variant_name(Sen5xVariant variant) noexcept {
  const auto descriptor = sen5x_descriptor(variant);
  return descriptor ? descriptor->product_name : std::string_view("unknown");
}

// What a member fills. An empty member, or a value outside the enum, gets
// what every member has.
[[nodiscard]] constexpr Sen5xCapabilities
sen5x_capabilities(std::optional<Sen5xVariant> member) noexcept {
  const auto descriptor = member ? sen5x_descriptor(*member) : std::nullopt;
  return descriptor ? descriptor->capabilities : kSen5xFamilyCapabilities;
}

// True when the member lists the command. An empty member only gets the
// commands every member lists.
[[nodiscard]] constexpr bool
sen5x_supports(Sen5xCommand command,
               std::optional<Sen5xVariant> member) noexcept {
  const auto descriptor = member ? sen5x_descriptor(*member) : std::nullopt;
  if (!descriptor)
    return command.members == kSen5xAllMembers;
  return (command.members & descriptor->bit) != 0;
}

// How one received word decodes. `unknown` holds the words that mean no
// value. Both entries are the same when the sources give one.
struct Sen5xWordFormat {
  bool is_signed = false;
  float scale = 1.0f;
  std::array<std::uint16_t, 2> unknown{0xFFFF, 0xFFFF};
};

// A word scaled per its format, empty when it is an unknown word.
[[nodiscard]] constexpr std::optional<float>
sen5x_scaled(std::uint16_t word, const Sen5xWordFormat &format) noexcept {
  if (word == format.unknown[0] || word == format.unknown[1])
    return std::nullopt;
  if (format.is_signed)
    return static_cast<float>(std::bit_cast<std::int16_t>(word)) / format.scale;
  return static_cast<float>(word) / format.scale;
}

// Measured values, 0x03C4, datasheet 6.1.5. Raw words are kept in datasheet
// order (PM1, PM2.5, PM4, PM10, RH, T, VOC, NOx) for provenance. A field is
// empty when the member does not measure it, or when the word is one of the
// unknown words of Sen5x::kMeasuredFormat.
struct Sen5xValues {
  std::array<std::uint16_t, 8> raw{};
  std::optional<float> pm1_ug_m3;
  std::optional<float> pm25_ug_m3;
  std::optional<float> pm4_ug_m3;
  std::optional<float> pm10_ug_m3;
  std::optional<float> relative_humidity_percent; // SEN54, SEN55
  std::optional<float> temperature_c;             // SEN54, SEN55
  std::optional<float> voc_index;                 // SEN54, SEN55, 1 to 500
  std::optional<float> nox_index;                 // SEN55 only, 1 to 500
};

// Measured PM values, 0x0413, PM note. Mass and number concentrations and the
// typical particle size, see Sen5x::kPmFormat.
struct Sen5xPmValues {
  std::array<std::uint16_t, 10> raw{};
  std::optional<float> pm1_ug_m3;
  std::optional<float> pm25_ug_m3;
  std::optional<float> pm4_ug_m3;
  std::optional<float> pm10_ug_m3;
  std::optional<float> pm0p5_per_cm3;
  std::optional<float> pm1_per_cm3;
  std::optional<float> pm2p5_per_cm3;
  std::optional<float> pm4_per_cm3;
  std::optional<float> pm10_per_cm3;
  std::optional<float> typical_particle_size_um;
};

// Measured raw values, 0x03D2, raw note. The raw note gives no
// specification for these at module level and no unit for the VOC and NOx
// words. See Sen5x::kRawFormat for the unknown words.
struct Sen5xRawValues {
  std::array<std::uint16_t, 4> raw{};
  std::optional<float> relative_humidity_percent; // SEN54, SEN55
  std::optional<float> temperature_c;             // SEN54, SEN55
  std::optional<std::uint16_t> voc_raw;           // SEN54, SEN55
  std::optional<std::uint16_t> nox_raw;           // SEN55 only
};

// Device status register, datasheet 5.4. Every other bit is reserved, can
// read 0 or 1 and must be ignored, so the accessors test only these.
struct Sen5xStatus {
  std::uint32_t raw = 0;

  // Fan speed out of range twice in a row. Not checked in the first 3 s
  // after a start or during fan cleaning. Clears itself.
  static constexpr std::uint32_t kFanSpeedWarning = 1u << 21;
  // Information, the automatic fan cleaning runs.
  static constexpr std::uint32_t kFanCleaning = 1u << 19;
  // Gas sensor error, VOC and NOx. SEN54 and SEN55.
  static constexpr std::uint32_t kGasError = 1u << 7;
  // Internal RHT communication error. SEN54 and SEN55.
  static constexpr std::uint32_t kRhtError = 1u << 6;
  // Laser current out of range. Unlike the SPS30, it does not clear itself
  // once the current is back within limits.
  static constexpr std::uint32_t kLaserError = 1u << 5;
  // Fan switched on but 0 RPM twice in a row. Does not clear itself.
  static constexpr std::uint32_t kFanError = 1u << 4;
  static constexpr std::uint32_t kErrors =
      kGasError | kRhtError | kLaserError | kFanError;
  static constexpr std::uint32_t kDefined =
      kFanSpeedWarning | kFanCleaning | kErrors;

  [[nodiscard]] constexpr bool fan_speed_warning() const noexcept {
    return (raw & kFanSpeedWarning) != 0;
  }
  [[nodiscard]] constexpr bool fan_cleaning() const noexcept {
    return (raw & kFanCleaning) != 0;
  }
  [[nodiscard]] constexpr bool gas_error() const noexcept {
    return (raw & kGasError) != 0;
  }
  [[nodiscard]] constexpr bool rht_error() const noexcept {
    return (raw & kRhtError) != 0;
  }
  [[nodiscard]] constexpr bool laser_error() const noexcept {
    return (raw & kLaserError) != 0;
  }
  [[nodiscard]] constexpr bool fan_error() const noexcept {
    return (raw & kFanError) != 0;
  }
  // True when any of the four error bits is set.
  [[nodiscard]] constexpr bool error() const noexcept {
    return (raw & kErrors) != 0;
  }
};

// A string reply (product name or serial number), up to 32 printable ASCII
// characters. `chars` is always NUL terminated.
struct Sen5xText {
  std::array<char, 33> chars{};
  std::size_t size = 0;
  [[nodiscard]] constexpr std::string_view view() const noexcept {
    return {chars.data(), size};
  }
  [[nodiscard]] constexpr const char *c_str() const noexcept {
    return chars.data();
  }
};

// What identify() learns. `variant` is empty for a SEN5x name no source
// publishes, and `product_name` keeps the text for the log. It is an
// optional, so its default is empty and never the value 0. Sen5xVariant has
// no 0 and never will. Sps30Identity can default to Sps30Variant::Sps30
// because the SPS30 has one member, while a SEN5x member must be read.
struct Sen5xIdentity {
  std::optional<Sen5xVariant> variant;
  Sen5xText product_name;
  Sen5xText serial;
  Sen5xVersion firmware;
};

// The member a product name names, empty for any other text. An exact match
// on a published name, datasheet 6.1.14.
[[nodiscard]] constexpr std::optional<Sen5xVariant>
sen5x_variant_from_name(std::string_view name) noexcept {
  for (const auto &descriptor : kSen5xDescriptors) {
    if (name == descriptor.product_name)
      return descriptor.variant;
  }
  return std::nullopt;
}

// True for a name of the form datasheet 6.1.14 gives, "SEN5x", read as
// "SEN5" and one digit. Reading the form that way is a project heuristic.
[[nodiscard]] constexpr bool
sen5x_is_family_name(std::string_view name) noexcept {
  return name.size() == 5 && name.starts_with("SEN5") && name[4] >= '0' &&
         name[4] <= '9';
}

class Sen5x {
public:
  // Datasheet 6.
  static constexpr std::uint8_t kAddress = 0x69;
  static constexpr std::array<std::uint8_t, 1> kAddresses{kAddress};
  static constexpr std::uint32_t kMaxI2cHz = 100000;

  // Every member in variant order.
  static constexpr std::array<Sen5xVariant, 3> kVariants{
      Sen5xVariant::Sen50, Sen5xVariant::Sen54, Sen5xVariant::Sen55};

  // Table 8, power on until I2C communication can start, maximum.
  static constexpr std::uint32_t kPowerUpMs = 50;
  // Table 2 and 5.1, a new reading every second (1 s +- 0.03 s) while
  // measuring.
  static constexpr std::uint32_t kMeasurementIntervalMs = 1000;
  // 5.4 bit 21. The fan speed is not checked in the first 3 s after a start.
  static constexpr std::uint32_t kFanSpeedCheckDelayMs = 3000;
  // 5.2. Fan cleaning runs the fan at full speed for 10 s, and the values
  // are not updated while it runs.
  static constexpr std::uint32_t kFanCleaningMs = 10000;
  // 5.2. Default auto cleaning interval, 168 h, tolerance 3%. 0 turns it
  // off. Volatile, a reset puts the default back (6.1.13), and the time
  // counter restarts at 0 on every power up.
  static constexpr std::uint32_t kDefaultAutoCleaningIntervalS = 604800;
  // Table 3, typical PM start-up time after a start until a stable reading,
  // by number concentration range.
  static constexpr std::uint32_t kPmStartupHighS = 8;    // 200 to 3000 #/cm3
  static constexpr std::uint32_t kPmStartupMediumS = 16; // 100 to 200 #/cm3
  static constexpr std::uint32_t kPmStartupLowS = 30;    // 50 to 100 #/cm3
  // Table 5, switch-on behaviour of the gas outputs. Under 60 s until events
  // are reliably detected, under 1 h until the VOC Index and under 6 h until
  // the NOx Index meets its specification.
  static constexpr std::uint32_t kGasEventDetectS = 60;
  static constexpr std::uint32_t kVocIndexSpecS = 3600;
  static constexpr std::uint32_t kNoxIndexSpecS = 21600;
  // Raw note. Raw NOx reads 0xFFFF for the first 10 to 11 s after power-on
  // or reset. This is the upper end.
  static constexpr std::uint32_t kNoxRawStartS = 11;

  // Datasheet table 12 for the ids and times. 6.1.5 asks for 20 ms between
  // Read Measured Values and the read header. The PM note gives 20 ms for
  // 0x0413, and "Available in: >0.7", which with byte 1 read as the minor
  // version is 0.8 or later. The raw note gives no delay for 0x03D2.
  // Waiting 20 ms there, as the Sensirion driver does, is a project
  // heuristic. 0xD014, 0xD033 and 0xD304 wait the longer Sensirion driver
  // times, also a project heuristic, see the top of this file. Only 0x0037
  // is limited to some members, figure 5 and the Sensirion driver.
  static constexpr Sen5xCommand kStartMeasurement{
      .id = 0x0021, .execution_ms = 50, .members = kSen5xAllMembers};
  static constexpr Sen5xCommand kStartRhtGasOnlyMeasurement{
      .id = 0x0037, .execution_ms = 50, .members = kSen5xGasMembers};
  static constexpr Sen5xCommand kStopMeasurement{
      .id = 0x0104, .execution_ms = 200, .members = kSen5xAllMembers};
  static constexpr Sen5xCommand kReadDataReady{
      .id = 0x0202, .execution_ms = 20, .members = kSen5xAllMembers};
  static constexpr Sen5xCommand kReadMeasuredValues{
      .id = 0x03C4, .execution_ms = 20, .members = kSen5xAllMembers};
  static constexpr Sen5xCommand kReadMeasuredRawValues{
      .id = 0x03D2, .execution_ms = 20, .members = kSen5xAllMembers};
  static constexpr Sen5xCommand kReadMeasuredPmValues{
      .id = 0x0413,
      .execution_ms = 20,
      .members = kSen5xAllMembers,
      .min_firmware = {.major = 0, .minor = 8}};
  static constexpr Sen5xCommand kStartFanCleaning{
      .id = 0x5607, .execution_ms = 20, .members = kSen5xAllMembers};
  static constexpr Sen5xCommand kReadAutoCleaningInterval{
      .id = 0x8004, .execution_ms = 20, .members = kSen5xAllMembers};
  static constexpr Sen5xCommand kWriteAutoCleaningInterval{
      .id = 0x8004, .execution_ms = 20, .members = kSen5xAllMembers};
  static constexpr Sen5xCommand kReadProductName{
      .id = 0xD014, .execution_ms = 50, .members = kSen5xAllMembers};
  static constexpr Sen5xCommand kReadSerialNumber{
      .id = 0xD033, .execution_ms = 50, .members = kSen5xAllMembers};
  static constexpr Sen5xCommand kReadFirmwareVersion{
      .id = 0xD100, .execution_ms = 20, .members = kSen5xAllMembers};
  static constexpr Sen5xCommand kReadDeviceStatus{
      .id = 0xD206, .execution_ms = 20, .members = kSen5xAllMembers};
  static constexpr Sen5xCommand kClearDeviceStatus{
      .id = 0xD210, .execution_ms = 20, .members = kSen5xAllMembers};
  static constexpr Sen5xCommand kDeviceReset{
      .id = 0xD304, .execution_ms = 200, .members = kSen5xAllMembers};

  static constexpr std::uint16_t kUnknownU16 = 0xFFFF;
  static constexpr std::uint16_t kUnknownI16 = 0x7FFF;

  // 0x03C4 in reply order, datasheet 6.1.5 for sign and scale. PM words are
  // uint16 / 10 and read 0xFFFF when unknown and in RHT/Gas-Only Measurement
  // Mode (6.1.5). RH is int16 / 100, T int16 / 200, VOC and NOx int16 / 10.
  // For those four, datasheet 6.1.5 names 0xFFFF unknown, and the Sensirion
  // driver header (sen5x_i2c.h, sen5x_read_measured_values) names 0x7FFF,
  // also for NOx in the first 10 to 11 s after power-on. Both count as
  // unknown. 0x7FFF is far outside every range, so no reading is lost to it.
  // 0xFFFF reads as RH -0.01 %, VOC or NOx -0.1, none a possible reading,
  // and T -0.005 C. So a real temperature of exactly -0.005 C decodes as
  // empty. That gap is the price of never storing an unknown word as a
  // plausible temperature.
  static constexpr Sen5xWordFormat kPmMass{
      .is_signed = false,
      .scale = 10.0f,
      .unknown = {kUnknownU16, kUnknownU16}};
  static constexpr std::array<Sen5xWordFormat, 8> kMeasuredFormat{{
      kPmMass,
      kPmMass,
      kPmMass,
      kPmMass,
      {.is_signed = true, .scale = 100.0f, .unknown = {kUnknownI16, 0xFFFF}},
      {.is_signed = true, .scale = 200.0f, .unknown = {kUnknownI16, 0xFFFF}},
      {.is_signed = true, .scale = 10.0f, .unknown = {kUnknownI16, 0xFFFF}},
      {.is_signed = true, .scale = 10.0f, .unknown = {kUnknownI16, 0xFFFF}},
  }};

  // 0x0413 in reply order, PM note. Every word uint16 with 0xFFFF unknown.
  // Mass and number / 10, typical particle size / 1000 in um.
  static constexpr std::array<Sen5xWordFormat, 10> kPmFormat{{
      kPmMass,
      kPmMass,
      kPmMass,
      kPmMass,
      kPmMass,
      kPmMass,
      kPmMass,
      kPmMass,
      kPmMass,
      {.is_signed = false,
       .scale = 1000.0f,
       .unknown = {kUnknownU16, kUnknownU16}},
  }};

  // 0x03D2 in reply order, raw note. RH int16 / 100 and T int16 / 200 with
  // 0x7FFF unknown, VOC and NOx uint16 unscaled with 0xFFFF unknown. Raw NOx
  // also reads 0xFFFF for the first 10 to 11 s after power-on or reset. The
  // raw note and the Sensirion driver agree here, so 0xFFFF as raw T is a
  // reading, -0.005 C.
  static constexpr std::array<Sen5xWordFormat, 4> kRawFormat{{
      {.is_signed = true,
       .scale = 100.0f,
       .unknown = {kUnknownI16, kUnknownI16}},
      {.is_signed = true,
       .scale = 200.0f,
       .unknown = {kUnknownI16, kUnknownI16}},
      {.is_signed = false,
       .scale = 1.0f,
       .unknown = {kUnknownU16, kUnknownU16}},
      {.is_signed = false,
       .scale = 1.0f,
       .unknown = {kUnknownU16, kUnknownU16}},
  }};

  // `member` comes from identify() or identify_sensirion_0x69(). Leave it
  // empty when the member is not known yet, and identify() fills it. A value
  // outside the enum counts as empty.
  explicit constexpr Sen5x(
      const Sen5xIo &io,
      std::optional<Sen5xVariant> member = std::nullopt) noexcept
      : io_(io), member_(member && sen5x_descriptor(*member)
                             ? member
                             : std::optional<Sen5xVariant>{}) {}

  // The member the driver gates commands for, empty when unknown.
  [[nodiscard]] constexpr std::optional<Sen5xVariant> member() const noexcept {
    return member_;
  }

  // The version the last successful firmware_version() read, since the last
  // identify(). Empty when none did.
  [[nodiscard]] constexpr std::optional<Sen5xVersion>
  firmware() const noexcept {
    if (!firmware_known_)
      return std::nullopt;
    return firmware_;
  }

  // True when the driver would send `command`, which needs the member to
  // list it and, for a firmware gated command, a stored version at or above
  // its gate.
  [[nodiscard]] constexpr bool supports(Sen5xCommand command) const noexcept {
    if (!sen5x_supports(command, member_))
      return false;
    if (command.min_firmware == Sen5xVersion{})
      return true;
    return firmware_known_ && firmware_ >= command.min_firmware;
  }

  // Reads only, three transactions, no configuration touched. Product name
  // (0xD014) gives the member, then the serial number (0xD033) and the
  // firmware version (0xD100). A clean published name gives its member. A
  // clean name of the SEN5x form that no source publishes gives the family
  // with an empty variant. Any other clean name is UnknownProduct, and
  // nothing more is read. On success the driver gates commands for the
  // member found and the firmware version read. It first forgets the stored
  // version, so a failed identify() leaves the firmware gate shut.
  //
  // The SPS30 shares address 0x69. Neither datasheet says how one reacts to
  // a command id only the other knows. 0xD014 is not in the SPS30 table 8,
  // so an SPS30 may NACK it or answer with other data. Either way its reply
  // is not one of the three names. 0xD033 and 0xD100 exist on both. A
  // register device at 0x69, such as a BMI270 with SDO high (BMI270
  // datasheet revision 1.6, 6.5), takes the first command byte as a register
  // address and the next byte as data to write there (6.5.1). Its register
  // map ends at 0x7E and marks 0x50 and 0x51 reserved (5.2). It does not say
  // whether bit 7 of an I2C register address is ignored, nor what a write to
  // 0xD0, 0xD1 or those reserved registers does. sensirion_0x69.h lists what
  // the datasheet says and does not say. Run identify() only on a bus where
  // nothing but a SEN5x or an SPS30 sits at 0x69.
  [[nodiscard]] std::expected<Sen5xIdentity, Sen5xError> identify() noexcept {
    firmware_known_ = false;
    firmware_ = {};
    const auto name = product_name();
    if (!name)
      return std::unexpected(name.error());
    const auto variant = sen5x_variant_from_name(name->view());
    if (!variant && !sen5x_is_family_name(name->view()))
      return std::unexpected(Sen5xError::UnknownProduct);
    const auto serial = serial_number();
    if (!serial)
      return std::unexpected(serial.error());
    const auto firmware = firmware_version();
    if (!firmware)
      return std::unexpected(firmware.error());
    member_ = variant;
    return Sen5xIdentity{.variant = variant,
                         .product_name = *name,
                         .serial = *serial,
                         .firmware = *firmware};
  }

  // Idle mode to Measurement-Mode, datasheet 6.1.1. With firmware 2 or
  // newer it also switches from RHT/Gas-Only Measurement Mode, figure 5.
  [[nodiscard]] std::expected<void, Sen5xError> start_measurement() noexcept {
    return send(kStartMeasurement);
  }

  // SEN54 and SEN55 only, datasheet 6.1.2 and figure 5. NotSupported on any
  // other member and on an unknown one. Fan and laser stay off and the PM
  // words read 0xFFFF. From Measurement-Mode it needs firmware 2 or newer,
  // from idle any firmware.
  [[nodiscard]] std::expected<void, Sen5xError>
  start_rht_gas_only_measurement() noexcept {
    return send(kStartRhtGasOnlyMeasurement);
  }

  // Back to idle mode, datasheet 6.1.3.
  [[nodiscard]] std::expected<void, Sen5xError> stop_measurement() noexcept {
    return send(kStopMeasurement);
  }

  // True when new measured values are ready, datasheet 6.1.4. Reading the
  // values clears the flag.
  [[nodiscard]] std::expected<bool, Sen5xError> data_ready() noexcept {
    const auto words = read_words<1>(kReadDataReady);
    if (!words)
      return std::unexpected(words.error());
    return ((*words)[0] & 0x00FFu) != 0;
  }

  // The latest measured values, datasheet 6.1.5. The fields the member does
  // not measure stay empty, and an unknown member fills PM only.
  [[nodiscard]] std::expected<Sen5xValues, Sen5xError>
  read_measured_values() noexcept {
    const auto words = read_words<8>(kReadMeasuredValues);
    if (!words)
      return std::unexpected(words.error());
    return decode_measured_values(*words, member_);
  }

  // Mass and number concentrations and typical particle size, PM note.
  // Firmware above 0.7. NotSupported until identify() or firmware_version()
  // has stored a version of 0.8 or later.
  [[nodiscard]] std::expected<Sen5xPmValues, Sen5xError>
  read_pm_values() noexcept {
    const auto words = read_words<10>(kReadMeasuredPmValues);
    if (!words)
      return std::unexpected(words.error());
    return decode_pm_values(*words);
  }

  // Raw RH, T, VOC and NOx signals, raw note. The Sensirion driver lists
  // the command for every member. The fields the member does not measure
  // stay empty.
  [[nodiscard]] std::expected<Sen5xRawValues, Sen5xError>
  read_raw_values() noexcept {
    const auto words = read_words<4>(kReadMeasuredRawValues);
    if (!words)
      return std::unexpected(words.error());
    return decode_raw_values(*words, member_);
  }

  // Measurement-Mode only, datasheet 6.1.12. The fan runs at full speed for
  // kFanCleaningMs.
  [[nodiscard]] std::expected<void, Sen5xError> start_fan_cleaning() noexcept {
    return send(kStartFanCleaning);
  }

  // Auto cleaning interval in seconds, datasheet 6.1.13.
  [[nodiscard]] std::expected<std::uint32_t, Sen5xError>
  read_auto_cleaning_interval() noexcept {
    const auto words = read_words<2>(kReadAutoCleaningInterval);
    if (!words)
      return std::unexpected(words.error());
    return join(*words);
  }

  // Seconds between automatic fan cleanings, 0 turns it off, datasheet
  // 6.1.13. Volatile, a reset puts back kDefaultAutoCleaningIntervalS.
  [[nodiscard]] std::expected<void, Sen5xError>
  write_auto_cleaning_interval(std::uint32_t seconds) noexcept {
    return send_words(kWriteAutoCleaningInterval,
                      std::array<std::uint16_t, 2>{
                          static_cast<std::uint16_t>(seconds >> 16),
                          static_cast<std::uint16_t>(seconds & 0xFFFFu)});
  }

  // "SEN50", "SEN54" or "SEN55", up to 32 characters with the NUL,
  // datasheet 6.1.14. It does not change the member, identify() does.
  [[nodiscard]] std::expected<Sen5xText, Sen5xError> product_name() noexcept {
    return read_text(kReadProductName);
  }

  // Up to 32 characters with the NUL, datasheet 6.1.15.
  [[nodiscard]] std::expected<Sen5xText, Sen5xError> serial_number() noexcept {
    return read_text(kReadSerialNumber);
  }

  // The first word of the reply, datasheet 6.1.16, see Sen5xVersion. Also
  // stores the version for the firmware gate.
  [[nodiscard]] std::expected<Sen5xVersion, Sen5xError>
  firmware_version() noexcept {
    const auto words = read_words<1>(kReadFirmwareVersion);
    if (!words)
      return std::unexpected(words.error());
    const auto word = (*words)[0];
    const Sen5xVersion read{.major = static_cast<std::uint8_t>(word >> 8),
                            .minor = static_cast<std::uint8_t>(word)};
    firmware_ = read;
    firmware_known_ = true;
    return read;
  }

  // Datasheet 6.1.17 and 5.4.
  [[nodiscard]] std::expected<Sen5xStatus, Sen5xError>
  read_device_status() noexcept {
    const auto words = read_words<2>(kReadDeviceStatus);
    if (!words)
      return std::unexpected(words.error());
    return Sen5xStatus{.raw = join(*words)};
  }

  // Clears every flag, datasheet 6.1.18.
  [[nodiscard]] std::expected<void, Sen5xError> clear_device_status() noexcept {
    return send(kClearDeviceStatus);
  }

  // Same state as after a power reset, datasheet 6.1.19. Every setting is
  // volatile (6.1), so this also undoes write_auto_cleaning_interval().
  [[nodiscard]] std::expected<void, Sen5xError> device_reset() noexcept {
    return send(kDeviceReset);
  }

  // The bytes of a write with data, the command then each word MSB first
  // with its CRC, datasheet 6.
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
      bytes[4 + i * 3] = sensirion_crc8(word);
    }
    return bytes;
  }

  // One received word, its MSB, LSB and CRC.
  [[nodiscard]] static constexpr std::expected<std::uint16_t, Sen5xError>
  decode_word(std::span<const std::uint8_t, 3> bytes) noexcept {
    const std::array<std::uint8_t, 2> data{bytes[0], bytes[1]};
    if (sensirion_crc8(data) != bytes[2])
      return std::unexpected(Sen5xError::Crc);
    return static_cast<std::uint16_t>((bytes[0] << 8) | bytes[1]);
  }

  template <std::size_t N>
  [[nodiscard]] static constexpr std::expected<std::array<std::uint16_t, N>,
                                               Sen5xError>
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

  // Datasheet 6.1.5 with kMeasuredFormat. `member` empty means unknown.
  [[nodiscard]] static constexpr Sen5xValues
  decode_measured_values(const std::array<std::uint16_t, 8> &words,
                         std::optional<Sen5xVariant> member) noexcept {
    const auto can = sen5x_capabilities(member);
    const auto field = [&](std::size_t i, bool has) -> std::optional<float> {
      return has ? sen5x_scaled(words[i], kMeasuredFormat[i]) : std::nullopt;
    };
    return Sen5xValues{
        .raw = words,
        .pm1_ug_m3 = field(0, can.pm_mass),
        .pm25_ug_m3 = field(1, can.pm_mass),
        .pm4_ug_m3 = field(2, can.pm_mass),
        .pm10_ug_m3 = field(3, can.pm_mass),
        .relative_humidity_percent = field(4, can.relative_humidity),
        .temperature_c = field(5, can.temperature),
        .voc_index = field(6, can.voc_index),
        .nox_index = field(7, can.nox_index),
    };
  }

  // PM note with kPmFormat. Every member measures PM.
  [[nodiscard]] static constexpr Sen5xPmValues
  decode_pm_values(const std::array<std::uint16_t, 10> &words) noexcept {
    const auto field = [&](std::size_t i) {
      return sen5x_scaled(words[i], kPmFormat[i]);
    };
    return Sen5xPmValues{
        .raw = words,
        .pm1_ug_m3 = field(0),
        .pm25_ug_m3 = field(1),
        .pm4_ug_m3 = field(2),
        .pm10_ug_m3 = field(3),
        .pm0p5_per_cm3 = field(4),
        .pm1_per_cm3 = field(5),
        .pm2p5_per_cm3 = field(6),
        .pm4_per_cm3 = field(7),
        .pm10_per_cm3 = field(8),
        .typical_particle_size_um = field(9),
    };
  }

  // Raw note with kRawFormat. `member` empty means unknown.
  [[nodiscard]] static constexpr Sen5xRawValues
  decode_raw_values(const std::array<std::uint16_t, 4> &words,
                    std::optional<Sen5xVariant> member) noexcept {
    const auto can = sen5x_capabilities(member);
    const auto ticks = [&](std::size_t i,
                           bool has) -> std::optional<std::uint16_t> {
      if (!has || words[i] == kRawFormat[i].unknown[0] ||
          words[i] == kRawFormat[i].unknown[1])
        return std::nullopt;
      return words[i];
    };
    return Sen5xRawValues{
        .raw = words,
        .relative_humidity_percent = can.relative_humidity
                                         ? sen5x_scaled(words[0], kRawFormat[0])
                                         : std::nullopt,
        .temperature_c = can.temperature ? sen5x_scaled(words[1], kRawFormat[1])
                                         : std::nullopt,
        .voc_raw = ticks(2, can.voc_index),
        .nox_raw = ticks(3, can.nox_index),
    };
  }

  // Two characters per word, MSB first. The string ends at the first NUL or
  // after the last word.
  template <std::size_t N>
    requires(N * 2 <= 32)
  [[nodiscard]] static constexpr std::expected<Sen5xText, Sen5xError>
  decode_text(const std::array<std::uint16_t, N> &words) noexcept {
    Sen5xText text;
    for (const std::uint16_t word : words) {
      for (const std::uint8_t byte : {static_cast<std::uint8_t>(word >> 8),
                                      static_cast<std::uint8_t>(word)}) {
        if (byte == 0)
          return text;
        if (byte < 0x20 || byte > 0x7E)
          return std::unexpected(Sen5xError::BadText);
        text.chars[text.size++] = static_cast<char>(byte);
      }
    }
    return text;
  }

private:
  // A big-endian 32-bit value from two words, most significant word first.
  [[nodiscard]] static constexpr std::uint32_t
  join(const std::array<std::uint16_t, 2> &words) noexcept {
    return (static_cast<std::uint32_t>(words[0]) << 16) | words[1];
  }

  [[nodiscard]] constexpr bool io_ready() const noexcept {
    return io_.write != nullptr && io_.read != nullptr &&
           io_.delay_ms != nullptr;
  }

  // Nothing reaches the bus for a command the member does not list.
  [[nodiscard]] std::expected<void, Sen5xError>
  check(Sen5xCommand command) const noexcept {
    if (!io_ready())
      return std::unexpected(Sen5xError::IoUnset);
    if (!supports(command))
      return std::unexpected(Sen5xError::NotSupported);
    return {};
  }

  // Writes the command and waits its execution time.
  [[nodiscard]] std::expected<void, Sen5xError>
  send(Sen5xCommand command) noexcept {
    if (const auto ok = check(command); !ok)
      return ok;
    const std::array<std::uint8_t, 2> bytes{
        static_cast<std::uint8_t>(command.id >> 8),
        static_cast<std::uint8_t>(command.id & 0xFFu)};
    if (!io_.write(io_.context, kAddress, bytes))
      return std::unexpected(Sen5xError::WriteNack);
    io_.delay_ms(io_.context, command.execution_ms);
    return {};
  }

  // Writes the command with N data words and waits its execution time.
  template <std::size_t N>
  [[nodiscard]] std::expected<void, Sen5xError>
  send_words(Sen5xCommand command,
             const std::array<std::uint16_t, N> &words) noexcept {
    if (const auto ok = check(command); !ok)
      return ok;
    if (!io_.write(io_.context, kAddress, encode_write(command.id, words)))
      return std::unexpected(Sen5xError::WriteNack);
    io_.delay_ms(io_.context, command.execution_ms);
    return {};
  }

  // Writes the command, waits its execution time, reads N words.
  template <std::size_t N>
  [[nodiscard]] std::expected<std::array<std::uint16_t, N>, Sen5xError>
  read_words(Sen5xCommand command) noexcept {
    if (const auto sent = send(command); !sent)
      return std::unexpected(sent.error());
    std::array<std::uint8_t, N * 3> bytes{};
    if (!io_.read(io_.context, kAddress, bytes))
      return std::unexpected(Sen5xError::ReadNack);
    return decode_words<N>(std::span<const std::uint8_t, N * 3>(bytes));
  }

  [[nodiscard]] std::expected<Sen5xText, Sen5xError>
  read_text(Sen5xCommand command) noexcept {
    const auto words = read_words<16>(command);
    if (!words)
      return std::unexpected(words.error());
    return decode_text(*words);
  }

  Sen5xIo io_;
  std::optional<Sen5xVariant> member_;
  // The stored firmware version. Plain value-initialized fields, as in
  // Sen6x.
  bool firmware_known_ = false;
  Sen5xVersion firmware_{};
};

} // namespace embedded_sensor_codecs
