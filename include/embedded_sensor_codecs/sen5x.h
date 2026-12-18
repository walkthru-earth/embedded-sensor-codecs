#pragma once

// Sensirion SEN5x environmental sensor node (SEN50, SEN54, SEN55) over I2C,
// header only and bus agnostic. Written from these Sensirion documents. No
// Sensirion driver code is copied.
//
//  - Datasheet SEN5x, version 2, March 2022 (the "datasheet"), sections 1 to
//    6 and tables 1 to 12.
//  - Application note "Read Mass and Number Concentrations", 11/2022 (the
//    "PM note"), command 0x0413.
//  - Application note "How to read RH/T, VOC, and NOx raw signals", v2 D1,
//    03/2023 (the "raw note"), command 0x03D2.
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
// execution time of table 12, then reads N words of 3 bytes.
//
// Members (datasheet 1, table 1). All three share one hardware and firmware
// interface and one measured values layout, so one decode serves them. A
// quantity a member does not measure is left empty by the decode, whatever
// word the sensor sent for it, because table 1 says a command applies only to
// the outputs that product has.
//
// Not implemented. The temperature compensation (0x60B2), warm start
// (0x60C6), VOC and NOx tuning (0x60D0, 0x60E1), RH/T acceleration (0x60F7)
// and VOC state (0x6181) commands. They change configuration, and no consumer
// needs them yet.

#include "embedded_sensor_codecs/sensirion_crc.h"
#include "embedded_sensor_codecs/version.h"

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string_view>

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
  // The product name read cleanly but is none of SEN50, SEN54 and SEN55.
  // identify() never guesses a member.
  UnknownProduct = 6,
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
  }
  return "unknown";
}

// The members of datasheet table 1. The numbers are stored by consumers and
// never change. 0 is never used, the firmware keeps it for unknown.
enum class Sen5xVariant : std::uint8_t {
  Sen50 = 1,
  Sen54 = 2,
  Sen55 = 3,
};

// The product name each member reports, datasheet 6.1.14.
[[nodiscard]] constexpr std::string_view
sen5x_variant_name(Sen5xVariant variant) noexcept {
  switch (variant) {
  case Sen5xVariant::Sen50:
    return "SEN50";
  case Sen5xVariant::Sen54:
    return "SEN54";
  case Sen5xVariant::Sen55:
    return "SEN55";
  }
  return "unknown";
}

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

[[nodiscard]] constexpr Sen5xCapabilities
sen5x_capabilities(Sen5xVariant variant) noexcept {
  constexpr Sen5xCapabilities kPm{.pm_mass = true,
                                  .pm_number = true,
                                  .typical_particle_size = true};
  switch (variant) {
  case Sen5xVariant::Sen50:
    return kPm;
  case Sen5xVariant::Sen54:
    return {.pm_mass = true,
            .pm_number = true,
            .typical_particle_size = true,
            .relative_humidity = true,
            .temperature = true,
            .voc_index = true,
            .rht_gas_only_mode = true};
  case Sen5xVariant::Sen55:
    return {.pm_mass = true,
            .pm_number = true,
            .typical_particle_size = true,
            .relative_humidity = true,
            .temperature = true,
            .voc_index = true,
            .nox_index = true,
            .rht_gas_only_mode = true};
  }
  return {};
}

// One command id and its execution time from datasheet table 12, in
// milliseconds.
struct Sen5xCommand {
  std::uint16_t id = 0;
  std::uint16_t execution_ms = 0;
};

// Measured values, 0x03C4, datasheet 6.1.5. Raw words are kept in datasheet
// order (PM1, PM2.5, PM4, PM10, RH, T, VOC, NOx) for provenance.
//
// A field is empty when the member does not measure it, or when the sensor
// reports the word as unknown. Datasheet 6.1.5 says an unknown value reads
// 0xFFFF, and the PM words read 0xFFFF in RHT/Gas-Only Measurement Mode. For
// the int16 words (RH, T, VOC, NOx) the driver also takes 0x7FFF as unknown,
// the value the raw note gives for an int16 with no data. That is a project
// rule, not a datasheet one. 0x7FFF would mean 327.67 %RH, 163.8 C or an
// index of 3276.7, all outside what the sensor can report, so no reading is
// lost. 0xFFFF as T would be -0.005 C, which datasheet 6.1.5 names unknown.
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
// typical particle size, every word uint16 with 0xFFFF for unknown.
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
// specification for these at module level. With no data, the uint16 words
// read 0xFFFF and the int16 words 0x7FFF. Raw NOx also reads 0xFFFF for the
// first 10 to 11 s after power-on or reset. The raw note gives no unit for
// the VOC and NOx words.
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

// What identify() learns. Datasheet 6.1.16 gives one firmware version byte,
// the second byte is reserved.
struct Sen5xIdentity {
  Sen5xVariant variant{};
  Sen5xText serial;
  std::uint8_t firmware_version = 0;
};

// The member a product name names, empty for any other text. An exact
// match, datasheet 6.1.14.
[[nodiscard]] constexpr std::optional<Sen5xVariant>
sen5x_variant_from_name(std::string_view name) noexcept {
  for (const auto variant :
       {Sen5xVariant::Sen50, Sen5xVariant::Sen54, Sen5xVariant::Sen55}) {
    if (name == sen5x_variant_name(variant))
      return variant;
  }
  return std::nullopt;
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

  // Datasheet table 12. 6.1.5 asks for 20 ms between Read Measured Values and
  // the read header. The raw note gives no read delay for 0x03D2. The driver
  // waits the 20 ms table 12 gives every read command, a project choice. The
  // PM note gives 20 ms for 0x0413.
  static constexpr Sen5xCommand kStartMeasurement{0x0021, 50};
  static constexpr Sen5xCommand kStartRhtGasOnlyMeasurement{0x0037, 50};
  static constexpr Sen5xCommand kStopMeasurement{0x0104, 200};
  static constexpr Sen5xCommand kReadDataReady{0x0202, 20};
  static constexpr Sen5xCommand kReadMeasuredValues{0x03C4, 20};
  static constexpr Sen5xCommand kReadMeasuredRawValues{0x03D2, 20};
  static constexpr Sen5xCommand kReadMeasuredPmValues{0x0413, 20};
  static constexpr Sen5xCommand kStartFanCleaning{0x5607, 20};
  static constexpr Sen5xCommand kReadAutoCleaningInterval{0x8004, 20};
  static constexpr Sen5xCommand kWriteAutoCleaningInterval{0x8004, 20};
  static constexpr Sen5xCommand kReadProductName{0xD014, 20};
  static constexpr Sen5xCommand kReadSerialNumber{0xD033, 20};
  static constexpr Sen5xCommand kReadFirmwareVersion{0xD100, 20};
  static constexpr Sen5xCommand kReadDeviceStatus{0xD206, 20};
  static constexpr Sen5xCommand kClearDeviceStatus{0xD210, 20};
  static constexpr Sen5xCommand kDeviceReset{0xD304, 100};

  static constexpr std::uint16_t kUnknownU16 = 0xFFFF;
  static constexpr std::uint16_t kUnknownI16 = 0x7FFF;

  explicit constexpr Sen5x(const Sen5xIo &io) noexcept : io_(io) {}

  // Reads only, three transactions, no configuration touched. Product name
  // (0xD014) gives the member, then the serial number (0xD033) and the
  // firmware version (0xD100). A clean name that is not SEN50, SEN54 or
  // SEN55 is UnknownProduct, and nothing more is read.
  //
  // The SPS30 shares address 0x69. Neither datasheet says how one reacts to
  // a command id only the other knows. 0xD014 is not in the SPS30 table 8,
  // so an SPS30 may NACK it or answer with other data. Either way its reply
  // is not one of the three names. 0xD033 and 0xD100 exist on both. A
  // register device at 0x69, such as a BMI270 with SDO high (BMI270
  // datasheet 1.6, 6.5), would take the 0xD0 byte as a register address and
  // the next byte as data to write there. Its register map ends at 0x7E and
  // it does not say what that write does. Run identify() only on a bus where
  // nothing but a SEN5x or an SPS30 sits at 0x69.
  [[nodiscard]] std::expected<Sen5xIdentity, Sen5xError> identify() noexcept {
    const auto name = product_name();
    if (!name)
      return std::unexpected(name.error());
    const auto variant = sen5x_variant_from_name(name->view());
    if (!variant)
      return std::unexpected(Sen5xError::UnknownProduct);
    const auto serial = serial_number();
    if (!serial)
      return std::unexpected(serial.error());
    const auto firmware = firmware_version();
    if (!firmware)
      return std::unexpected(firmware.error());
    return Sen5xIdentity{
        .variant = *variant, .serial = *serial, .firmware_version = *firmware};
  }

  // Idle mode to Measurement-Mode, datasheet 6.1.1. With firmware 2 or
  // newer it also switches from RHT/Gas-Only Measurement Mode, figure 5.
  [[nodiscard]] std::expected<void, Sen5xError> start_measurement() noexcept {
    return send(kStartMeasurement);
  }

  // SEN54 and SEN55 only, datasheet 6.1.2 and figure 5. Fan and laser stay
  // off and the PM words read 0xFFFF. From Measurement-Mode it needs
  // firmware 2 or newer, from idle any firmware.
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

  // The latest measured values, datasheet 6.1.5. `variant` comes from
  // identify(), and the fields that member does not measure stay empty.
  [[nodiscard]] std::expected<Sen5xValues, Sen5xError>
  read_measured_values(Sen5xVariant variant) noexcept {
    const auto words = read_words<8>(kReadMeasuredValues);
    if (!words)
      return std::unexpected(words.error());
    return decode_measured_values(*words, variant);
  }

  // Mass and number concentrations and typical particle size, PM note.
  // Firmware above 0.7.
  [[nodiscard]] std::expected<Sen5xPmValues, Sen5xError>
  read_pm_values() noexcept {
    const auto words = read_words<10>(kReadMeasuredPmValues);
    if (!words)
      return std::unexpected(words.error());
    return decode_pm_values(*words);
  }

  // Raw RH, T, VOC and NOx signals, raw note.
  [[nodiscard]] std::expected<Sen5xRawValues, Sen5xError>
  read_raw_values(Sen5xVariant variant) noexcept {
    const auto words = read_words<4>(kReadMeasuredRawValues);
    if (!words)
      return std::unexpected(words.error());
    return decode_raw_values(*words, variant);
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
  // datasheet 6.1.14.
  [[nodiscard]] std::expected<Sen5xText, Sen5xError> product_name() noexcept {
    return read_text(kReadProductName);
  }

  // Up to 32 characters with the NUL, datasheet 6.1.15.
  [[nodiscard]] std::expected<Sen5xText, Sen5xError> serial_number() noexcept {
    return read_text(kReadSerialNumber);
  }

  // Byte 0 of the reply, datasheet 6.1.16. Byte 1 is reserved.
  [[nodiscard]] std::expected<std::uint8_t, Sen5xError>
  firmware_version() noexcept {
    const auto words = read_words<1>(kReadFirmwareVersion);
    if (!words)
      return std::unexpected(words.error());
    return static_cast<std::uint8_t>((*words)[0] >> 8);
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

  // Datasheet 6.1.5. PM words are uint16 / 10, RH int16 / 100, T int16 /
  // 200, VOC and NOx int16 / 10.
  [[nodiscard]] static constexpr Sen5xValues
  decode_measured_values(const std::array<std::uint16_t, 8> &words,
                         Sen5xVariant variant) noexcept {
    const auto can = sen5x_capabilities(variant);
    return Sen5xValues{
        .raw = words,
        .pm1_ug_m3 = can.pm_mass ? scaled_u16(words[0], 10.0f) : std::nullopt,
        .pm25_ug_m3 = can.pm_mass ? scaled_u16(words[1], 10.0f) : std::nullopt,
        .pm4_ug_m3 = can.pm_mass ? scaled_u16(words[2], 10.0f) : std::nullopt,
        .pm10_ug_m3 = can.pm_mass ? scaled_u16(words[3], 10.0f) : std::nullopt,
        .relative_humidity_percent =
            can.relative_humidity ? measured_i16(words[4], 100.0f)
                                  : std::nullopt,
        .temperature_c =
            can.temperature ? measured_i16(words[5], 200.0f) : std::nullopt,
        .voc_index =
            can.voc_index ? measured_i16(words[6], 10.0f) : std::nullopt,
        .nox_index =
            can.nox_index ? measured_i16(words[7], 10.0f) : std::nullopt,
    };
  }

  // PM note. Mass and number words are uint16 / 10, the typical particle
  // size uint16 / 1000 in um. Every member measures PM.
  [[nodiscard]] static constexpr Sen5xPmValues
  decode_pm_values(const std::array<std::uint16_t, 10> &words) noexcept {
    return Sen5xPmValues{
        .raw = words,
        .pm1_ug_m3 = scaled_u16(words[0], 10.0f),
        .pm25_ug_m3 = scaled_u16(words[1], 10.0f),
        .pm4_ug_m3 = scaled_u16(words[2], 10.0f),
        .pm10_ug_m3 = scaled_u16(words[3], 10.0f),
        .pm0p5_per_cm3 = scaled_u16(words[4], 10.0f),
        .pm1_per_cm3 = scaled_u16(words[5], 10.0f),
        .pm2p5_per_cm3 = scaled_u16(words[6], 10.0f),
        .pm4_per_cm3 = scaled_u16(words[7], 10.0f),
        .pm10_per_cm3 = scaled_u16(words[8], 10.0f),
        .typical_particle_size_um = scaled_u16(words[9], 1000.0f),
    };
  }

  // Raw note. RH int16 / 100, T int16 / 200, VOC and NOx uint16 unscaled.
  // Here only the raw note sentinels apply, 0x7FFF for int16 and 0xFFFF for
  // uint16.
  [[nodiscard]] static constexpr Sen5xRawValues
  decode_raw_values(const std::array<std::uint16_t, 4> &words,
                    Sen5xVariant variant) noexcept {
    const auto can = sen5x_capabilities(variant);
    return Sen5xRawValues{
        .raw = words,
        .relative_humidity_percent =
            can.relative_humidity ? raw_i16(words[0], 100.0f) : std::nullopt,
        .temperature_c =
            can.temperature ? raw_i16(words[1], 200.0f) : std::nullopt,
        .voc_raw = can.voc_index && words[2] != kUnknownU16
                       ? std::optional<std::uint16_t>(words[2])
                       : std::nullopt,
        .nox_raw = can.nox_index && words[3] != kUnknownU16
                       ? std::optional<std::uint16_t>(words[3])
                       : std::nullopt,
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

  [[nodiscard]] static constexpr std::optional<float>
  scaled_u16(std::uint16_t word, float scale) noexcept {
    if (word == kUnknownU16)
      return std::nullopt;
    return static_cast<float>(word) / scale;
  }

  // 0x03C4 int16 words. 0xFFFF from datasheet 6.1.5, 0x7FFF as a project
  // rule, see Sen5xValues.
  [[nodiscard]] static constexpr std::optional<float>
  measured_i16(std::uint16_t word, float scale) noexcept {
    if (word == kUnknownU16 || word == kUnknownI16)
      return std::nullopt;
    return static_cast<float>(std::bit_cast<std::int16_t>(word)) / scale;
  }

  // 0x03D2 int16 words, 0x7FFF only, raw note.
  [[nodiscard]] static constexpr std::optional<float>
  raw_i16(std::uint16_t word, float scale) noexcept {
    if (word == kUnknownI16)
      return std::nullopt;
    return static_cast<float>(std::bit_cast<std::int16_t>(word)) / scale;
  }

  [[nodiscard]] constexpr bool io_ready() const noexcept {
    return io_.write != nullptr && io_.read != nullptr &&
           io_.delay_ms != nullptr;
  }

  // Writes the command and waits its execution time.
  [[nodiscard]] std::expected<void, Sen5xError>
  send(Sen5xCommand command) noexcept {
    if (!io_ready())
      return std::unexpected(Sen5xError::IoUnset);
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
    if (!io_ready())
      return std::unexpected(Sen5xError::IoUnset);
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
};

} // namespace embedded_sensor_codecs
