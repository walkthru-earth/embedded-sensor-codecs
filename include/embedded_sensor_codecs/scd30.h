#pragma once

// Sensirion SCD30 CO2 module over I2C, header only and bus agnostic.
// Written from the SCD30 Interface Description, version 1.0 D1 (May 2020),
// and the SCD30 datasheet, version 1.0 D1 (May 2020). No Sensirion driver
// code is copied. The Modbus interface of the module is not covered.
//
// Clock stretching is required. Interface description 1.1 says the master
// has to support clock stretching. The SCD30 stretches the clock for up to
// 30 ms in write and read frames, may stretch before every ACK, and once a
// day stretches up to 150 ms for internal calibration. A board must check
// that its I2C controller and driver wait that long without a timeout
// error. On ESP-IDF that means an I2C transaction timeout above 150 ms. The
// bus must run at 100 kHz or less, and Sensirion recommends 50 kHz or less.
//
// No repeated start. Interface description 1.1 says the SCD30 does not
// support a repeated start condition, so a write and the read that follows
// must be two transactions each ended by a stop. Scd30Io keeps them apart.
// A read header is sent more than 3 ms after the write (1.4.4 and 1.4.5).
// This driver waits kReadDelayMs before every read.
//
// Interface select (datasheet, pin assignment). The SEL pin floating or tied
// to ground selects I2C. Tied to VDD it selects Modbus.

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

// One callback call is one whole I2C transaction to a 7-bit address, ended
// by a stop. `write` sends `data` after the address header and `read` fills
// all of `data`. Both return false on any NACK, bus error or clock stretch
// timeout, and `read` also returns false when it got fewer bytes than
// asked. `delay_ms` blocks the calling task.
struct Scd30Io {
  void *context = nullptr;
  bool (*write)(void *context, std::uint8_t address,
                std::span<const std::uint8_t> data) = nullptr;
  bool (*read)(void *context, std::uint8_t address,
               std::span<std::uint8_t> data) = nullptr;
  void (*delay_ms)(void *context, std::uint32_t milliseconds) = nullptr;
};

// Why an SCD30 call failed. Success is the value side of std::expected.
enum class [[nodiscard]] Scd30Error : std::uint8_t {
  IoUnset = 1,    // a callback is missing, no bus traffic at all
  WriteNack = 2,  // the command write failed
  ReadNack = 3,   // the read failed or came back short
  Crc = 4,        // a received word failed its CRC-8
  OutOfRange = 5, // an argument outside the documented range, no bus traffic
};

[[nodiscard]] constexpr const char *
scd30_error_name(Scd30Error error) noexcept {
  switch (error) {
  case Scd30Error::IoUnset:
    return "io-unset";
  case Scd30Error::WriteNack:
    return "write-nack";
  case Scd30Error::ReadNack:
    return "read-nack";
  case Scd30Error::Crc:
    return "crc";
  case Scd30Error::OutOfRange:
    return "out-of-range";
  }
  return "unknown";
}

// The family has one member. The numbers never change once released. 0 is
// never used, the OpenSensor firmware keeps it for unknown.
enum class Scd30Variant : std::uint8_t {
  Scd30 = 1,
};

// What the module measures, datasheet tables 1 to 3 and interface
// description 1.5.
struct Scd30Capabilities {
  bool co2_ppm = false;
  bool temperature_c = false;
  bool relative_humidity_percent = false;
  // The I2C controller must allow clock stretching up to 150 ms.
  bool needs_clock_stretching = false;
  // Upper end of the CO2 measurement range, datasheet table 1.
  std::uint16_t max_ppm = 0;
};

struct Scd30VariantInfo {
  Scd30Variant variant = Scd30Variant::Scd30;
  std::string_view name;
  Scd30Capabilities capabilities;
};

// The firmware version read by identify(), interface description 1.4.9.
// Version 1.0 of the interface description documents no serial number
// command, so there is no serial here.
struct Scd30Identity {
  Scd30Variant variant = Scd30Variant::Scd30;
  std::uint8_t firmware_major = 0;
  std::uint8_t firmware_minor = 0;
};

// read_measurement, interface description 1.4.5. Three big-endian IEEE 754
// floats. The interface description defines no invalid value. A field is
// empty only when its float is not finite, which no documented reading
// produces, so a NaN or infinity never reaches a column.
struct Scd30Values {
  std::array<std::uint16_t, 6> raw{};
  std::optional<float> co2_ppm;
  std::optional<float> temperature_c;
  std::optional<float> relative_humidity_percent;
};

// One command id from interface description 1.4. The SCD30 tables give no
// execution times, only the read delay below.
struct Scd30Command {
  std::uint16_t id = 0;
};

class Scd30 {
public:
  // Interface description 1.1.1. One fixed address.
  static constexpr std::array<std::uint8_t, 1> kAddresses{0x61};
  static constexpr std::uint8_t kAddress = kAddresses[0];

  // Interface description 1.1.
  static constexpr std::uint32_t kMaxI2cHz = 100000;
  static constexpr std::uint32_t kRecommendedI2cHz = 50000;
  static constexpr std::uint32_t kClockStretchMs = 30;
  static constexpr std::uint32_t kClockStretchDailyMaxMs = 150;
  // Boot-up time is under 2 s.
  static constexpr std::uint32_t kBootMs = 2000;
  // The read header follows the write by more than 3 ms (1.4.4, 1.4.5).
  static constexpr std::uint32_t kReadDelayMs = 4;
  // Interface description 1.4.1. 2 s measurement interval by default.
  static constexpr std::uint32_t kDefaultIntervalS = 2;
  // Datasheet table 1. CO2 response time, tau 63%, 20 s. The datasheet gives
  // no warm-up time.
  static constexpr std::uint32_t kCo2ResponseTimeS = 20;
  // Interface description 1.4.6. ASC needs at least 7 days of continuous
  // measurement to find its first parameter set.
  static constexpr std::uint32_t kAscFirstCorrectionDays = 7;

  // Interface description 1.4.
  static constexpr Scd30Command kTriggerContinuousMeasurement{0x0010};
  static constexpr Scd30Command kStopContinuousMeasurement{0x0104};
  static constexpr Scd30Command kMeasurementInterval{0x4600};
  static constexpr Scd30Command kGetDataReady{0x0202};
  static constexpr Scd30Command kReadMeasurement{0x0300};
  static constexpr Scd30Command kAutomaticSelfCalibration{0x5306};
  static constexpr Scd30Command kForcedRecalibration{0x5204};
  static constexpr Scd30Command kTemperatureOffset{0x5403};
  static constexpr Scd30Command kAltitude{0x5102};
  static constexpr Scd30Command kFirmwareVersion{0xD100};
  static constexpr Scd30Command kSoftReset{0xD304};

  // Documented ranges, interface description 1.4.1, 1.4.3 and the FRC
  // section after 1.4.6.
  // Pressure 0 turns ambient pressure compensation off.
  static constexpr std::uint16_t kMinAmbientPressureMbar = 700;
  static constexpr std::uint16_t kMaxAmbientPressureMbar = 1400;
  static constexpr std::uint16_t kMinIntervalS = 2;
  static constexpr std::uint16_t kMaxIntervalS = 1800;
  static constexpr std::uint16_t kMinFrcPpm = 400;
  static constexpr std::uint16_t kMaxFrcPpm = 2000;

  static constexpr std::array<Scd30VariantInfo, 1> kVariants{{
      {.variant = Scd30Variant::Scd30,
       .name = "scd30",
       .capabilities = {.co2_ppm = true,
                        .temperature_c = true,
                        .relative_humidity_percent = true,
                        .needs_clock_stretching = true,
                        .max_ppm = 10000}},
  }};

  explicit constexpr Scd30(const Scd30Io &io) noexcept : io_(io) {}

  // Reads only and touches no setting. One write of 0xD1 0x00 and one 3-byte
  // read (1.4.9). The SCD30 is the only member, so any answer with a good
  // CRC is reported as an SCD30. That proves a Sensirion style word answer
  // at 0x61, not the part.
  //
  // Other parts at 0x61. The Microchip MCP4725 DAC answers at 0x60 to 0x67
  // (datasheet DS22039D section 7). Its second byte 0xD1 has command bits
  // 110, a reserved command the MCP4725 ignores (table 6-2 note 2). The read
  // then gets its status and DAC bytes, which fail the CRC. No other part
  // was checked.
  [[nodiscard]] std::expected<Scd30Identity, Scd30Error> identify() noexcept {
    const auto words = read_words<1>(kFirmwareVersion);
    if (!words)
      return std::unexpected(words.error());
    return Scd30Identity{
        .variant = Scd30Variant::Scd30,
        .firmware_major = static_cast<std::uint8_t>((*words)[0] >> 8),
        .firmware_minor = static_cast<std::uint8_t>((*words)[0] & 0xFFu)};
  }

  // Starts continuous measurement (1.4.1). `pressure_mbar` is 0 to turn
  // pressure compensation off, or 700 to 1400 mbar. The sensor keeps this
  // state in non-volatile memory and resumes it after a power cycle.
  [[nodiscard]] std::expected<void, Scd30Error>
  trigger_continuous_measurement(std::uint16_t pressure_mbar) noexcept {
    return send_encoded(encode_trigger_continuous_measurement(pressure_mbar));
  }

  // Stops continuous measurement (1.4.2).
  [[nodiscard]] std::expected<void, Scd30Error>
  stop_continuous_measurement() noexcept {
    return send(kStopContinuousMeasurement);
  }

  // 2 to 1800 s, kept in non-volatile memory (1.4.3).
  [[nodiscard]] std::expected<void, Scd30Error>
  set_measurement_interval_s(std::uint16_t seconds) noexcept {
    return send_encoded(encode_set_measurement_interval_s(seconds));
  }

  [[nodiscard]] std::expected<std::uint16_t, Scd30Error>
  measurement_interval_s() noexcept {
    const auto words = read_words<1>(kMeasurementInterval);
    if (!words)
      return std::unexpected(words.error());
    return (*words)[0];
  }

  // True when a reading waits in the buffer (1.4.4).
  [[nodiscard]] std::expected<bool, Scd30Error> data_ready() noexcept {
    const auto words = read_words<1>(kGetDataReady);
    if (!words)
      return std::unexpected(words.error());
    return (*words)[0] == 1;
  }

  // Call data_ready() first (1.4.5).
  [[nodiscard]] std::expected<Scd30Values, Scd30Error>
  read_measurement() noexcept {
    const auto words = read_words<6>(kReadMeasurement);
    if (!words)
      return std::unexpected(words.error());
    return decode_measurement(*words);
  }

  // Off by default, kept in non-volatile memory (1.4.6).
  [[nodiscard]] std::expected<void, Scd30Error>
  set_automatic_self_calibration(bool enabled) noexcept {
    return send_encoded(encode_set_automatic_self_calibration(enabled));
  }

  [[nodiscard]] std::expected<bool, Scd30Error>
  automatic_self_calibration() noexcept {
    const auto words = read_words<1>(kAutomaticSelfCalibration);
    if (!words)
      return std::unexpected(words.error());
    return (*words)[0] == 1;
  }

  // 400 to 2000 ppm. Kept in non-volatile memory. For best results run
  // continuous mode at the 2 s rate for at least 2 minutes in a stable
  // environment first. Interface description, the FRC section after 1.4.6.
  [[nodiscard]] std::expected<void, Scd30Error>
  set_forced_recalibration_ppm(std::uint16_t ppm) noexcept {
    return send_encoded(encode_set_forced_recalibration_ppm(ppm));
  }

  // Unit 0.01 degC, kept in non-volatile memory (1.4.7).
  [[nodiscard]] std::expected<void, Scd30Error>
  set_temperature_offset_centi_c(std::uint16_t centi_c) noexcept {
    return send_encoded(encode_set_temperature_offset_centi_c(centi_c));
  }

  // Metres above sea level, kept in non-volatile memory, ignored while an
  // ambient pressure is set (1.4.8).
  [[nodiscard]] std::expected<void, Scd30Error>
  set_altitude_m(std::uint16_t metres) noexcept {
    return send_encoded(encode_set_altitude_m(metres));
  }

  // Restarts the module, which then reloads its calibrated settings
  // (1.4.10). Wait kBootMs before the next command.
  [[nodiscard]] std::expected<void, Scd30Error> soft_reset() noexcept {
    return send(kSoftReset);
  }

  // Interface description 1.4.5. Each float is word[2i] << 16 | word[2i+1].
  [[nodiscard]] static constexpr Scd30Values
  decode_measurement(const std::array<std::uint16_t, 6> &words) noexcept {
    return Scd30Values{.raw = words,
                       .co2_ppm = decode_float(words[0], words[1]),
                       .temperature_c = decode_float(words[2], words[3]),
                       .relative_humidity_percent =
                           decode_float(words[4], words[5])};
  }

  [[nodiscard]] static constexpr std::optional<float>
  decode_float(std::uint16_t high, std::uint16_t low) noexcept {
    const auto bits = (static_cast<std::uint32_t>(high) << 16) | low;
    // Exponent all ones is NaN or infinity.
    if ((bits & 0x7F800000u) == 0x7F800000u)
      return std::nullopt;
    return std::bit_cast<float>(bits);
  }

  [[nodiscard]] static constexpr std::array<std::uint8_t, 2>
  encode_command(std::uint16_t command) noexcept {
    return {static_cast<std::uint8_t>(command >> 8),
            static_cast<std::uint8_t>(command & 0xFFu)};
  }

  // A command with one argument word and its CRC, interface description
  // 1.1.2 and 1.1.3.
  [[nodiscard]] static constexpr std::array<std::uint8_t, 5>
  encode_write(std::uint16_t command, std::uint16_t word) noexcept {
    const std::array<std::uint8_t, 2> data{
        static_cast<std::uint8_t>(word >> 8),
        static_cast<std::uint8_t>(word & 0xFFu)};
    return {static_cast<std::uint8_t>(command >> 8),
            static_cast<std::uint8_t>(command & 0xFFu), data[0], data[1],
            sensirion_crc8(data)};
  }

  [[nodiscard]] static constexpr std::expected<std::array<std::uint8_t, 5>,
                                               Scd30Error>
  encode_trigger_continuous_measurement(std::uint16_t pressure_mbar) noexcept {
    if (pressure_mbar != 0 && (pressure_mbar < kMinAmbientPressureMbar ||
                               pressure_mbar > kMaxAmbientPressureMbar))
      return std::unexpected(Scd30Error::OutOfRange);
    return encode_write(kTriggerContinuousMeasurement.id, pressure_mbar);
  }

  [[nodiscard]] static constexpr std::expected<std::array<std::uint8_t, 5>,
                                               Scd30Error>
  encode_set_measurement_interval_s(std::uint16_t seconds) noexcept {
    if (seconds < kMinIntervalS || seconds > kMaxIntervalS)
      return std::unexpected(Scd30Error::OutOfRange);
    return encode_write(kMeasurementInterval.id, seconds);
  }

  [[nodiscard]] static constexpr std::expected<std::array<std::uint8_t, 5>,
                                               Scd30Error>
  encode_set_automatic_self_calibration(bool enabled) noexcept {
    return encode_write(kAutomaticSelfCalibration.id, enabled ? 1 : 0);
  }

  [[nodiscard]] static constexpr std::expected<std::array<std::uint8_t, 5>,
                                               Scd30Error>
  encode_set_forced_recalibration_ppm(std::uint16_t ppm) noexcept {
    if (ppm < kMinFrcPpm || ppm > kMaxFrcPpm)
      return std::unexpected(Scd30Error::OutOfRange);
    return encode_write(kForcedRecalibration.id, ppm);
  }

  // The interface description gives the unit and no range.
  [[nodiscard]] static constexpr std::expected<std::array<std::uint8_t, 5>,
                                               Scd30Error>
  encode_set_temperature_offset_centi_c(std::uint16_t centi_c) noexcept {
    return encode_write(kTemperatureOffset.id, centi_c);
  }

  // The interface description gives the unit and no upper bound.
  [[nodiscard]] static constexpr std::expected<std::array<std::uint8_t, 5>,
                                               Scd30Error>
  encode_set_altitude_m(std::uint16_t metres) noexcept {
    return encode_write(kAltitude.id, metres);
  }

  [[nodiscard]] static constexpr std::expected<std::uint16_t, Scd30Error>
  decode_word(std::span<const std::uint8_t, 3> bytes) noexcept {
    const std::array<std::uint8_t, 2> data{bytes[0], bytes[1]};
    if (sensirion_crc8(data) != bytes[2])
      return std::unexpected(Scd30Error::Crc);
    return static_cast<std::uint16_t>((bytes[0] << 8) | bytes[1]);
  }

  template <std::size_t N>
  [[nodiscard]] static constexpr std::expected<std::array<std::uint16_t, N>,
                                               Scd30Error>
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

private:
  [[nodiscard]] constexpr bool io_ready() const noexcept {
    return io_.write != nullptr && io_.read != nullptr &&
           io_.delay_ms != nullptr;
  }

  [[nodiscard]] std::expected<void, Scd30Error>
  send(Scd30Command command) noexcept {
    if (!io_ready())
      return std::unexpected(Scd30Error::IoUnset);
    if (!io_.write(io_.context, kAddress, encode_command(command.id)))
      return std::unexpected(Scd30Error::WriteNack);
    return {};
  }

  [[nodiscard]] std::expected<void, Scd30Error>
  send_encoded(const std::expected<std::array<std::uint8_t, 5>, Scd30Error>
                   &bytes) noexcept {
    if (!io_ready())
      return std::unexpected(Scd30Error::IoUnset);
    if (!bytes)
      return std::unexpected(bytes.error());
    if (!io_.write(io_.context, kAddress, *bytes))
      return std::unexpected(Scd30Error::WriteNack);
    return {};
  }

  // Write, a stop, the read delay, then a separate read transaction.
  template <std::size_t N>
  [[nodiscard]] std::expected<std::array<std::uint16_t, N>, Scd30Error>
  read_words(Scd30Command command) noexcept {
    if (const auto sent = send(command); !sent)
      return std::unexpected(sent.error());
    io_.delay_ms(io_.context, kReadDelayMs);
    std::array<std::uint8_t, N * 3> bytes{};
    if (!io_.read(io_.context, kAddress, bytes))
      return std::unexpected(Scd30Error::ReadNack);
    return decode_words<N>(std::span<const std::uint8_t, N * 3>(bytes));
  }

  Scd30Io io_;
};

[[nodiscard]] constexpr std::string_view
scd30_variant_name(Scd30Variant variant) noexcept {
  for (const auto &info : Scd30::kVariants)
    if (info.variant == variant)
      return info.name;
  return "unknown";
}

[[nodiscard]] constexpr Scd30Capabilities
scd30_capabilities(Scd30Variant variant) noexcept {
  for (const auto &info : Scd30::kVariants)
    if (info.variant == variant)
      return info.capabilities;
  return {};
}

} // namespace embedded_sensor_codecs
