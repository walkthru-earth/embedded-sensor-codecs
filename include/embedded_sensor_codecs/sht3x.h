#pragma once

// Sensirion SHT3x-DIS temperature and humidity sensors (SHT30, SHT31, SHT35)
// over I2C, header only and bus agnostic. Written from the SHT3x-DIS
// datasheet version 7 (December 2022), sections 2.2, 3.4 and 4.1 to 4.13,
// and the application note "SHT3x Electronic Identification Code" version 3
// (January 2023). No Sensirion driver code is copied.
//
// Framing (datasheet 4). A command is 16 bits sent MSB first, with no CRC
// byte. Every reply word is two bytes, MSB first, followed by a CRC-8
// (polynomial 0x31, init 0xFF). After a command the sensor needs at least
// 1 ms before the next one. With the commands used here (no clock
// stretching) the sensor NACKs the read header while no data is ready,
// datasheet 4.4.
//
// The members differ in accuracy only. Nothing on the bus tells them apart,
// so identify() reports the family with the member unknown
// (Sht3xVariant::Sht3x).

#include "embedded_sensor_codecs/climate_common.h"
#include "embedded_sensor_codecs/sensirion_crc.h"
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
enum class Sht3xVariant : std::uint8_t {
  Sht3x = 1, // an SHT3x, member unknown. The only value identify() returns
  Sht30 = 2,
  Sht31 = 3,
  Sht35 = 4,
};

[[nodiscard]] constexpr std::string_view
sht3x_variant_name(Sht3xVariant variant) noexcept {
  switch (variant) {
  case Sht3xVariant::Sht3x:
    return "SHT3x";
  case Sht3xVariant::Sht30:
    return "SHT30";
  case Sht3xVariant::Sht31:
    return "SHT31";
  case Sht3xVariant::Sht35:
    return "SHT35";
  }
  return "unknown";
}

// Every member measures temperature and humidity, datasheet section 1.
[[nodiscard]] constexpr ClimateCapabilities
sht3x_capabilities(Sht3xVariant) noexcept {
  return {.temperature_c = true, .relative_humidity_percent = true};
}

enum class [[nodiscard]] Sht3xError : std::uint8_t {
  IoUnset = 1,    // a callback is missing, no bus traffic at all
  BadAddress = 2, // not 0x44 or 0x45, no bus traffic
  WriteNack = 3,  // the command write failed, sensor absent or busy
  ReadNack = 4,   // the read failed, no data ready or sensor absent
  Crc = 5,        // a received word failed its CRC-8
  // identify() read two different serial numbers back to back, so the first
  // reply was not a serial number
  Unstable = 6,
};

[[nodiscard]] constexpr const char *
sht3x_error_name(Sht3xError error) noexcept {
  switch (error) {
  case Sht3xError::IoUnset:
    return "io-unset";
  case Sht3xError::BadAddress:
    return "bad-address";
  case Sht3xError::WriteNack:
    return "write-nack";
  case Sht3xError::ReadNack:
    return "read-nack";
  case Sht3xError::Crc:
    return "crc";
  case Sht3xError::Unstable:
    return "unstable";
  }
  return "unknown";
}

// One 16-bit command and the longest time before its reply is ready, or
// before the next command for a command with no reply.
struct Sht3xCommand {
  std::uint16_t id = 0;
  std::uint16_t wait_ms = 0;
};

enum class Sht3xRepeatability : std::uint8_t { High = 1, Medium = 2, Low = 3 };

// Periodic acquisition rates of datasheet table 10, in measurements per
// second.
enum class Sht3xRate : std::uint8_t {
  Mps0p5 = 1,
  Mps1 = 2,
  Mps2 = 3,
  Mps4 = 4,
  Mps10 = 5,
};

struct Sht3xIdentity {
  Sht3xVariant variant = Sht3xVariant::Sht3x;
  std::uint8_t address = 0;
  // 32-bit serial number SNB_3 to SNB_0, application note table 1.
  std::uint32_t serial = 0;
};

// One measurement. Raw words are kept for provenance. The SHT3x has no
// invalid sentinel, so both values are always set after a good CRC. The
// humidity formula of datasheet 4.13 stays inside 0 to 100 %RH.
struct Sht3xValues {
  std::array<std::uint16_t, 2> raw{}; // temperature ticks, humidity ticks
  std::optional<float> temperature_c;
  std::optional<float> relative_humidity_percent;
};

// Status register, datasheet 4.11 table 18.
struct Sht3xStatus {
  std::uint16_t raw = 0;

  static constexpr std::uint16_t kAlertPending = 1u << 15;
  static constexpr std::uint16_t kHeaterOn = 1u << 13;
  static constexpr std::uint16_t kHumidityAlert = 1u << 11;
  static constexpr std::uint16_t kTemperatureAlert = 1u << 10;
  static constexpr std::uint16_t kResetDetected = 1u << 4;
  static constexpr std::uint16_t kCommandFailed = 1u << 1;
  static constexpr std::uint16_t kWriteCrcFailed = 1u << 0;

  [[nodiscard]] constexpr bool alert_pending() const noexcept {
    return (raw & kAlertPending) != 0;
  }
  [[nodiscard]] constexpr bool heater_on() const noexcept {
    return (raw & kHeaterOn) != 0;
  }
  [[nodiscard]] constexpr bool reset_detected() const noexcept {
    return (raw & kResetDetected) != 0;
  }
  [[nodiscard]] constexpr bool command_failed() const noexcept {
    return (raw & kCommandFailed) != 0;
  }
  [[nodiscard]] constexpr bool write_crc_failed() const noexcept {
    return (raw & kWriteCrcFailed) != 0;
  }
};

class Sht3x {
public:
  // Datasheet table 8, ADDR pin low or high.
  static constexpr std::array<std::uint8_t, 2> kAddresses{0x44, 0x45};

  // Datasheet tables 4 and 5. The longer value of the two supply ranges,
  // rounded up to whole milliseconds.
  static constexpr std::uint32_t kPowerUpMs = 2;   // 1.5 ms below 2.4 V
  static constexpr std::uint32_t kSoftResetMs = 2; // 1.5 ms
  // Minimal wait after any command, datasheet section 4, and tIDLE of the
  // application note.
  static constexpr std::uint16_t kCommandGapMs = 1;

  // Single shot without clock stretching, datasheet table 9. Waits are the
  // larger maximum of tables 4 and 5, rounded up.
  static constexpr Sht3xCommand kMeasureHigh{0x2400, 16};  // 15.5 ms
  static constexpr Sht3xCommand kMeasureMedium{0x240B, 7}; // 6.5 ms
  static constexpr Sht3xCommand kMeasureLow{0x2416, 5};    // 4.5 ms
  // The same with clock stretching, table 9. This driver does not send them.
  static constexpr std::uint16_t kMeasureHighStretch = 0x2C06;
  static constexpr std::uint16_t kMeasureMediumStretch = 0x2C0D;
  static constexpr std::uint16_t kMeasureLowStretch = 0x2C10;
  // Datasheet 4.6 to 4.11.
  static constexpr Sht3xCommand kFetchData{0xE000, kCommandGapMs};
  static constexpr Sht3xCommand kArt{0x2B32, kCommandGapMs};
  static constexpr Sht3xCommand kBreak{0x3093, kCommandGapMs}; // takes 1 ms
  static constexpr Sht3xCommand kSoftReset{0x30A2, kSoftResetMs};
  static constexpr Sht3xCommand kReadStatus{0xF32D, kCommandGapMs};
  static constexpr Sht3xCommand kClearStatus{0x3041, kCommandGapMs};
  // Application note table 1, without clock stretching, then tIDLE 1 ms.
  static constexpr Sht3xCommand kReadSerial{0x3682, kCommandGapMs};
  static constexpr std::uint16_t kReadSerialStretch = 0x3780;
  // Heater, datasheet 4.10 table 16. Encoders only, this driver never sends
  // them. The heater is meant for plausibility checks only. The datasheet
  // gives its power (table 3, 3.6 to 33 mW) but no duty cycle or on-time
  // limit.
  static constexpr std::uint16_t kHeaterEnable = 0x306D;
  static constexpr std::uint16_t kHeaterDisable = 0x3066;

  [[nodiscard]] static constexpr bool
  valid_address(std::uint8_t address) noexcept {
    return address == kAddresses[0] || address == kAddresses[1];
  }

  [[nodiscard]] static constexpr Sht3xCommand
  single_shot_command(Sht3xRepeatability repeatability) noexcept {
    switch (repeatability) {
    case Sht3xRepeatability::High:
      return kMeasureHigh;
    case Sht3xRepeatability::Medium:
      return kMeasureMedium;
    case Sht3xRepeatability::Low:
      return kMeasureLow;
    }
    return kMeasureHigh;
  }

  // Periodic acquisition command, datasheet table 10. Read results with
  // fetch(), stop with stop_periodic(). Table 10 warns of self-heating at
  // 10 mps.
  [[nodiscard]] static constexpr Sht3xCommand
  periodic_command(Sht3xRate rate, Sht3xRepeatability repeatability) noexcept {
    // Rows are rates, columns high, medium, low.
    constexpr std::array<std::array<std::uint16_t, 3>, 5> kTable{{
        {0x2032, 0x2024, 0x202F},
        {0x2130, 0x2126, 0x212D},
        {0x2236, 0x2220, 0x222B},
        {0x2334, 0x2322, 0x2329},
        {0x2737, 0x2721, 0x272A},
    }};
    const std::size_t row = static_cast<std::size_t>(rate) - 1;
    const std::size_t column = static_cast<std::size_t>(repeatability) - 1;
    if (row >= kTable.size() || column >= kTable[0].size())
      return {.id = kTable[0][0], .wait_ms = kCommandGapMs};
    return {.id = kTable[row][column], .wait_ms = kCommandGapMs};
  }

  // Temperature, datasheet 4.13.
  [[nodiscard]] static constexpr float
  temperature_c(std::uint16_t ticks) noexcept {
    return -45.0f + 175.0f * static_cast<float>(ticks) / 65535.0f;
  }
  // Relative humidity, datasheet 4.13.
  [[nodiscard]] static constexpr float
  relative_humidity_percent(std::uint16_t ticks) noexcept {
    return 100.0f * static_cast<float>(ticks) / 65535.0f;
  }

  // N words with their CRCs, datasheet 4.12.
  template <std::size_t N>
  [[nodiscard]] static constexpr std::expected<std::array<std::uint16_t, N>,
                                               Sht3xError>
  decode_words(std::span<const std::uint8_t, N * 3> bytes) noexcept {
    std::array<std::uint16_t, N> words{};
    for (std::size_t i = 0; i < N; ++i) {
      const std::array<std::uint8_t, 2> word{bytes[i * 3], bytes[i * 3 + 1]};
      if (sensirion_crc8(word) != bytes[i * 3 + 2])
        return std::unexpected(Sht3xError::Crc);
      words[i] = static_cast<std::uint16_t>((word[0] << 8) | word[1]);
    }
    return words;
  }

  // A measurement reply, temperature word first, datasheet 4.4.
  [[nodiscard]] static constexpr std::expected<Sht3xValues, Sht3xError>
  decode_measurement(std::span<const std::uint8_t, 6> bytes) noexcept {
    const auto words = decode_words<2>(bytes);
    if (!words)
      return std::unexpected(words.error());
    return Sht3xValues{
        .raw = *words,
        .temperature_c = temperature_c((*words)[0]),
        .relative_humidity_percent = relative_humidity_percent((*words)[1]),
    };
  }

  // A serial number reply, application note table 1.
  [[nodiscard]] static constexpr std::expected<std::uint32_t, Sht3xError>
  decode_serial(std::span<const std::uint8_t, 6> bytes) noexcept {
    const auto words = decode_words<2>(bytes);
    if (!words)
      return std::unexpected(words.error());
    return (static_cast<std::uint32_t>((*words)[0]) << 16) | (*words)[1];
  }

  // Reads the serial number twice with 0x3682 and returns it when both
  // replies pass their CRC and agree. Four transactions, no configuration is
  // touched. A sensor left in periodic mode may refuse it, datasheet 4.8
  // asks for a break first, which this does not send.
  //
  // Why twice. A part that held an unread measurement could hand it out on
  // the first read with good CRCs. A measurement is gone after one read,
  // datasheet 4.6 and SHT4x datasheet 4.1, while a serial number reads the
  // same every time.
  //
  // What 0x36 0x82 does to other parts that can sit at 0x44 or 0x45. Neither
  // byte is an SHT4x command (SHT4x datasheet version 7.3 table 8), and that
  // datasheet does not say what an SHT4x does with them. A TI INA219 (0x40
  // to 0x4F, datasheet SBOS448G table 1) takes 0x36 as its register pointer
  // and 0x82 as the first of two data bytes. 0x36 names no register (00h to
  // 05h), and the second data byte never comes, so no register is written.
  // The CRC and the second read refuse whatever such a part returns.
  // climate_identify.h holds the order that tells an SHT3x from an SHT4x.
  [[nodiscard]] static std::expected<Sht3xIdentity, Sht3xError>
  identify(const ClimateIo &io, std::uint8_t address) noexcept {
    if (!climate_io_ready(io))
      return std::unexpected(Sht3xError::IoUnset);
    if (!valid_address(address))
      return std::unexpected(Sht3xError::BadAddress);
    const auto first = read_serial_once(io, address);
    if (!first)
      return std::unexpected(first.error());
    const auto second = read_serial_once(io, address);
    if (!second)
      return std::unexpected(second.error());
    if (*first != *second)
      return std::unexpected(Sht3xError::Unstable);
    return Sht3xIdentity{
        .variant = Sht3xVariant::Sht3x, .address = address, .serial = *first};
  }

  // Borrows `io` for the driver's life.
  constexpr Sht3x(const ClimateIo &io, std::uint8_t address) noexcept
      : io_(io), address_(address) {}

  // Single shot measurement without clock stretching, datasheet 4.3.
  [[nodiscard]] std::expected<Sht3xValues, Sht3xError> measure(
      Sht3xRepeatability repeatability = Sht3xRepeatability::High) noexcept {
    if (const auto sent = send(single_shot_command(repeatability)); !sent)
      return std::unexpected(sent.error());
    return read_measurement();
  }

  // Starts periodic acquisition, datasheet 4.5.
  [[nodiscard]] std::expected<void, Sht3xError>
  start_periodic(Sht3xRate rate, Sht3xRepeatability repeatability) noexcept {
    return send(periodic_command(rate, repeatability));
  }

  // Starts periodic acquisition at 4 Hz with accelerated response time,
  // datasheet 4.7.
  [[nodiscard]] std::expected<void, Sht3xError> start_art() noexcept {
    return send(kArt);
  }

  // Fetch Data, datasheet 4.6. ReadNack when no new result is ready. The
  // sensor clears its result after this read.
  [[nodiscard]] std::expected<Sht3xValues, Sht3xError> fetch() noexcept {
    if (const auto sent = send(kFetchData); !sent)
      return std::unexpected(sent.error());
    return read_measurement();
  }

  // Break, datasheet 4.8. Back to single shot mode.
  [[nodiscard]] std::expected<void, Sht3xError> stop_periodic() noexcept {
    return send(kBreak);
  }

  [[nodiscard]] std::expected<Sht3xStatus, Sht3xError> read_status() noexcept {
    if (const auto sent = send(kReadStatus); !sent)
      return std::unexpected(sent.error());
    std::array<std::uint8_t, 3> bytes{};
    if (!io_.read(io_.context, address_, bytes))
      return std::unexpected(Sht3xError::ReadNack);
    const auto words = decode_words<1>(bytes);
    if (!words)
      return std::unexpected(words.error());
    return Sht3xStatus{.raw = (*words)[0]};
  }

  // Clears the flags in bits 15, 11, 10 and 4, datasheet table 19.
  [[nodiscard]] std::expected<void, Sht3xError> clear_status() noexcept {
    return send(kClearStatus);
  }

  [[nodiscard]] std::expected<std::uint32_t, Sht3xError>
  read_serial() noexcept {
    if (const auto ready = check(); !ready)
      return std::unexpected(ready.error());
    return read_serial_once(io_, address_);
  }

  // Soft reset, datasheet 4.9 table 14. Idle state only.
  [[nodiscard]] std::expected<void, Sht3xError> soft_reset() noexcept {
    return send(kSoftReset);
  }

private:
  [[nodiscard]] constexpr std::expected<void, Sht3xError>
  check() const noexcept {
    if (!climate_io_ready(io_))
      return std::unexpected(Sht3xError::IoUnset);
    if (!valid_address(address_))
      return std::unexpected(Sht3xError::BadAddress);
    return {};
  }

  [[nodiscard]] static std::expected<void, Sht3xError>
  send_to(const ClimateIo &io, std::uint8_t address,
          Sht3xCommand command) noexcept {
    const std::array<std::uint8_t, 2> bytes{
        static_cast<std::uint8_t>(command.id >> 8),
        static_cast<std::uint8_t>(command.id & 0xFFu)};
    if (!io.write(io.context, address, bytes))
      return std::unexpected(Sht3xError::WriteNack);
    io.delay_ms(io.context, command.wait_ms);
    return {};
  }

  [[nodiscard]] std::expected<void, Sht3xError>
  send(Sht3xCommand command) noexcept {
    if (const auto ready = check(); !ready)
      return std::unexpected(ready.error());
    return send_to(io_, address_, command);
  }

  [[nodiscard]] std::expected<Sht3xValues, Sht3xError>
  read_measurement() noexcept {
    std::array<std::uint8_t, 6> bytes{};
    if (!io_.read(io_.context, address_, bytes))
      return std::unexpected(Sht3xError::ReadNack);
    return decode_measurement(bytes);
  }

  [[nodiscard]] static std::expected<std::uint32_t, Sht3xError>
  read_serial_once(const ClimateIo &io, std::uint8_t address) noexcept {
    if (const auto sent = send_to(io, address, kReadSerial); !sent)
      return std::unexpected(sent.error());
    std::array<std::uint8_t, 6> bytes{};
    if (!io.read(io.context, address, bytes))
      return std::unexpected(Sht3xError::ReadNack);
    return decode_serial(bytes);
  }

  ClimateIo io_;
  std::uint8_t address_;
};

} // namespace embedded_sensor_codecs
