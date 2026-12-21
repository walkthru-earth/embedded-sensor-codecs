#pragma once

// Sensirion SHT4x temperature and humidity sensors (SHT40, SHT41, SHT43,
// SHT45) over I2C, header only and bus agnostic. Written from the SHT4x
// datasheet version 7.3 (June 2026), sections 3.1 and 4.1 to 4.9 and tables
// 5, 8, 11 and 12. No Sensirion driver code is copied.
//
// Framing (datasheet 4.1 to 4.5). A command is one byte. Every reply is two
// 2-byte words, each followed by a CRC-8 (polynomial 0x31, init 0xFF). The
// sensor does not stretch the clock. It NACKs the read header while it is
// still busy, and it deletes a reply after the first acknowledged read
// header.
//
// The members differ only in accuracy and in the address they were ordered
// with (tables 11 and 12). They share every command and both formulas, and
// nothing on the bus tells them apart, so identify() reports the family with
// the member unknown (Sht4xVariant::Sht4x). A board that knows its member can
// record it with the other values.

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
enum class Sht4xVariant : std::uint8_t {
  Sht4x = 1, // an SHT4x, member unknown. The only value identify() returns
  Sht40 = 2,
  Sht41 = 3,
  Sht43 = 4,
  Sht45 = 5,
};

[[nodiscard]] constexpr std::string_view
sht4x_variant_name(Sht4xVariant variant) noexcept {
  switch (variant) {
  case Sht4xVariant::Sht4x:
    return "SHT4x";
  case Sht4xVariant::Sht40:
    return "SHT40";
  case Sht4xVariant::Sht41:
    return "SHT41";
  case Sht4xVariant::Sht43:
    return "SHT43";
  case Sht4xVariant::Sht45:
    return "SHT45";
  }
  return "unknown";
}

// Every member measures temperature and humidity, datasheet section 2.
[[nodiscard]] constexpr ClimateCapabilities
sht4x_capabilities(Sht4xVariant) noexcept {
  return {.temperature_c = true, .relative_humidity_percent = true};
}

enum class [[nodiscard]] Sht4xError : std::uint8_t {
  IoUnset = 1,    // a callback is missing, no bus traffic at all
  BadAddress = 2, // not 0x44, 0x45 or 0x46, no bus traffic
  WriteNack = 3,  // the command write failed, sensor absent
  ReadNack = 4,   // the read failed, sensor busy or absent
  Crc = 5,        // a received word failed its CRC-8
  // identify() read two different serial numbers back to back, so the first
  // reply was not a serial number
  Unstable = 6,
};

[[nodiscard]] constexpr const char *
sht4x_error_name(Sht4xError error) noexcept {
  switch (error) {
  case Sht4xError::IoUnset:
    return "io-unset";
  case Sht4xError::BadAddress:
    return "bad-address";
  case Sht4xError::WriteNack:
    return "write-nack";
  case Sht4xError::ReadNack:
    return "read-nack";
  case Sht4xError::Crc:
    return "crc";
  case Sht4xError::Unstable:
    return "unstable";
  }
  return "unknown";
}

// One command byte and the longest time before its reply is ready.
struct Sht4xCommand {
  std::uint8_t id = 0;
  std::uint16_t wait_ms = 0;
};

// Measurement repeatability, datasheet table 8.
enum class Sht4xPrecision : std::uint8_t { High = 1, Medium = 2, Low = 3 };

// The three heater powers and two pulse lengths of datasheet table 9.
enum class Sht4xHeaterPower : std::uint8_t {
  Power200mW = 1,
  Power110mW = 2,
  Power20mW = 3,
};
enum class Sht4xHeaterPulse : std::uint8_t { Long1s = 1, Short100ms = 2 };

struct Sht4xIdentity {
  Sht4xVariant variant = Sht4xVariant::Sht4x;
  std::uint8_t address = 0;
  // 32-bit serial number, the two words of command 0x89 MSB first,
  // datasheet 4.7.
  std::uint32_t serial = 0;
};

// One measurement. Raw words are kept for provenance. The SHT4x has no
// invalid sentinel, so both values are always set after a good CRC.
// relative_humidity_percent is the formula value of datasheet 4.6 and may
// lie outside 0 to 100, see crop_relative_humidity_percent().
struct Sht4xValues {
  std::array<std::uint16_t, 2> raw{}; // temperature ticks, humidity ticks
  std::optional<float> temperature_c;
  std::optional<float> relative_humidity_percent;
};

class Sht4x {
public:
  // Datasheet tables 11 and 12, the letter A, B or C in the part number.
  static constexpr std::array<std::uint8_t, 3> kAddresses{0x44, 0x45, 0x46};

  // Datasheet table 5. Power-up and soft reset each take at most 1 ms.
  static constexpr std::uint32_t kPowerUpMs = 1;
  static constexpr std::uint32_t kSoftResetMs = 1;
  // The heater may be on for at most 10 % of the time, datasheet table 9.
  static constexpr std::uint8_t kHeaterMaxDutyPercent = 10;
  // The datasheet gives no reply time for the serial number command (4.7
  // and table 8). Sensirion's own embedded-i2c-sht4x driver waits 10 ms
  // after 0x89 (sht4x_i2c.c line 436 at commit 1b6d714), and so does
  // Adafruit_SHT4x (Adafruit_SHT4x.cpp line 99 at commit 76a06ed). This
  // header takes the same 10 ms. Only the number is taken, no code. A sensor
  // that is not ready NACKs the read, datasheet 4.1.
  static constexpr std::uint16_t kSerialWaitMs = 10;

  // Datasheet tables 5 and 8. Waits are the table 5 maximum rounded up. A
  // heater command waits the heater-on maximum plus the high repeatability
  // measurement maximum, because the sensor measures after the pulse,
  // datasheet 4.9.
  static constexpr Sht4xCommand kMeasureHigh{0xFD, 9};   // 8.3 ms
  static constexpr Sht4xCommand kMeasureMedium{0xF6, 5}; // 4.5 ms
  static constexpr Sht4xCommand kMeasureLow{0xE0, 2};    // 1.6 ms
  static constexpr Sht4xCommand kReadSerial{0x89, kSerialWaitMs};
  static constexpr Sht4xCommand kSoftReset{0x94, kSoftResetMs};
  static constexpr Sht4xCommand kHeater200mW1s{0x39, 1109};   // 1.1 s + 8.3 ms
  static constexpr Sht4xCommand kHeater200mW100ms{0x32, 119}; // 0.11 s + 8.3
  static constexpr Sht4xCommand kHeater110mW1s{0x2F, 1109};
  static constexpr Sht4xCommand kHeater110mW100ms{0x24, 119};
  static constexpr Sht4xCommand kHeater20mW1s{0x1E, 1109};
  static constexpr Sht4xCommand kHeater20mW100ms{0x15, 119};

  [[nodiscard]] static constexpr bool
  valid_address(std::uint8_t address) noexcept {
    for (const std::uint8_t known : kAddresses)
      if (known == address)
        return true;
    return false;
  }

  [[nodiscard]] static constexpr Sht4xCommand
  measure_command(Sht4xPrecision precision) noexcept {
    switch (precision) {
    case Sht4xPrecision::High:
      return kMeasureHigh;
    case Sht4xPrecision::Medium:
      return kMeasureMedium;
    case Sht4xPrecision::Low:
      return kMeasureLow;
    }
    return kMeasureHigh;
  }

  // Encoder only. This driver never sends a heater command. A caller that
  // does writes the id, waits wait_ms and reads the 6-byte reply with
  // read_values(), keeping to kHeaterMaxDutyPercent. The heater draws up to
  // about 75 mA and must stay below 65 C ambient, datasheet 4.9.
  [[nodiscard]] static constexpr Sht4xCommand
  heater_command(Sht4xHeaterPower power, Sht4xHeaterPulse pulse) noexcept {
    const bool long_pulse = pulse == Sht4xHeaterPulse::Long1s;
    switch (power) {
    case Sht4xHeaterPower::Power200mW:
      return long_pulse ? kHeater200mW1s : kHeater200mW100ms;
    case Sht4xHeaterPower::Power110mW:
      return long_pulse ? kHeater110mW1s : kHeater110mW100ms;
    case Sht4xHeaterPower::Power20mW:
      return long_pulse ? kHeater20mW1s : kHeater20mW100ms;
    }
    return long_pulse ? kHeater20mW1s : kHeater20mW100ms;
  }

  // Temperature, datasheet 4.6 equation 2.
  [[nodiscard]] static constexpr float
  temperature_c(std::uint16_t ticks) noexcept {
    return -45.0f + 175.0f * static_cast<float>(ticks) / 65535.0f;
  }
  // Relative humidity, datasheet 4.6 equation 1, not cropped.
  [[nodiscard]] static constexpr float
  relative_humidity_percent(std::uint16_t ticks) noexcept {
    return -6.0f + 125.0f * static_cast<float>(ticks) / 65535.0f;
  }

  // Two words with their CRCs, datasheet 4.3 and 4.4.
  [[nodiscard]] static constexpr std::expected<std::array<std::uint16_t, 2>,
                                               Sht4xError>
  decode_words(std::span<const std::uint8_t, 6> bytes) noexcept {
    std::array<std::uint16_t, 2> words{};
    for (std::size_t i = 0; i < 2; ++i) {
      const std::array<std::uint8_t, 2> word{bytes[i * 3], bytes[i * 3 + 1]};
      if (sensirion_crc8(word) != bytes[i * 3 + 2])
        return std::unexpected(Sht4xError::Crc);
      words[i] = static_cast<std::uint16_t>((word[0] << 8) | word[1]);
    }
    return words;
  }

  // A measurement reply, temperature word first, datasheet 4.3.
  [[nodiscard]] static constexpr std::expected<Sht4xValues, Sht4xError>
  decode_measurement(std::span<const std::uint8_t, 6> bytes) noexcept {
    const auto words = decode_words(bytes);
    if (!words)
      return std::unexpected(words.error());
    return Sht4xValues{
        .raw = *words,
        .temperature_c = temperature_c((*words)[0]),
        .relative_humidity_percent = relative_humidity_percent((*words)[1]),
    };
  }

  // A serial number reply, datasheet 4.7.
  [[nodiscard]] static constexpr std::expected<std::uint32_t, Sht4xError>
  decode_serial(std::span<const std::uint8_t, 6> bytes) noexcept {
    const auto words = decode_words(bytes);
    if (!words)
      return std::unexpected(words.error());
    return (static_cast<std::uint32_t>((*words)[0]) << 16) | (*words)[1];
  }

  // Reads the serial number twice and returns it when both replies pass
  // their CRC and agree. Four transactions, all reads of the identity, no
  // configuration is touched.
  //
  // Why twice. A reply holds a measurement only until its first read,
  // datasheet 4.1, while a serial number reads the same every time. A
  // measurement left unread by a crashed caller would pass the CRC once,
  // never twice.
  //
  // What the 0x89 byte does to other parts that can sit at 0x44 or 0x45.
  // An SHT3x takes only 16-bit commands, datasheet SHT3x-DIS version 7
  // section 4, so a lone 0x89 is no command. Its datasheet does not say what
  // it does with one. It may set the status bit "last command not
  // processed" (table 18), which is a flag, not configuration. A TI INA219
  // (0x40 to 0x4F, datasheet SBOS448G table 1) takes 0x89 as its register
  // pointer. Its registers are 00h to 05h, so 0x89 names none and nothing is
  // written, but the datasheet does not say what the following read
  // returns. The CRC and the second read refuse such a reply.
  // climate_identify.h holds the order that tells an SHT3x from an SHT4x.
  [[nodiscard]] static std::expected<Sht4xIdentity, Sht4xError>
  identify(const ClimateIo &io, std::uint8_t address) noexcept {
    if (!climate_io_ready(io))
      return std::unexpected(Sht4xError::IoUnset);
    if (!valid_address(address))
      return std::unexpected(Sht4xError::BadAddress);
    const auto first = read_serial_once(io, address);
    if (!first)
      return std::unexpected(first.error());
    const auto second = read_serial_once(io, address);
    if (!second)
      return std::unexpected(second.error());
    if (*first != *second)
      return std::unexpected(Sht4xError::Unstable);
    return Sht4xIdentity{
        .variant = Sht4xVariant::Sht4x, .address = address, .serial = *first};
  }

  // Borrows `io` for the driver's life.
  constexpr Sht4x(const ClimateIo &io, std::uint8_t address) noexcept
      : io_(io), address_(address) {}

  // Writes the measure command, waits its time and reads the reply.
  [[nodiscard]] std::expected<Sht4xValues, Sht4xError>
  measure(Sht4xPrecision precision = Sht4xPrecision::High) noexcept {
    if (const auto ready = check(); !ready)
      return std::unexpected(ready.error());
    const Sht4xCommand command = measure_command(precision);
    if (const auto sent = send(io_, address_, command); !sent)
      return std::unexpected(sent.error());
    return read_values();
  }

  // Reads a 6-byte measurement reply, for a caller that sent the command
  // itself, such as a heater command.
  [[nodiscard]] std::expected<Sht4xValues, Sht4xError> read_values() noexcept {
    if (const auto ready = check(); !ready)
      return std::unexpected(ready.error());
    std::array<std::uint8_t, 6> bytes{};
    if (!io_.read(io_.context, address_, bytes))
      return std::unexpected(Sht4xError::ReadNack);
    return decode_measurement(bytes);
  }

  [[nodiscard]] std::expected<std::uint32_t, Sht4xError>
  read_serial() noexcept {
    if (const auto ready = check(); !ready)
      return std::unexpected(ready.error());
    return read_serial_once(io_, address_);
  }

  // Soft reset, datasheet 4.8, then waits kSoftResetMs.
  [[nodiscard]] std::expected<void, Sht4xError> soft_reset() noexcept {
    if (const auto ready = check(); !ready)
      return std::unexpected(ready.error());
    return send(io_, address_, kSoftReset);
  }

private:
  [[nodiscard]] constexpr std::expected<void, Sht4xError>
  check() const noexcept {
    if (!climate_io_ready(io_))
      return std::unexpected(Sht4xError::IoUnset);
    if (!valid_address(address_))
      return std::unexpected(Sht4xError::BadAddress);
    return {};
  }

  [[nodiscard]] static std::expected<void, Sht4xError>
  send(const ClimateIo &io, std::uint8_t address,
       Sht4xCommand command) noexcept {
    const std::array<std::uint8_t, 1> byte{command.id};
    if (!io.write(io.context, address, byte))
      return std::unexpected(Sht4xError::WriteNack);
    io.delay_ms(io.context, command.wait_ms);
    return {};
  }

  [[nodiscard]] static std::expected<std::uint32_t, Sht4xError>
  read_serial_once(const ClimateIo &io, std::uint8_t address) noexcept {
    if (const auto sent = send(io, address, kReadSerial); !sent)
      return std::unexpected(sent.error());
    std::array<std::uint8_t, 6> bytes{};
    if (!io.read(io.context, address, bytes))
      return std::unexpected(Sht4xError::ReadNack);
    return decode_serial(bytes);
  }

  ClimateIo io_;
  std::uint8_t address_;
};

} // namespace embedded_sensor_codecs
