#pragma once

// Texas Instruments HDC1080 temperature and humidity sensor over I2C at
// 0x40, header only and bus agnostic. Written from the HDC1080 datasheet
// SNAS672A (November 2015, revised January 2016), sections 7.5, 8.5 and
// 8.6, tables 1 to 9. No TI driver code is copied.
//
// Framing (8.5.1.2). The part is register addressed. A write starts with a
// pointer byte. A read returns the register the last pointer names, MSB
// first. There is no CRC. A read NACKs until a triggered result is ready
// (8.5.1.3).
//
// The HDC1050 datasheet SNAS658C gives the same manufacturer id 0x5449 and
// device id 0x1050, so nothing on the bus tells the two apart and identify()
// reports Hdc1080Variant::Hdc1080Compatible.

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
enum class Hdc1080Variant : std::uint8_t {
  Hdc1080Compatible = 1, // HDC1080 or HDC1050. The only value identify gives
  Hdc1080 = 2,
  Hdc1050 = 3,
};

[[nodiscard]] constexpr std::string_view
hdc1080_variant_name(Hdc1080Variant variant) noexcept {
  switch (variant) {
  case Hdc1080Variant::Hdc1080Compatible:
    return "HDC1080-compatible";
  case Hdc1080Variant::Hdc1080:
    return "HDC1080";
  case Hdc1080Variant::Hdc1050:
    return "HDC1050";
  }
  return "unknown";
}

// Both measure temperature and humidity, datasheet section 1.
[[nodiscard]] constexpr ClimateCapabilities
hdc1080_capabilities(Hdc1080Variant) noexcept {
  return {.temperature_c = true, .relative_humidity_percent = true};
}

enum class [[nodiscard]] Hdc1080Error : std::uint8_t {
  IoUnset = 1,   // a callback is missing, no bus traffic at all
  WriteNack = 2, // the pointer or register write failed
  ReadNack = 3,  // the read failed, result not ready or part absent
  // identify() read a device id other than 0x1050 or a manufacturer id
  // other than 0x5449
  Unrecognized = 4,
};

[[nodiscard]] constexpr const char *
hdc1080_error_name(Hdc1080Error error) noexcept {
  switch (error) {
  case Hdc1080Error::IoUnset:
    return "io-unset";
  case Hdc1080Error::WriteNack:
    return "write-nack";
  case Hdc1080Error::ReadNack:
    return "read-nack";
  case Hdc1080Error::Unrecognized:
    return "unrecognized";
  }
  return "unknown";
}

enum class Hdc1080TemperatureResolution : std::uint8_t {
  Bits14 = 1,
  Bits11 = 2,
};
enum class Hdc1080HumidityResolution : std::uint8_t {
  Bits14 = 1,
  Bits11 = 2,
  Bits8 = 3,
};

// Configuration register 0x02, datasheet table 4.
struct Hdc1080Config {
  std::uint16_t raw = 0x1000; // reset value, sequence mode, 14 bit both

  static constexpr std::uint16_t kReset = 1u << 15;
  static constexpr std::uint16_t kHeater = 1u << 13;
  static constexpr std::uint16_t kSequence = 1u << 12;
  static constexpr std::uint16_t kBatteryLow = 1u << 11; // below 2.8 V
  static constexpr std::uint16_t kTemperature11Bit = 1u << 10;
  static constexpr std::uint16_t kHumidityMask = 3u << 8;

  // Encoder. Bits 14 and 7 to 0 are reserved and must be 0, the reset and
  // battery bits are left 0. The heater runs only while measuring (8.3.3).
  // The datasheet gives no duty cycle or on-time limit for it.
  [[nodiscard]] static constexpr Hdc1080Config
  encode(bool heater, bool sequence, Hdc1080TemperatureResolution temperature,
         Hdc1080HumidityResolution humidity) noexcept {
    std::uint16_t raw = 0;
    if (heater)
      raw |= kHeater;
    if (sequence)
      raw |= kSequence;
    if (temperature == Hdc1080TemperatureResolution::Bits11)
      raw |= kTemperature11Bit;
    if (humidity == Hdc1080HumidityResolution::Bits11)
      raw |= 1u << 8;
    else if (humidity == Hdc1080HumidityResolution::Bits8)
      raw |= 2u << 8;
    return {.raw = raw};
  }

  [[nodiscard]] constexpr bool heater_on() const noexcept {
    return (raw & kHeater) != 0;
  }
  [[nodiscard]] constexpr bool sequence() const noexcept {
    return (raw & kSequence) != 0;
  }
  [[nodiscard]] constexpr bool battery_low() const noexcept {
    return (raw & kBatteryLow) != 0;
  }
  [[nodiscard]] constexpr Hdc1080TemperatureResolution
  temperature_resolution() const noexcept {
    return (raw & kTemperature11Bit) != 0
               ? Hdc1080TemperatureResolution::Bits11
               : Hdc1080TemperatureResolution::Bits14;
  }
  // The value 11 in bits 9 and 8 is not listed in table 4 and reads as
  // 14 bit here.
  [[nodiscard]] constexpr Hdc1080HumidityResolution
  humidity_resolution() const noexcept {
    switch ((raw & kHumidityMask) >> 8) {
    case 1:
      return Hdc1080HumidityResolution::Bits11;
    case 2:
      return Hdc1080HumidityResolution::Bits8;
    default:
      return Hdc1080HumidityResolution::Bits14;
    }
  }
};

struct Hdc1080Identity {
  Hdc1080Variant variant = Hdc1080Variant::Hdc1080Compatible;
  std::uint16_t manufacturer_id = 0;
  std::uint16_t device_id = 0;
  // Registers 0xFB, 0xFC and 0xFD hold serial bits 40 to 25, 24 to 9 and 8
  // to 0 (tables 5 to 7), 41 bits in all.
  std::uint64_t serial = 0;
};

// One measurement. Both result registers keep their two low bits at 0
// (tables 2 and 3). A word with either bit set is not a result, so its
// value stays empty and the raw word is kept.
struct Hdc1080Values {
  std::array<std::uint16_t, 2> raw{}; // temperature, humidity
  std::optional<float> temperature_c;
  std::optional<float> relative_humidity_percent;
};

class Hdc1080 {
public:
  // Datasheet 8.5.1.1, the only address.
  static constexpr std::array<std::uint8_t, 1> kAddresses{0x40};
  static constexpr std::uint8_t kAddress = 0x40;

  // Register map, datasheet table 1.
  static constexpr std::uint8_t kTemperatureRegister = 0x00;
  static constexpr std::uint8_t kHumidityRegister = 0x01;
  static constexpr std::uint8_t kConfigRegister = 0x02;
  static constexpr std::uint8_t kSerialHighRegister = 0xFB;
  static constexpr std::uint8_t kSerialMidRegister = 0xFC;
  static constexpr std::uint8_t kSerialLowRegister = 0xFD;
  static constexpr std::uint8_t kManufacturerRegister = 0xFE;
  static constexpr std::uint8_t kDeviceIdRegister = 0xFF;
  static constexpr std::uint16_t kManufacturerId = 0x5449; // tables 8 and 9
  static constexpr std::uint16_t kDeviceId = 0x1050;

  // Start-up, datasheet 7.5 tSTART maximum and 8.5.1.
  static constexpr std::uint32_t kStartUpMs = 15;

  // Conversion times, datasheet 7.5. The datasheet gives typical values
  // only: humidity 6.50, 3.85, 2.50 ms (14, 11, 8 bit), temperature 6.35,
  // 3.65 ms (14, 11 bit). The wait used here is the typical sum rounded up
  // plus 2 ms, a project choice. A read before the result is ready NACKs,
  // so read_result() can be called again.
  [[nodiscard]] static constexpr std::uint16_t
  conversion_wait_ms(Hdc1080TemperatureResolution temperature,
                     Hdc1080HumidityResolution humidity) noexcept {
    // Hundredths of a millisecond.
    const std::uint32_t t =
        temperature == Hdc1080TemperatureResolution::Bits11 ? 365u : 635u;
    std::uint32_t h = 650u;
    if (humidity == Hdc1080HumidityResolution::Bits11)
      h = 385u;
    else if (humidity == Hdc1080HumidityResolution::Bits8)
      h = 250u;
    return static_cast<std::uint16_t>((t + h + 99u) / 100u + 2u);
  }

  // Temperature, datasheet 8.6.1.
  [[nodiscard]] static constexpr float
  temperature_c(std::uint16_t word) noexcept {
    return static_cast<float>(word) / 65536.0f * 165.0f - 40.0f;
  }
  // Relative humidity, datasheet 8.6.2.
  [[nodiscard]] static constexpr float
  relative_humidity_percent(std::uint16_t word) noexcept {
    return static_cast<float>(word) / 65536.0f * 100.0f;
  }

  // The 4-byte sequence mode reply, temperature first (8.5.1.3 step 4).
  [[nodiscard]] static constexpr Hdc1080Values
  decode_measurement(std::span<const std::uint8_t, 4> bytes) noexcept {
    const auto t = static_cast<std::uint16_t>((bytes[0] << 8) | bytes[1]);
    const auto h = static_cast<std::uint16_t>((bytes[2] << 8) | bytes[3]);
    Hdc1080Values values{.raw = {t, h},
                         .temperature_c = std::nullopt,
                         .relative_humidity_percent = std::nullopt};
    if ((t & 0x0003u) == 0)
      values.temperature_c = temperature_c(t);
    if ((h & 0x0003u) == 0)
      values.relative_humidity_percent = relative_humidity_percent(h);
    return values;
  }

  [[nodiscard]] static constexpr std::uint64_t
  serial_from_registers(std::uint16_t high, std::uint16_t mid,
                        std::uint16_t low) noexcept {
    return (static_cast<std::uint64_t>(high) << 25) |
           (static_cast<std::uint64_t>(mid) << 9) |
           static_cast<std::uint64_t>(low >> 7);
  }

  // Reads the device id, then the manufacturer id, then the serial number.
  // Read only, nothing is configured. Each read is a pointer write then a
  // 2-byte read, so this is ten transactions on an HDC1080 and two on any
  // other part.
  //
  // The order matters on a bus where an SHT2x, HTU21D or Si70xx may also
  // answer 0x40. 0xFE is their soft reset command (SHT21 datasheet table 6,
  // Si7021-A20 table 11), so it is sent only after register 0xFF read
  // 0x1050. The SHT2x and Si70xx documents do not list 0xFF, 0xFB, 0xFC
  // alone or 0xFD as commands and do not say what those parts do with them.
  // A TI INA219 (SBOS448G) takes 0xFF as a pointer to no register and
  // writes nothing. climate_identify.h asks the SHT2x family first and is
  // the safer entry point on a shared address.
  [[nodiscard]] static std::expected<Hdc1080Identity, Hdc1080Error>
  identify(const ClimateIo &io) noexcept {
    if (!climate_io_ready(io))
      return std::unexpected(Hdc1080Error::IoUnset);
    const auto device = read_register_at(io, kDeviceIdRegister);
    if (!device)
      return std::unexpected(device.error());
    if (*device != kDeviceId)
      return std::unexpected(Hdc1080Error::Unrecognized);
    const auto manufacturer = read_register_at(io, kManufacturerRegister);
    if (!manufacturer)
      return std::unexpected(manufacturer.error());
    if (*manufacturer != kManufacturerId)
      return std::unexpected(Hdc1080Error::Unrecognized);
    std::array<std::uint16_t, 3> serial{};
    constexpr std::array<std::uint8_t, 3> kSerialRegisters{
        kSerialHighRegister, kSerialMidRegister, kSerialLowRegister};
    for (std::size_t i = 0; i < serial.size(); ++i) {
      const auto word = read_register_at(io, kSerialRegisters[i]);
      if (!word)
        return std::unexpected(word.error());
      serial[i] = *word;
    }
    return Hdc1080Identity{
        .variant = Hdc1080Variant::Hdc1080Compatible,
        .manufacturer_id = *manufacturer,
        .device_id = *device,
        .serial = serial_from_registers(serial[0], serial[1], serial[2]),
    };
  }

  // Borrows `io` for the driver's life.
  constexpr explicit Hdc1080(const ClimateIo &io) noexcept : io_(io) {}

  // Sequence mode measurement (MODE bit set, the reset value). Writes the
  // pointer 0x00 to trigger, waits and reads both results. The resolutions
  // must match the configuration register.
  [[nodiscard]] std::expected<Hdc1080Values, Hdc1080Error>
  measure(Hdc1080TemperatureResolution temperature =
              Hdc1080TemperatureResolution::Bits14,
          Hdc1080HumidityResolution humidity =
              Hdc1080HumidityResolution::Bits14) noexcept {
    if (!climate_io_ready(io_))
      return std::unexpected(Hdc1080Error::IoUnset);
    const std::array<std::uint8_t, 1> pointer{kTemperatureRegister};
    if (!io_.write(io_.context, kAddress, pointer))
      return std::unexpected(Hdc1080Error::WriteNack);
    io_.delay_ms(io_.context, conversion_wait_ms(temperature, humidity));
    return read_result();
  }

  // Reads the 4-byte result of the last trigger. ReadNack while not ready.
  [[nodiscard]] std::expected<Hdc1080Values, Hdc1080Error>
  read_result() noexcept {
    if (!climate_io_ready(io_))
      return std::unexpected(Hdc1080Error::IoUnset);
    std::array<std::uint8_t, 4> bytes{};
    if (!io_.read(io_.context, kAddress, bytes))
      return std::unexpected(Hdc1080Error::ReadNack);
    return decode_measurement(bytes);
  }

  [[nodiscard]] std::expected<Hdc1080Config, Hdc1080Error>
  read_config() noexcept {
    if (!climate_io_ready(io_))
      return std::unexpected(Hdc1080Error::IoUnset);
    const auto word = read_register_at(io_, kConfigRegister);
    if (!word)
      return std::unexpected(word.error());
    return Hdc1080Config{.raw = *word};
  }

  // Bits write_config() may set, table 4. Reserved bits 14 and 7 to 0 must
  // be 0. RST (bit 15) is left out so that a raw value read back or built
  // by hand can never reset the part, use soft_reset() for that. BTST (bit
  // 11) is read only and is masked off as well.
  static constexpr std::uint16_t kConfigWritableMask = 0x3700;

  // Writes the configuration register, heater, mode and resolutions only.
  [[nodiscard]] std::expected<void, Hdc1080Error>
  write_config(Hdc1080Config config) noexcept {
    if (!climate_io_ready(io_))
      return std::unexpected(Hdc1080Error::IoUnset);
    return write_config_word(
        static_cast<std::uint16_t>(config.raw & kConfigWritableMask));
  }

  // Software reset, RST bit 15 of the configuration register (table 4). The
  // bit clears itself and every other configuration bit returns to its
  // reset value. The datasheet gives no time for it, so this waits
  // kStartUpMs, the power-up time, a project choice.
  [[nodiscard]] std::expected<void, Hdc1080Error> soft_reset() noexcept {
    if (!climate_io_ready(io_))
      return std::unexpected(Hdc1080Error::IoUnset);
    if (const auto written = write_config_word(Hdc1080Config::kReset); !written)
      return written;
    io_.delay_ms(io_.context, kStartUpMs);
    return {};
  }

private:
  [[nodiscard]] std::expected<void, Hdc1080Error>
  write_config_word(std::uint16_t raw) noexcept {
    const std::array<std::uint8_t, 3> bytes{
        kConfigRegister, static_cast<std::uint8_t>(raw >> 8),
        static_cast<std::uint8_t>(raw & 0xFFu)};
    if (!io_.write(io_.context, kAddress, bytes))
      return std::unexpected(Hdc1080Error::WriteNack);
    return {};
  }

  [[nodiscard]] static std::expected<std::uint16_t, Hdc1080Error>
  read_register_at(const ClimateIo &io, std::uint8_t reg) noexcept {
    const std::array<std::uint8_t, 1> pointer{reg};
    if (!io.write(io.context, kAddress, pointer))
      return std::unexpected(Hdc1080Error::WriteNack);
    std::array<std::uint8_t, 2> bytes{};
    if (!io.read(io.context, kAddress, bytes))
      return std::unexpected(Hdc1080Error::ReadNack);
    return static_cast<std::uint16_t>((bytes[0] << 8) | bytes[1]);
  }

  ClimateIo io_;
};

} // namespace embedded_sensor_codecs
