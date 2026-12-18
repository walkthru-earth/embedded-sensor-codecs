#pragma once

// Aosong (ASAIR) AHT10, AHT20 and AHT21 temperature and humidity sensors
// over I2C at 0x38, header only and bus agnostic. Written from
//   AHT10 datasheet (Chinese) version 1.2, A3 20201210, tables 9 and 10,
//   the read flow on page 8, sections 5.4 and 6,
//   AHT20 data sheet version 1.0 (May 2021, file V1.0.03), sections 7 and
//   8, table 9, the current AHT20 document,
//   AHT20 product manual version 1.1 (2020/04), sections 5 and 6, tables 9
//   to 11, the older AHT20 document,
//   AHT21 datasheet version 1.0 (May 2021), sections 7 and 8, table 9.
// No Aosong sample code is copied.
//
// Framing. A command is 1 byte plus 2 parameter bytes. The status byte is a
// plain 1-byte read. The documents say "send 0x71", which is the read
// header of address 0x38, not a command. A measurement reply is the status
// byte, 20 bits of humidity and 20 bits of temperature in 5 bytes, then on
// the AHT20 and AHT21 a CRC-8 (polynomial 0x31, init 0xFF). The documents
// do not say which bytes the CRC covers. This driver takes the six bytes
// before it, an inference to confirm on hardware.
//
// No part here has an id register, a serial number or any reply that names
// it. Nothing read-only tells an AHT10 from an AHT20 or AHT21, or an AHT
// from another part at 0x38, for example an FT6336U touch controller.
// identify() therefore never names a variant, and a scan cannot find an AHT
// by itself. The board must declare the part explicitly with its variant
// and pass that variant to the Aht2x constructor.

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
enum class Aht2xVariant : std::uint8_t {
  Aht10 = 1,
  Aht20 = 2,
  Aht21 = 3,
};

[[nodiscard]] constexpr std::string_view
aht2x_variant_name(Aht2xVariant variant) noexcept {
  switch (variant) {
  case Aht2xVariant::Aht10:
    return "AHT10";
  case Aht2xVariant::Aht20:
    return "AHT20";
  case Aht2xVariant::Aht21:
    return "AHT21";
  }
  return "unknown";
}

// All three measure temperature and humidity.
[[nodiscard]] constexpr ClimateCapabilities
aht2x_capabilities(Aht2xVariant) noexcept {
  return {.temperature_c = true, .relative_humidity_percent = true};
}

enum class [[nodiscard]] Aht2xError : std::uint8_t {
  IoUnset = 1,   // a callback is missing, no bus traffic at all
  WriteNack = 2, // the command write failed
  ReadNack = 3,  // the read failed, nothing answers 0x38
  Crc = 4,       // the AHT20 or AHT21 reply failed its CRC-8
  Busy = 5,      // status bit 7, the measurement is not done yet
  // The calibration bits stay clear. The AHT10 got its initialize command
  // and still reports it. The AHT20 and AHT21 need a vendor routine their
  // data sheets do not give.
  Uncalibrated = 6,
  // Something answered at 0x38, but no read-only transaction can say what
  // it is, see the header comment
  NotIdentifiable = 7,
  NotSupported = 8, // the variant has no such command
};

[[nodiscard]] constexpr const char *
aht2x_error_name(Aht2xError error) noexcept {
  switch (error) {
  case Aht2xError::IoUnset:
    return "io-unset";
  case Aht2xError::WriteNack:
    return "write-nack";
  case Aht2xError::ReadNack:
    return "read-nack";
  case Aht2xError::Crc:
    return "crc";
  case Aht2xError::Busy:
    return "busy";
  case Aht2xError::Uncalibrated:
    return "uncalibrated";
  case Aht2xError::NotIdentifiable:
    return "not-identifiable";
  case Aht2xError::NotSupported:
    return "not-supported";
  }
  return "unknown";
}

// Per-variant facts. A command byte of 0 means the datasheet gives none.
struct Aht2xVariantInfo {
  Aht2xVariant variant = Aht2xVariant::Aht20;
  // Wait after power on before the first status read.
  std::uint16_t power_up_ms = 0;
  // Initialize (calibrate) command, sent with parameters 0x08 0x00.
  std::uint8_t init_command = 0;
  std::uint16_t init_wait_ms = 0;
  // Wait between the status check and the trigger command.
  std::uint16_t pre_trigger_ms = 0;
  // Status bits that must all be set before measuring.
  std::uint8_t calibrated_mask = 0;
  std::uint8_t soft_reset_command = 0;
  std::uint16_t soft_reset_ms = 0;
  bool has_crc = false;
};

// Rows in Aht2xVariant order.
//   AHT10 datasheet table 9, read flow and 5.4. Power on wait 40 ms, init
//   0xE1 (1110'0001), soft reset 0xBA within 20 ms, 6-byte reply with no
//   CRC. The datasheet gives no wait after 0xE1. 10 ms, the wait the AHT20
//   manual V1.1 gives after 0xBE, is a project choice.
//   AHT20 data sheet V1.0 (May 2021) 7.1 and 7.4, the same flow as the
//   AHT21. Power on wait at least 100 ms, status AND 0x18 must equal 0x18,
//   wait 10 ms before 0xAC, CRC. The older product manual V1.1 (2020/04)
//   5.1, 5.4 and 5.5 gave a 40 ms wait, a check of bit 3 alone, initialize
//   0xBE and soft reset 0xBA. The May 2021 data sheet lists neither 0xBE nor
//   0xBA. When the check fails it points to a register routine on the
//   vendor website instead, which is not in any datasheet. So the driver
//   follows the current document and never sends 0xBE or 0xBA to an AHT20.
//   The longer waits are safe on a part made to the older manual too. Both
//   old commands stay below as kAht20ManualInitialize and
//   kAht20ManualSoftReset, for a board that knows its part follows the
//   2020 manual and sends them itself.
//   Risk of the 0x18 mask. An AHT20 made to the 2020 manual that sets bit 3
//   but not bit 4 fails it. ensure_calibrated() then returns Uncalibrated
//   without writing, and every measurement from it decodes with both values
//   empty. No document says whether such parts exist. A board that has one
//   opts in by sending kAht20ManualInitialize itself, waiting 10 ms and
//   checking the status again.
//   AHT21 datasheet 7.1 and 7.4. Power on wait at least 100 ms, status AND
//   0x18 must equal 0x18, wait 10 ms before 0xAC, CRC. It lists no
//   initialize and no soft reset command.
static constexpr std::array<Aht2xVariantInfo, 3> kAht2xVariants{{
    {.variant = Aht2xVariant::Aht10,
     .power_up_ms = 40,
     .init_command = 0xE1,
     .init_wait_ms = 10,
     .pre_trigger_ms = 0,
     .calibrated_mask = 0x08,
     .soft_reset_command = 0xBA,
     .soft_reset_ms = 20,
     .has_crc = false},
    {.variant = Aht2xVariant::Aht20,
     .power_up_ms = 100,
     .init_command = 0,
     .init_wait_ms = 0,
     .pre_trigger_ms = 10,
     .calibrated_mask = 0x18,
     .soft_reset_command = 0,
     .soft_reset_ms = 0,
     .has_crc = true},
    {.variant = Aht2xVariant::Aht21,
     .power_up_ms = 100,
     .init_command = 0,
     .init_wait_ms = 0,
     .pre_trigger_ms = 10,
     .calibrated_mask = 0x18,
     .soft_reset_command = 0,
     .soft_reset_ms = 0,
     .has_crc = true},
}};

[[nodiscard]] constexpr const Aht2xVariantInfo &
aht2x_variant_info(Aht2xVariant variant) noexcept {
  const std::size_t index = static_cast<std::size_t>(variant) - 1;
  return index < kAht2xVariants.size() ? kAht2xVariants[index]
                                       : kAht2xVariants[1];
}

// Status byte, AHT20 data sheet table 9, AHT21 table 9, AHT10 table 10.
struct Aht2xStatus {
  std::uint8_t raw = 0;

  static constexpr std::uint8_t kBusy = 0x80;
  static constexpr std::uint8_t kCalibrated = 0x08;

  [[nodiscard]] constexpr bool busy() const noexcept {
    return (raw & kBusy) != 0;
  }
  [[nodiscard]] constexpr bool calibrated(Aht2xVariant variant) const noexcept {
    const std::uint8_t mask = aht2x_variant_info(variant).calibrated_mask;
    return (raw & mask) == mask;
  }
};

// One measurement. raw holds the 20-bit humidity and temperature signals.
// When the reply's calibration bits are clear the signals are not
// calibrated values, so both stay empty. For the AHT20 and AHT21 that means
// bits 3 and 4 (mask 0x18). An AHT20 made to the 2020 manual that sets bit
// 3 alone therefore gives no values at all, see the risk note at
// kAht2xVariants and the opt-in kAht20ManualInitialize.
struct Aht2xValues {
  Aht2xStatus status{};
  std::array<std::uint32_t, 2> raw{}; // humidity signal, temperature signal
  std::optional<float> temperature_c;
  std::optional<float> relative_humidity_percent;
};

class Aht2x {
public:
  // AHT10 page 8 address figure, AHT20 data sheet 7.3, AHT21 7.3. The AHT10 has
  // an ADR pin but its datasheet gives no second address.
  static constexpr std::array<std::uint8_t, 1> kAddresses{0x38};
  static constexpr std::uint8_t kAddress = 0x38;

  // Trigger 0xAC with parameters 0x33 0x00 on all three.
  static constexpr std::array<std::uint8_t, 3> kTrigger{0xAC, 0x33, 0x00};
  static constexpr std::uint8_t kInitParam1 = 0x08;
  static constexpr std::uint8_t kInitParam2 = 0x00;
  // AHT20 product manual V1.1 (2020/04) only, 5.4 step 1 and 5.5. The May
  // 2021 data sheet drops both, see kAht2xVariants. The driver never sends
  // them. Wait 10 ms after the initialize and 20 ms after the soft reset.
  static constexpr std::array<std::uint8_t, 3> kAht20ManualInitialize{
      0xBE, 0x08, 0x00};
  static constexpr std::array<std::uint8_t, 1> kAht20ManualSoftReset{0xBA};
  // Wait after the trigger, 80 ms on all three (AHT20 data sheet 7.4 step 3,
  // AHT21 7.4 step 3, AHT10 read flow step 3).
  static constexpr std::uint16_t kMeasureMs = 80;
  static constexpr std::uint8_t kCrcInit = 0xFF;

  // Humidity, AHT10 6.1, AHT20 data sheet 8.1 and AHT21 8.1.
  [[nodiscard]] static constexpr float
  relative_humidity_percent(std::uint32_t signal) noexcept {
    return static_cast<float>(signal) / 1048576.0f * 100.0f;
  }
  // Temperature, AHT10 6.2, AHT20 data sheet 8.2 and AHT21 8.2.
  [[nodiscard]] static constexpr float
  temperature_c(std::uint32_t signal) noexcept {
    return static_cast<float>(signal) / 1048576.0f * 200.0f - 50.0f;
  }

  // The 6 reply bytes before any CRC. Busy gives an error. Clear
  // calibration bits leave the values empty.
  [[nodiscard]] static constexpr std::expected<Aht2xValues, Aht2xError>
  decode_measurement(std::span<const std::uint8_t, 6> bytes,
                     Aht2xVariant variant) noexcept {
    const Aht2xStatus status{.raw = bytes[0]};
    if (status.busy())
      return std::unexpected(Aht2xError::Busy);
    const std::uint32_t humidity =
        (static_cast<std::uint32_t>(bytes[1]) << 12) |
        (static_cast<std::uint32_t>(bytes[2]) << 4) |
        (static_cast<std::uint32_t>(bytes[3]) >> 4);
    const std::uint32_t temperature =
        ((static_cast<std::uint32_t>(bytes[3]) & 0x0Fu) << 16) |
        (static_cast<std::uint32_t>(bytes[4]) << 8) |
        static_cast<std::uint32_t>(bytes[5]);
    Aht2xValues values{.status = status,
                       .raw = {humidity, temperature},
                       .temperature_c = std::nullopt,
                       .relative_humidity_percent = std::nullopt};
    if (status.calibrated(variant)) {
      values.temperature_c = temperature_c(temperature);
      values.relative_humidity_percent = relative_humidity_percent(humidity);
    }
    return values;
  }

  // The 7-byte AHT20 and AHT21 reply. The CRC is checked over the six
  // bytes before it.
  [[nodiscard]] static constexpr std::expected<Aht2xValues, Aht2xError>
  decode_measurement_crc(std::span<const std::uint8_t, 7> bytes,
                         Aht2xVariant variant) noexcept {
    if (climate_crc8(bytes.first<6>(), kCrcInit) != bytes[6])
      return std::unexpected(Aht2xError::Crc);
    return decode_measurement(bytes.first<6>(), variant);
  }

  // One status read, nothing written. ReadNack when nothing answers 0x38,
  // NotIdentifiable when something does. It never returns a value, see the
  // header comment. The read cannot change any part at 0x38.
  [[nodiscard]] static std::expected<Aht2xVariant, Aht2xError>
  identify(const ClimateIo &io) noexcept {
    if (!climate_io_ready(io))
      return std::unexpected(Aht2xError::IoUnset);
    std::array<std::uint8_t, 1> status{};
    if (!io.read(io.context, kAddress, status))
      return std::unexpected(Aht2xError::ReadNack);
    return std::unexpected(Aht2xError::NotIdentifiable);
  }

  // Borrows `io` for the driver's life. The board names the variant.
  constexpr Aht2x(const ClimateIo &io, Aht2xVariant variant) noexcept
      : io_(io), variant_(variant) {}

  [[nodiscard]] std::expected<Aht2xStatus, Aht2xError> read_status() noexcept {
    if (!climate_io_ready(io_))
      return std::unexpected(Aht2xError::IoUnset);
    std::array<std::uint8_t, 1> status{};
    if (!io_.read(io_.context, kAddress, status))
      return std::unexpected(Aht2xError::ReadNack);
    return Aht2xStatus{.raw = status[0]};
  }

  // Power-on check, once after the variant's power_up_ms. Reads the status
  // and, when the calibration bits are clear, sends the initialize command
  // and reads again. The AHT20 and AHT21 data sheets give no such command,
  // so they report Uncalibrated.
  [[nodiscard]] std::expected<void, Aht2xError> ensure_calibrated() noexcept {
    const auto status = read_status();
    if (!status)
      return std::unexpected(status.error());
    if (status->calibrated(variant_))
      return {};
    const Aht2xVariantInfo &info = aht2x_variant_info(variant_);
    if (info.init_command == 0)
      return std::unexpected(Aht2xError::Uncalibrated);
    const std::array<std::uint8_t, 3> init{info.init_command, kInitParam1,
                                           kInitParam2};
    if (!io_.write(io_.context, kAddress, init))
      return std::unexpected(Aht2xError::WriteNack);
    io_.delay_ms(io_.context, info.init_wait_ms);
    const auto again = read_status();
    if (!again)
      return std::unexpected(again.error());
    if (!again->calibrated(variant_))
      return std::unexpected(Aht2xError::Uncalibrated);
    return {};
  }

  // Triggers, waits kMeasureMs and reads the reply. Busy means call
  // read_result() again later.
  [[nodiscard]] std::expected<Aht2xValues, Aht2xError> measure() noexcept {
    if (!climate_io_ready(io_))
      return std::unexpected(Aht2xError::IoUnset);
    const Aht2xVariantInfo &info = aht2x_variant_info(variant_);
    if (info.pre_trigger_ms != 0)
      io_.delay_ms(io_.context, info.pre_trigger_ms);
    if (!io_.write(io_.context, kAddress, kTrigger))
      return std::unexpected(Aht2xError::WriteNack);
    io_.delay_ms(io_.context, kMeasureMs);
    return read_result();
  }

  [[nodiscard]] std::expected<Aht2xValues, Aht2xError> read_result() noexcept {
    if (!climate_io_ready(io_))
      return std::unexpected(Aht2xError::IoUnset);
    if (aht2x_variant_info(variant_).has_crc) {
      std::array<std::uint8_t, 7> bytes{};
      if (!io_.read(io_.context, kAddress, bytes))
        return std::unexpected(Aht2xError::ReadNack);
      return decode_measurement_crc(bytes, variant_);
    }
    std::array<std::uint8_t, 6> bytes{};
    if (!io_.read(io_.context, kAddress, bytes))
      return std::unexpected(Aht2xError::ReadNack);
    return decode_measurement(bytes, variant_);
  }

  // Soft reset 0xBA (AHT10 only), then waits soft_reset_ms. NotSupported on
  // the AHT20 and AHT21, whose current data sheets list no soft reset.
  [[nodiscard]] std::expected<void, Aht2xError> soft_reset() noexcept {
    if (!climate_io_ready(io_))
      return std::unexpected(Aht2xError::IoUnset);
    const Aht2xVariantInfo &info = aht2x_variant_info(variant_);
    if (info.soft_reset_command == 0)
      return std::unexpected(Aht2xError::NotSupported);
    const std::array<std::uint8_t, 1> command{info.soft_reset_command};
    if (!io_.write(io_.context, kAddress, command))
      return std::unexpected(Aht2xError::WriteNack);
    io_.delay_ms(io_.context, info.soft_reset_ms);
    return {};
  }

private:
  ClimateIo io_;
  Aht2xVariant variant_;
};

} // namespace embedded_sensor_codecs
