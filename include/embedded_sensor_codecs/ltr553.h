#pragma once

// Lite-On LTR-553ALS-WA ambient light and proximity sensor over I2C, header
// only and bus agnostic. Raw ADC counts, not lux or distance. Register
// definitions from the Lite-On datasheet, Rev 1.0, pp. 14-25:
// https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/datasheet/core/K128%20CoreS3/LTR-553ALS-WA.PDF
// The caller owns the bus, power setup, scheduling and the clock callbacks.

#include "embedded_sensor_codecs/version.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>

namespace embedded_sensor_codecs {

struct Ltr553Reading {
  std::uint16_t als_ch0 = 0;
  std::uint16_t als_ch1 = 0;
  std::uint16_t proximity = 0;
  bool als_valid = false;
  bool proximity_valid = false;
  bool io_error = false;
  bool als_fresh = false;
  bool proximity_fresh = false;
  bool proximity_saturated = false;
};

// One callback call is one whole I2C transaction to a 7-bit address. `read`
// writes `reg` and reads `data.size()` bytes from it, `write` writes one
// register. Both return false on any NACK or bus error. `delay_ms` blocks the
// calling task and `millis` is a monotonic millisecond clock that may wrap.
struct Ltr553Io {
  void *context = nullptr;
  bool (*read)(void *context, std::uint8_t address, std::uint8_t reg,
               std::span<std::uint8_t> data) = nullptr;
  bool (*write)(void *context, std::uint8_t address, std::uint8_t reg,
                std::uint8_t value) = nullptr;
  void (*delay_ms)(void *context, std::uint32_t milliseconds) = nullptr;
  std::uint32_t (*millis)(void *context) = nullptr;
};

// Why begin() or identify() failed. Success is the value side of
// std::expected.
enum class [[nodiscard]] Ltr553Error : std::uint8_t {
  IoUnset = 1,      // a callback is missing, no bus traffic at all
  IdReadFailed = 2, // the part or manufacturer id read failed
  // begin() wants PART_ID 0x92 and MANUFAC_ID 0x05. identify() wants part
  // number 0x9 in PART_ID bits 7:4 and MANUFAC_ID 0x05.
  WrongId = 3,
  WriteFailed = 4, // a setup write failed, standby was sent after it
  // identify() only. Part number and maker match, and the revision in
  // PART_ID bits 3:0 is not 0x2, the only one the datasheet lists. The
  // bytes read stay in Ltr553IdentifyResult::bytes.
  UnknownRevision = 5,
};

[[nodiscard]] constexpr const char *ltr553_error_name(Ltr553Error error) noexcept {
  switch (error) {
  case Ltr553Error::IoUnset:
    return "io-unset";
  case Ltr553Error::IdReadFailed:
    return "id-read-failed";
  case Ltr553Error::WrongId:
    return "wrong-id";
  case Ltr553Error::WriteFailed:
    return "write-failed";
  case Ltr553Error::UnknownRevision:
    return "unknown-revision";
  }
  return "unknown";
}

// What identify() found. The LTR-553 has no serial number. PART_ID holds
// the part number in bits 7:4 and the revision in bits 3:0, 0x9 and 0x2
// at reset (datasheet p. 20).
// The Lite-On LTR-559ALS-01 reads the same bytes at the same address,
// PART_ID 0x92 and MANUFAC_ID 0x05 at 0x23 (LTR-559ALS-01 datasheet Rev B,
// p. 12, p. 13 and p. 20). No register tells the two apart, so a match
// names the LTR-553 or LTR-559 pair and never which one. This header does
// not say its other calls fit the LTR-559, since only the LTR-553
// datasheet was checked for them.
struct Ltr553Identity {
  std::uint8_t part_number = 0;     // PART_ID bits 7:4
  std::uint8_t revision = 0;        // PART_ID bits 3:0
  std::uint8_t manufacturer_id = 0; // MANUFAC_ID
};

// The id bytes identify() read, also when it failed. Empty when not read.
struct Ltr553IdBytes {
  std::optional<std::uint8_t> part_id;         // 0x86
  std::optional<std::uint8_t> manufacturer_id; // 0x87
};

struct Ltr553IdentifyResult {
  std::expected<Ltr553Identity, Ltr553Error> identity =
      std::unexpected(Ltr553Error::IoUnset);
  Ltr553IdBytes bytes{};
};

class Ltr553 {
public:
  static constexpr std::uint8_t kAddress = 0x23; // 7-bit
  // The one 7-bit address, datasheet p. 12.
  static constexpr std::array<std::uint8_t, 1> kAddresses{kAddress};
  // VDD settling time before the first transaction, datasheet.
  static constexpr std::uint32_t kPowerUpMs = 100;
  // No reading is taken this long after begin(), the first ALS conversion
  // (100 ms integration at one conversion per second) is not done before.
  static constexpr std::uint32_t kFirstResultMs = 1100;

  explicit constexpr Ltr553(const Ltr553Io &io) noexcept : io_(io) {}

  // Waits kPowerUpMs, checks the ids, then puts both channels in standby,
  // writes the settings and starts them. On a failed write it sends standby
  // to both channels, best effort, and stays unavailable.
  //
  // ALS: gain 1x, 100 ms integration, one conversion per second.
  // PS: gain 16x, 40 kHz LED, 50% duty, 20 mA peak, one pulse per second, and
  // the saturation indicator on, so a saturated reading is invalid.
  // Status is polled. The driver owns no interrupt pin.
  [[nodiscard]] std::expected<void, Ltr553Error> begin() noexcept {
    available_ = false;
    if (io_.read == nullptr || io_.write == nullptr ||
        io_.delay_ms == nullptr || io_.millis == nullptr)
      return std::unexpected(Ltr553Error::IoUnset);
    io_.delay_ms(io_.context, kPowerUpMs);
    std::array<std::uint8_t, 2> ids{};
    if (!read_register(kRegPartId, ids))
      return std::unexpected(Ltr553Error::IdReadFailed);
    if (ids[0] != kPartId || ids[1] != kManufacturerId)
      return std::unexpected(Ltr553Error::WrongId);
    for (const auto &[reg, value] : kSettings) {
      if (!write_register(reg, value)) {
        // Best effort return to standby after a partly applied setup.
        static_cast<void>(write_register(kRegAlsControl, 0x00));
        static_cast<void>(write_register(kRegPsControl, 0x00));
        return std::unexpected(Ltr553Error::WriteFailed);
      }
    }
    started_ms_ = io_.millis(io_.context);
    available_ = true;
    return {};
  }

  [[nodiscard]] constexpr bool available() const noexcept { return available_; }

  // Reads PART_ID at 0x86 and wants part number 0x9 in bits 7:4, then
  // MANUFAC_ID at 0x87 and wants 0x05 (datasheet p. 13 and p. 20). Both
  // registers are read only. A revision other than 0x2 in bits 3:0 gives
  // UnknownRevision, and the byte stays in `bytes`. It needs only `read`,
  // writes no register and leaves the mode as it was, so it may run before
  // begin() or on a part that is already measuring. It does not wait
  // kPowerUpMs, the caller does after a power on. It stops after the first
  // byte that does not match, so another part at 0x23 sees one register
  // pointer write of 0x86 and one read. A BH1750 light sensor and PCF8574
  // or MCP23017 GPIO expanders can sit at 0x23. Their datasheets were not
  // checked against that pointer byte. An LTR-559 reads the same id bytes,
  // so a match names the LTR-553 or LTR-559 pair and never which one, see
  // Ltr553Identity.
  [[nodiscard]] Ltr553IdentifyResult identify() const noexcept {
    Ltr553IdentifyResult result;
    if (io_.read == nullptr)
      return result;
    std::array<std::uint8_t, 1> part{};
    if (!read_register(kRegPartId, part)) {
      result.identity = std::unexpected(Ltr553Error::IdReadFailed);
      return result;
    }
    result.bytes.part_id = part[0];
    if ((part[0] >> 4) != (kPartId >> 4)) {
      result.identity = std::unexpected(Ltr553Error::WrongId);
      return result;
    }
    std::array<std::uint8_t, 1> maker{};
    if (!read_register(kRegManufacturerId, maker)) {
      result.identity = std::unexpected(Ltr553Error::IdReadFailed);
      return result;
    }
    result.bytes.manufacturer_id = maker[0];
    if (maker[0] != kManufacturerId) {
      result.identity = std::unexpected(Ltr553Error::WrongId);
      return result;
    }
    const auto revision = static_cast<std::uint8_t>(part[0] & 0x0Fu);
    if (revision != (kPartId & 0x0Fu)) {
      result.identity = std::unexpected(Ltr553Error::UnknownRevision);
      return result;
    }
    result.identity =
        Ltr553Identity{.part_number = static_cast<std::uint8_t>(part[0] >> 4),
                       .revision = revision,
                       .manufacturer_id = maker[0]};
    return result;
  }

  // A snapshot, not an average over the caller's sample interval. It never
  // waits for a conversion and never returns an earlier call's values. The
  // validity flags are authoritative, encode an invalid value as null.
  [[nodiscard]] Ltr553Reading read() const noexcept {
    Ltr553Reading result;
    if (!available_ || static_cast<std::uint32_t>(io_.millis(io_.context) -
                                                  started_ms_) < kFirstResultMs)
      return result;
    std::array<std::uint8_t, 1> status{};
    if (!read_register(kRegStatus, status)) {
      result.io_error = true;
      return result;
    }
    result.als_fresh = (status[0] & 0x04) != 0;
    result.proximity_fresh = (status[0] & 0x01) != 0;

    if (result.als_fresh) {
      // CH1 low and high, then CH0 low and high in one transaction. The chip
      // locks the four data registers until 0x8B is read (datasheet p. 21).
      std::array<std::uint8_t, 4> data{};
      if (read_register(kRegAlsData, data)) {
        result.als_ch1 = little_endian(data[0], data[1]);
        result.als_ch0 = little_endian(data[2], data[3]);
        // Status bit 7 means invalid, bits 6:4 report the conversion gain.
        // Only the configured 1x gain is accepted, so raw counts compare.
        result.als_valid = (status[0] & 0xf0) == 0;
      } else {
        result.io_error = true;
      }
    }
    if (result.proximity_fresh) {
      std::array<std::uint8_t, 2> data{};
      if (read_register(kRegPsData, data)) {
        result.proximity = little_endian(data[0], data[1]) & 0x07ff;
        result.proximity_saturated = (data[1] & 0x80) != 0;
        result.proximity_valid = !result.proximity_saturated;
      } else {
        result.io_error = true;
      }
    }
    return result;
  }

private:
  static constexpr std::uint8_t kRegAlsControl = 0x80;
  static constexpr std::uint8_t kRegPsControl = 0x81;
  static constexpr std::uint8_t kRegPartId = 0x86;
  static constexpr std::uint8_t kRegManufacturerId = 0x87;
  static constexpr std::uint8_t kRegAlsData = 0x88;
  static constexpr std::uint8_t kRegStatus = 0x8c;
  static constexpr std::uint8_t kRegPsData = 0x8d;
  static constexpr std::uint8_t kPartId = 0x92;
  static constexpr std::uint8_t kManufacturerId = 0x05;

  struct Setting {
    std::uint8_t reg;
    std::uint8_t value;
  };
  // Register and value, written in this order by begin().
  static constexpr std::array<Setting, 9> kSettings{{
      {.reg = kRegAlsControl, .value = 0x00}, // ALS standby
      {.reg = kRegPsControl, .value = 0x00},  // PS standby
      {.reg = 0x8f, .value = 0x00},           // interrupt off
      {.reg = 0x82, .value = 0x2a},           // PS LED 40 kHz, 50%, 20 mA
      {.reg = 0x83, .value = 0x01},           // PS one pulse
      {.reg = 0x84, .value = 0x05},           // PS every 1000 ms
      {.reg = 0x85, .value = 0x04},           // ALS 100 ms, every 1000 ms
      {.reg = kRegAlsControl, .value = 0x01}, // ALS active, gain 1x
      {.reg = kRegPsControl, .value = 0x23},  // PS active, gain 16x, sat on
  }};

  [[nodiscard]] bool read_register(std::uint8_t reg,
                                   std::span<std::uint8_t> data) const noexcept {
    return io_.read(io_.context, kAddress, reg, data);
  }

  [[nodiscard]] bool write_register(std::uint8_t reg,
                                    std::uint8_t value) const noexcept {
    return io_.write(io_.context, kAddress, reg, value);
  }

  [[nodiscard]] static constexpr std::uint16_t
  little_endian(std::uint8_t low, std::uint8_t high) noexcept {
    return static_cast<std::uint16_t>(low |
                                      (static_cast<std::uint16_t>(high) << 8));
  }

  Ltr553Io io_;
  std::uint32_t started_ms_ = 0;
  bool available_ = false;
};

} // namespace embedded_sensor_codecs
