#pragma once

// Analog Devices MAX17048 one-cell fuel gauge over I2C, header only and bus
// agnostic. Register map from the Analog Devices MAX17048/MAX17049 datasheet.
// Registers are 16-bit big-endian. VCELL (0x02) is 78.125 uV per LSB (5/64
// mV). SOC (0x04) is 1/256 % per LSB. CRATE (0x16) is signed, 0.208 %/h per
// LSB.
//
// The gauge can estimate above 100% near full charge, so the percent is
// capped while a clearly implausible raw word is rejected. Each word is
// checked on its own, VCELL against 2500..4500 mV and SOC against 120% raw.
// The 120% threshold is a project heuristic, not a datasheet limit. Battery
// presence is caller policy, an I2C ACK alone cannot prove that a cell is
// installed. The only write is clear_reset_indicator(). Quick start, power-on
// reset, model, RCOMP, HIBRT and alert thresholds are never written. No heap,
// no blocking waits, no controller setup.

#include "embedded_sensor_codecs/version.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>

namespace embedded_sensor_codecs {

// One VCELL and SOC snapshot. Raw words are kept for diagnostics. VCELL and
// SOC each carry their own read and range flags, so a failed or implausible
// SOC never hides a good cell voltage, and the reverse. Encode a value as
// null when its own `*_valid()` is false. `valid()` needs both.
struct Max17048Reading {
  std::uint16_t raw_vcell = 0;  // 0 when the VCELL read failed
  std::uint16_t raw_soc = 0;    // 0 when the SOC read failed
  std::int32_t millivolts = 0;  // cell voltage, truncated to whole mV
  std::int32_t percent = 0;     // whole percent, truncated and capped at 100
  bool vcell_ok = false;        // the VCELL transaction succeeded
  bool soc_ok = false;          // the SOC transaction succeeded
  bool vcell_plausible = false; // millivolts passes the range check
  bool soc_plausible = false;   // raw SOC passes the range check
  [[nodiscard]] constexpr bool vcell_valid() const noexcept {
    return vcell_ok && vcell_plausible;
  }
  [[nodiscard]] constexpr bool soc_valid() const noexcept {
    return soc_ok && soc_plausible;
  }
  [[nodiscard]] constexpr bool valid() const noexcept {
    return vcell_valid() && soc_valid();
  }
};

// One 16-bit register read with its own success flag. `raw` is 0 and
// meaningless when `ok` is false.
struct Max17048Word {
  std::uint16_t raw = 0;
  bool ok = false;
};

// Diagnostic registers read after VCELL and SOC. Every register has its own
// flag, so one failed transaction never hides the others.
struct Max17048Extended {
  Max17048Word mode;    // 0x06, HibStat is bit 12
  Max17048Word version; // 0x08, 0x001x on production parts
  Max17048Word hibrt;   // 0x0A, hibernate thresholds, POR 0x8030
  Max17048Word config;  // 0x0C, RCOMP high byte, alert config low byte
  Max17048Word valrt;   // 0x14, voltage alert window
  Max17048Word crate;   // 0x16, signed charge rate, 0.208 %/h per LSB
  Max17048Word status;  // 0x1A, alert and reset flags in the high byte

  // Charge rate in thousandths of a percent per hour. Positive is charging,
  // negative is discharging. 0x8000 decodes to -6815.744 %/h.
  [[nodiscard]] constexpr std::int32_t
  crate_milli_percent_per_hour() const noexcept {
    return static_cast<std::int32_t>(static_cast<std::int16_t>(crate.raw)) *
           208;
  }
  [[nodiscard]] constexpr bool hibernating() const noexcept {
    return mode.ok && (mode.raw & kModeHibStat) != 0;
  }
  [[nodiscard]] constexpr bool status_bit(std::uint16_t mask) const noexcept {
    return status.ok && (status.raw & mask) != 0;
  }
  // STATUS alert and reset flags shifted down to one byte.
  [[nodiscard]] constexpr std::uint8_t status_flags() const noexcept {
    return static_cast<std::uint8_t>(status.raw >> 8);
  }

  static constexpr std::uint16_t kModeHibStat = 0x1000;
  static constexpr std::uint16_t kStatusRi = 0x0100;   // reset indicator
  static constexpr std::uint16_t kStatusVh = 0x0200;   // voltage high alert
  static constexpr std::uint16_t kStatusVl = 0x0400;   // voltage low alert
  static constexpr std::uint16_t kStatusVr = 0x0800;   // voltage reset alert
  static constexpr std::uint16_t kStatusHd = 0x1000;   // SOC low alert
  static constexpr std::uint16_t kStatusSc = 0x2000;   // 1% SOC change alert
  static constexpr std::uint16_t kStatusEnVr = 0x4000; // voltage reset enable
};

// Why a MAX17048 call failed. Success is the value side of std::expected.
enum class [[nodiscard]] Max17048Error : std::uint8_t {
  ReadFailed = 1,   // a read failed or no read callback, nothing was written
  WriteFailed = 2,  // the write transaction failed
  WriteUnset = 3,   // no write callback, no bus traffic at all
  VerifyFailed = 4, // the readback after a write failed or RI is still set
};

// What clear_reset_indicator() found.
enum class Max17048ResetIndicator : std::uint8_t {
  Cleared = 0,      // RI was set, cleared and read back clear
  AlreadyClear = 1, // RI was already clear, nothing was written
};

using Max17048ClearResult = std::expected<Max17048ResetIndicator, Max17048Error>;

[[nodiscard]] constexpr const char *
max17048_error_name(Max17048Error error) noexcept {
  switch (error) {
  case Max17048Error::ReadFailed:
    return "read-failed";
  case Max17048Error::WriteFailed:
    return "write-failed";
  case Max17048Error::WriteUnset:
    return "write-unset";
  case Max17048Error::VerifyFailed:
    return "verify-failed";
  }
  return "unknown";
}

// One name for every outcome of clear_reset_indicator(), safe for %s.
[[nodiscard]] constexpr const char *
clear_result_name(const Max17048ClearResult &result) noexcept {
  if (!result)
    return max17048_error_name(result.error());
  switch (*result) {
  case Max17048ResetIndicator::Cleared:
    return "cleared";
  case Max17048ResetIndicator::AlreadyClear:
    return "already-clear";
  }
  return "unknown";
}

// Model-gauge calibration entry point, documented only. The values match the
// Analog Devices default model and are not tuned to any cell. No write path
// exists in this driver. Loading a custom model needs the unlock, model
// write, verify and lock sequence from the Analog Devices application note
// for the MAX17048 and a characterized cell, so it stays future work.
// Temperature coefficients are stored in thousandths.
struct Max17048ModelCalibration {
  std::uint8_t rcomp0 = 0x97;
  std::int32_t temp_co_up_milli = -500;
  std::int32_t temp_co_down_milli = -5000;
  std::uint16_t ocv_test = 0;
  std::uint8_t soc_check_a = 0;
  std::uint8_t soc_check_b = 0;
  std::uint8_t bits = 18;
  std::uint16_t rcomp_seg = 0x0100;
  std::array<std::uint8_t, 64> model{};
  bool loaded = false; // always false until a characterized model exists
};

// One callback call is one whole I2C transaction to a 7-bit address. `read`
// writes `reg` and reads `data.size()` bytes, `write` writes `reg` and then
// `data`. Both return false on any NACK or bus error, and `data` is then
// ignored. The caller owns the I2C controller, the device handle, bus locking
// and speed. `write` is optional and only clear_reset_indicator() uses it.
struct Max17048Io {
  void *context = nullptr;
  bool (*read)(void *context, std::uint8_t address, std::uint8_t reg,
               std::span<std::uint8_t> data) = nullptr;
  bool (*write)(void *context, std::uint8_t address, std::uint8_t reg,
                std::span<const std::uint8_t> data) = nullptr;
};

class Max17048 {
public:
  static constexpr std::uint8_t kAddress = 0x36; // 7-bit
  // The one 7-bit address. The datasheet (19-6171 Rev 7, Slave Address)
  // fixes it at 0x6C for a write and 0x6D for a read, 0x36 as 7 bits. No
  // register names the part. VERSION (0x08) is the production version of
  // the IC, so a scan cannot tell a MAX17048 from another part at 0x36.
  static constexpr std::array<std::uint8_t, 1> kAddresses{kAddress};
  static constexpr std::uint8_t kRegVcell = 0x02;
  static constexpr std::uint8_t kRegSoc = 0x04;
  static constexpr std::uint8_t kRegMode = 0x06;
  static constexpr std::uint8_t kRegVersion = 0x08;
  static constexpr std::uint8_t kRegHibrt = 0x0A;
  static constexpr std::uint8_t kRegConfig = 0x0C;
  static constexpr std::uint8_t kRegValrt = 0x14;
  static constexpr std::uint8_t kRegCrate = 0x16;
  static constexpr std::uint8_t kRegStatus = 0x1A;
  static constexpr std::int32_t kMinMillivolts = 2500;
  static constexpr std::int32_t kMaxMillivolts = 4500;
  static constexpr std::uint16_t kMaxRawSoc = 120 * 256;

  explicit constexpr Max17048(const Max17048Io &io) noexcept : io_(io) {}

  // Reads VCELL then SOC. SOC is attempted even after a failed VCELL read,
  // and each result keeps its own flags.
  [[nodiscard]] Max17048Reading read() const noexcept {
    Max17048Reading result;
    if (const auto vcell = read_word(kRegVcell))
      set_vcell(result, *vcell);
    if (const auto soc = read_word(kRegSoc))
      set_soc(result, *soc);
    return result;
  }

  // Reads MODE, VERSION, HIBRT, CONFIG, VALRT, CRATE and STATUS in that
  // order. Every register is attempted even when an earlier one failed.
  [[nodiscard]] Max17048Extended read_extended() const noexcept {
    Max17048Extended result;
    result.mode = read_into(kRegMode);
    result.version = read_into(kRegVersion);
    result.hibrt = read_into(kRegHibrt);
    result.config = read_into(kRegConfig);
    result.valrt = read_into(kRegValrt);
    result.crate = read_into(kRegCrate);
    result.status = read_into(kRegStatus);
    return result;
  }

  [[nodiscard]] std::expected<std::uint16_t, Max17048Error>
  read_version() const noexcept {
    if (const auto version = read_word(kRegVersion))
      return *version;
    return std::unexpected(Max17048Error::ReadFailed);
  }

  // Clears only the STATUS reset indicator with a read-modify-write that
  // keeps every other bit. Writes nothing when RI is already clear. An alert
  // flag raised between the read and the write is cleared too. Call it once
  // at boot, where the flags are only logged.
  [[nodiscard]] Max17048ClearResult clear_reset_indicator() const noexcept {
    if (io_.write == nullptr)
      return std::unexpected(Max17048Error::WriteUnset);
    const auto status = read_word(kRegStatus);
    if (!status)
      return std::unexpected(Max17048Error::ReadFailed);
    if ((*status & Max17048Extended::kStatusRi) == 0)
      return Max17048ResetIndicator::AlreadyClear;
    const auto next =
        static_cast<std::uint16_t>(*status & ~Max17048Extended::kStatusRi);
    const std::array<std::uint8_t, 2> data{static_cast<std::uint8_t>(next >> 8),
                                           static_cast<std::uint8_t>(next & 0xff)};
    if (!io_.write(io_.context, kAddress, kRegStatus, data))
      return std::unexpected(Max17048Error::WriteFailed);
    const auto readback = read_word(kRegStatus);
    if (!readback || (*readback & Max17048Extended::kStatusRi) != 0)
      return std::unexpected(Max17048Error::VerifyFailed);
    return Max17048ResetIndicator::Cleared;
  }

  // Decodes two words that were both read. Plausibility is per field.
  [[nodiscard]] static constexpr Max17048Reading
  decode(std::uint16_t vcell, std::uint16_t soc) noexcept {
    Max17048Reading result;
    set_vcell(result, vcell);
    set_soc(result, soc);
    return result;
  }

  // Uncapped SOC in percent, 1/256 % resolution.
  [[nodiscard]] static constexpr double
  raw_soc_percent(std::uint16_t soc) noexcept {
    return static_cast<double>(soc) / 256.0;
  }

private:
  static constexpr void set_vcell(Max17048Reading &result,
                                  std::uint16_t vcell) noexcept {
    result.vcell_ok = true;
    result.raw_vcell = vcell;
    result.millivolts = static_cast<std::int32_t>(vcell) * 5 / 64;
    result.vcell_plausible = result.millivolts >= kMinMillivolts &&
                             result.millivolts <= kMaxMillivolts;
  }
  static constexpr void set_soc(Max17048Reading &result,
                                std::uint16_t soc) noexcept {
    result.soc_ok = true;
    result.raw_soc = soc;
    result.percent =
        soc >= 100 * 256 ? 100 : static_cast<std::int32_t>(soc) / 256;
    result.soc_plausible = soc <= kMaxRawSoc;
  }

  [[nodiscard]] std::optional<std::uint16_t>
  read_word(std::uint8_t reg) const noexcept {
    std::array<std::uint8_t, 2> data{};
    if (io_.read == nullptr || !io_.read(io_.context, kAddress, reg, data))
      return std::nullopt;
    return static_cast<std::uint16_t>((data[0] << 8) | data[1]);
  }

  [[nodiscard]] Max17048Word read_into(std::uint8_t reg) const noexcept {
    const auto value = read_word(reg);
    return value ? Max17048Word{.raw = *value, .ok = true} : Max17048Word{};
  }

  Max17048Io io_;
};

} // namespace embedded_sensor_codecs
