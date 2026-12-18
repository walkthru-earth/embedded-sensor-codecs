#pragma once

// Sensirion SGP40 and SGP41 metal oxide gas sensors over I2C, header only and
// bus agnostic. Written from the SGP40 datasheet version 1.2 (February 2022)
// and the SGP41 datasheet version 1.0 (December 2021), sections 3 and 4. No
// Sensirion driver code is copied.
//
// Raw signals only. The SGP40 returns SRAW_VOC and the SGP41 returns
// SRAW_VOC and SRAW_NOX, in ticks proportional to the logarithm of the
// sensing layer resistance (SGP40 table 1 note 3, SGP41 section 3.2). The VOC
// Index and the NOx Index come from Sensirion's Gas Index Algorithm, which is
// separately licensed vendor code. This header does not contain, copy or
// reimplement it, and the index is out of scope here.
//
// Framing (SGP40 and SGP41 sections 4.1, 4.6 and 4.7). A command is a 16-bit
// id sent MSB first with no CRC. Every data word is two bytes, MSB first,
// followed by a CRC-8 (sensirion_crc.h). The controller writes the command
// with its parameter words, waits the maximum duration of table 8, then reads
// N words of 3 bytes. While busy the sensor NACKs the read header (4.5).
//
// Address 0x59 for both (4.2). Standard mode and fast mode, up to 400 kHz
// (4.4).
//
// The general call soft reset (0x00 0x06, SGP40 table 17, SGP41 table 19)
// resets every device on the bus that honours a general call, so this driver
// never sends it.

#include "embedded_sensor_codecs/sensirion_crc.h"
#include "embedded_sensor_codecs/version.h"

#include <array>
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
// it got fewer bytes than asked. `delay_ms` blocks the calling task.
struct Sgp4xIo {
  void *context = nullptr;
  bool (*write)(void *context, std::uint8_t address,
                std::span<const std::uint8_t> data) = nullptr;
  bool (*read)(void *context, std::uint8_t address,
               std::span<std::uint8_t> data) = nullptr;
  void (*delay_ms)(void *context, std::uint32_t milliseconds) = nullptr;
};

// Family members. The numbers are stored by consumers and never change. 0 is
// reserved for unknown and is never a member.
enum class Sgp4xVariant : std::uint8_t {
  Sgp40 = 1,
  Sgp41 = 2,
};

[[nodiscard]] constexpr std::string_view
sgp4x_variant_name(Sgp4xVariant variant) noexcept {
  switch (variant) {
  case Sgp4xVariant::Sgp40:
    return "sgp40";
  case Sgp4xVariant::Sgp41:
    return "sgp41";
  }
  return "unknown";
}

// Why an SGP4x call failed. Success is the value side of std::expected.
enum class [[nodiscard]] Sgp4xError : std::uint8_t {
  IoUnset = 1,   // a callback is missing, no bus traffic at all
  WriteNack = 2, // the command write failed, sensor busy or absent
  ReadNack = 3,  // the response read failed or came back short
  Crc = 4,       // a received word failed its CRC-8
  // The SGP40 and SGP41 report no product id, and no variant was given to
  // the driver. A measurement, conditioning or self test returns it with no
  // bus traffic. identify() does not, see Sgp4xIdentity.
  VariantUndeclared = 5,
  // The command does not exist on the declared variant, no bus traffic.
  Unsupported = 6,
  // A compensation input outside the range of table 10 (SGP40) or table 12
  // (SGP41), or not a number, no bus traffic.
  OutOfRange = 7,
  // The SGP40 self test word holds neither documented pattern (table 13).
  UnexpectedReply = 8,
};

[[nodiscard]] constexpr const char *
sgp4x_error_name(Sgp4xError error) noexcept {
  switch (error) {
  case Sgp4xError::IoUnset:
    return "io-unset";
  case Sgp4xError::WriteNack:
    return "write-nack";
  case Sgp4xError::ReadNack:
    return "read-nack";
  case Sgp4xError::Crc:
    return "crc";
  case Sgp4xError::VariantUndeclared:
    return "variant-undeclared";
  case Sgp4xError::Unsupported:
    return "unsupported";
  case Sgp4xError::OutOfRange:
    return "out-of-range";
  case Sgp4xError::UnexpectedReply:
    return "unexpected-reply";
  }
  return "unknown";
}

// One command id, its maximum duration from table 8 in milliseconds, rounded
// up to a whole millisecond, and the number of words it returns.
struct Sgp4xCommand {
  std::uint16_t id = 0;
  std::uint16_t max_ms = 0;
  std::uint8_t reply_words = 0;
};

// How a self test word is laid out.
enum class Sgp4xSelfTestFormat : std::uint8_t {
  // SGP40 table 13. MSB 0xD4 passed, MSB 0x4B failed, LSB ignored.
  PatternByte = 1,
  // SGP41 table 15. Bit 0 is the VOC pixel and bit 1 the NOx pixel, 0 passed
  // and 1 failed. The MSB and bits 2 and 3 are ignored.
  PixelBits = 2,
};

// What a member measures and how its measurement and self test look. Each
// member has its own row, never a guessed shared decode.
struct Sgp4xLayout {
  Sgp4xVariant variant = Sgp4xVariant::Sgp40;
  Sgp4xCommand measure;
  // 0x2612, SGP41 only. id 0 on a member without conditioning.
  Sgp4xCommand conditioning;
  Sgp4xSelfTestFormat self_test = Sgp4xSelfTestFormat::PatternByte;
};

// SGP40 table 8 and SGP41 table 8.
inline constexpr std::array<Sgp4xLayout, 2> kSgp4xLayouts{{
    {.variant = Sgp4xVariant::Sgp40,
     .measure = {.id = 0x260F, .max_ms = 30, .reply_words = 1},
     .conditioning = {},
     .self_test = Sgp4xSelfTestFormat::PatternByte},
    {.variant = Sgp4xVariant::Sgp41,
     .measure = {.id = 0x2619, .max_ms = 50, .reply_words = 2},
     .conditioning = {.id = 0x2612, .max_ms = 50, .reply_words = 1},
     .self_test = Sgp4xSelfTestFormat::PixelBits},
}};

// The row for one member, or empty for a value that names no member.
[[nodiscard]] constexpr std::optional<Sgp4xLayout>
sgp4x_layout(Sgp4xVariant variant) noexcept {
  for (const Sgp4xLayout &layout : kSgp4xLayouts)
    if (layout.variant == variant)
      return layout;
  return std::nullopt;
}

// Which fields of Sgp4xValues a member fills.
struct Sgp4xCapabilities {
  bool voc_raw_ticks = false;
  bool nox_raw_ticks = false;
};

[[nodiscard]] constexpr Sgp4xCapabilities
sgp4x_capabilities(Sgp4xVariant variant) noexcept {
  switch (variant) {
  case Sgp4xVariant::Sgp40:
    return {.voc_raw_ticks = true, .nox_raw_ticks = false};
  case Sgp4xVariant::Sgp41:
    return {.voc_raw_ticks = true, .nox_raw_ticks = true};
  }
  return {};
}

// Raw signals of one measurement. A field is empty when the member does not
// measure it. The datasheets define no invalid value for a raw signal, so a
// member's own fields are always filled after a good read. `raw` keeps the
// words as received, in reply order, and 0 in an unused slot.
struct Sgp4xValues {
  std::array<std::uint16_t, 2> raw{};
  std::optional<std::uint16_t> voc_raw_ticks; // SRAW_VOC
  std::optional<std::uint16_t> nox_raw_ticks; // SRAW_NOX, SGP41 only
};

// Built-in self test result. `nox_pass` is empty on the SGP40, which has no
// NOx pixel.
struct Sgp4xSelfTest {
  std::uint16_t raw = 0;
  bool voc_pass = false;
  std::optional<bool> nox_pass;
};

// Humidity compensation inputs in ticks, SGP40 table 10 and SGP41 table 12.
// The defaults, 50 %RH and 25 C, leave the on-chip compensation off (SGP40
// section 3.1, SGP41 section 3.2).
struct Sgp4xCompensation {
  std::uint16_t humidity_ticks = 0x8000;
  std::uint16_t temperature_ticks = 0x6666;
};

// RH ticks = RH% * 65535 / 100 and T ticks = (T + 45) * 65535 / 175, rounded
// to the nearest tick. RH must be 0 to 100 % and T -45 to 130 C, the ends of
// table 10 and table 12. The tables say the compensation is optimized for a
// narrower range, see their table 4. 50 %RH and 25 C give the defaults
// 0x8000 and 0x6666.
[[nodiscard]] constexpr std::expected<Sgp4xCompensation, Sgp4xError>
sgp4x_compensation(float relative_humidity_percent,
                   float temperature_c) noexcept {
  // Written so that NaN fails both tests.
  if (!(relative_humidity_percent >= 0.0f &&
        relative_humidity_percent <= 100.0f) ||
      !(temperature_c >= -45.0f && temperature_c <= 130.0f))
    return std::unexpected(Sgp4xError::OutOfRange);
  const double rh = static_cast<double>(relative_humidity_percent) * 65535.0 /
                    100.0;
  const double t =
      (static_cast<double>(temperature_c) + 45.0) * 65535.0 / 175.0;
  return Sgp4xCompensation{
      .humidity_ticks = static_cast<std::uint16_t>(rh + 0.5),
      .temperature_ticks = static_cast<std::uint16_t>(t + 0.5)};
}

// What identify() found. The SGP40 and SGP41 report no product id (SGP40
// section 3.4, SGP41 section 3.5 and both table 8), so `variant` is the one
// the board declared, empty when none was declared, never a guess, and
// `variant_from_device` is always false. The serial number is filled either
// way, because it is provenance a probe should not have to read twice. An
// error-only enum cannot carry it, so an empty variant takes the place of
// the distinct error other families return for a part they cannot name.
struct Sgp4xIdentity {
  std::optional<Sgp4xVariant> variant;
  // 48-bit serial number, the three words most significant first (SGP40
  // table 16, SGP41 table 18).
  std::uint64_t serial = 0;
  bool variant_from_device = false;
};

class Sgp4x {
public:
  // SGP40 and SGP41 section 4.2.
  static constexpr std::array<std::uint8_t, 1> kAddresses{0x59};
  static constexpr std::uint8_t kAddress = kAddresses[0];
  static constexpr std::uint32_t kMaxI2cHz = 400000; // 4.4

  // Power-up and soft reset time, max 0.6 ms (SGP40 and SGP41 table 3,
  // section 3.5 for the SGP40 and 3.6 for the SGP41).
  static constexpr std::uint32_t kPowerUpUs = 600;
  // Sampling interval of the raw signals, 0.5 s to 10 s, typically 1 s. The
  // Gas Index Algorithm needs 1 s (SGP40 table 1 and 3.2, SGP41 table 1).
  static constexpr std::uint32_t kSamplingIntervalMs = 1000;
  static constexpr std::uint32_t kMinSamplingIntervalMs = 500;
  static constexpr std::uint32_t kMaxSamplingIntervalMs = 10000;
  // Without the Gas Index Algorithm, discard the first value of each signal
  // after a start (SGP40 section 3.1, SGP41 section 3.2).
  static constexpr std::uint32_t kDiscardFirstSamples = 1;
  // Switch-on behaviour, typical values of table 1. Reliable event detection
  // after < 60 s for both members.
  static constexpr std::uint32_t kEventDetectionS = 60;
  // Until the specifications of table 1 are met. SGP40 < 1 h. SGP41 SRAW_VOC
  // < 1 h, VOC Index < 1.5 h, SRAW_NOX < 7 days, NOx Index < 6 h.
  static constexpr std::uint32_t kSgp40SpecS = 3600;
  static constexpr std::uint32_t kSgp41VocRawSpecS = 3600;
  static constexpr std::uint32_t kSgp41VocIndexSpecS = 5400;
  static constexpr std::uint32_t kSgp41NoxRawSpecS = 7u * 24u * 3600u;
  static constexpr std::uint32_t kSgp41NoxIndexSpecS = 6u * 3600u;
  // SGP41 section 3.1. After every restart or heater off, run conditioning
  // before the first measurement. 10 s is recommended and must not be
  // exceeded, or the sensing material can be damaged. The caller owns the
  // clock and must stop calling execute_conditioning() in time.
  static constexpr std::uint32_t kSgp41ConditioningS = 10;

  // Commands both members share, table 8.
  static constexpr Sgp4xCommand kExecuteSelfTest{
      .id = 0x280E, .max_ms = 320, .reply_words = 1};
  static constexpr Sgp4xCommand kTurnHeaterOff{
      .id = 0x3615, .max_ms = 1, .reply_words = 0};
  static constexpr Sgp4xCommand kGetSerialNumber{
      .id = 0x3682, .max_ms = 1, .reply_words = 3};

  // `variant` is the member the board declares. Without it the measurements
  // return VariantUndeclared and identify() leaves the variant empty, see
  // Sgp4xIdentity.
  explicit constexpr Sgp4x(
      const Sgp4xIo &io,
      std::optional<Sgp4xVariant> variant = std::nullopt) noexcept
      : io_(io), variant_(variant) {}

  // Reads the serial number only, one write of 0x3682 and one 9-byte read.
  // It needs idle mode (SGP40 3.4, SGP41 3.5) and touches no setting. The
  // devices report no product id, so the identity carries the declared
  // variant, or none when the driver was built without one, and the serial
  // in both cases.
  //
  // Other devices at 0x59. An AW9523B GPIO expander strapped to 0x59 takes
  // the write as register 0x36 with data 0x82. Its register list (AW9523B
  // datasheet V1.1.1, table 4) marks 0x36 reserved and does not say what a
  // write there does. Do not call identify() on a bus where an AW9523B may
  // sit at 0x59. No other device at 0x59 was checked.
  [[nodiscard]] std::expected<Sgp4xIdentity, Sgp4xError> identify() noexcept {
    const auto serial = serial_number();
    if (!serial)
      return std::unexpected(serial.error());
    const auto layout = declared_layout();
    return Sgp4xIdentity{
        .variant = layout ? std::optional{layout->variant} : std::nullopt,
        .serial = *serial,
        .variant_from_device = false};
  }

  // 48-bit serial number, idle mode only (SGP40 3.4, SGP41 3.5).
  [[nodiscard]] std::expected<std::uint64_t, Sgp4xError>
  serial_number() noexcept {
    const auto words = transact<3>(kGetSerialNumber, {});
    if (!words)
      return std::unexpected(words.error());
    return decode_serial(*words);
  }

  // One raw measurement with the given compensation inputs. Starts or
  // continues measurement mode, so the hotplate stays on until
  // turn_heater_off() (SGP40 3.1, SGP41 3.2). The SGP41 needs conditioning
  // first after every restart or heater off (SGP41 3.1).
  [[nodiscard]] std::expected<Sgp4xValues, Sgp4xError>
  measure(Sgp4xCompensation compensation = {}) noexcept {
    const auto layout = declared_layout();
    if (!layout)
      return std::unexpected(Sgp4xError::VariantUndeclared);
    const std::array<std::uint16_t, 2> params{compensation.humidity_ticks,
                                              compensation.temperature_ticks};
    if (layout->measure.reply_words == 1) {
      const auto words = transact<1>(layout->measure, params);
      if (!words)
        return std::unexpected(words.error());
      return decode_sgp40(*words);
    }
    const auto words = transact<2>(layout->measure, params);
    if (!words)
      return std::unexpected(words.error());
    return decode_sgp41(*words);
  }

  // SGP41 only. One conditioning step, 0x2612 with the default inputs that
  // section 3.1 requires. Returns SRAW_VOC (table 10), whose hotplate already
  // runs at its measurement temperature. Call it again each second for
  // kSgp41ConditioningS at most, then measure().
  [[nodiscard]] std::expected<std::uint16_t, Sgp4xError>
  execute_conditioning() noexcept {
    const auto layout = declared_layout();
    if (!layout)
      return std::unexpected(Sgp4xError::VariantUndeclared);
    if (layout->conditioning.id == 0)
      return std::unexpected(Sgp4xError::Unsupported);
    constexpr Sgp4xCompensation defaults{};
    const auto words = transact<1>(
        layout->conditioning, std::array<std::uint16_t, 2>{
                                  defaults.humidity_ticks,
                                  defaults.temperature_ticks});
    if (!words)
      return std::unexpected(words.error());
    return (*words)[0];
  }

  // Built-in self test of the hotplate and the MOX material, 320 ms (SGP40
  // 3.3, SGP41 3.4). From idle mode the sensor returns to idle mode, from
  // measurement mode the hotplate stays on. The SGP41 datasheet advises
  // against calling it during conditioning.
  [[nodiscard]] std::expected<Sgp4xSelfTest, Sgp4xError>
  execute_self_test() noexcept {
    const auto layout = declared_layout();
    if (!layout)
      return std::unexpected(Sgp4xError::VariantUndeclared);
    const auto words = transact<1>(kExecuteSelfTest, {});
    if (!words)
      return std::unexpected(words.error());
    return decode_self_test(layout->self_test, (*words)[0]);
  }

  // Hotplate off, back to idle mode (SGP40 table 14, SGP41 table 16).
  [[nodiscard]] std::expected<void, Sgp4xError> turn_heater_off() noexcept {
    const auto words = transact<0>(kTurnHeaterOff, {});
    if (!words)
      return std::unexpected(words.error());
    return {};
  }

  // The bytes of a command with N parameter words, the id then each word
  // MSB first with its CRC (4.5 and 4.6).
  template <std::size_t N>
  [[nodiscard]] static constexpr std::array<std::uint8_t, 2 + N * 3>
  encode_command(std::uint16_t command,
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

  // N received words of 3 bytes each, MSB, LSB and CRC.
  template <std::size_t N>
  [[nodiscard]] static constexpr std::expected<std::array<std::uint16_t, N>,
                                               Sgp4xError>
  decode_words(std::span<const std::uint8_t, N * 3> bytes) noexcept {
    std::array<std::uint16_t, N> words{};
    for (std::size_t i = 0; i < N; ++i) {
      const std::array<std::uint8_t, 2> data{bytes[i * 3], bytes[i * 3 + 1]};
      if (sensirion_crc8(data) != bytes[i * 3 + 2])
        return std::unexpected(Sgp4xError::Crc);
      words[i] = static_cast<std::uint16_t>((data[0] << 8) | data[1]);
    }
    return words;
  }

  // SGP40 measurement reply, table 11.
  [[nodiscard]] static constexpr Sgp4xValues
  decode_sgp40(const std::array<std::uint16_t, 1> &words) noexcept {
    return Sgp4xValues{.raw = {words[0], 0},
                       .voc_raw_ticks = words[0],
                       .nox_raw_ticks = std::nullopt};
  }

  // SGP41 measurement reply, table 13. SRAW_VOC then SRAW_NOX.
  [[nodiscard]] static constexpr Sgp4xValues
  decode_sgp41(const std::array<std::uint16_t, 2> &words) noexcept {
    return Sgp4xValues{.raw = {words[0], words[1]},
                       .voc_raw_ticks = words[0],
                       .nox_raw_ticks = words[1]};
  }

  // Three words, most significant first (SGP40 table 16, SGP41 table 18).
  [[nodiscard]] static constexpr std::uint64_t
  decode_serial(const std::array<std::uint16_t, 3> &words) noexcept {
    return (static_cast<std::uint64_t>(words[0]) << 32) |
           (static_cast<std::uint64_t>(words[1]) << 16) | words[2];
  }

  [[nodiscard]] static constexpr std::expected<Sgp4xSelfTest, Sgp4xError>
  decode_self_test(Sgp4xSelfTestFormat format, std::uint16_t word) noexcept {
    if (format == Sgp4xSelfTestFormat::PixelBits)
      return Sgp4xSelfTest{.raw = word,
                           .voc_pass = (word & 0x0001u) == 0,
                           .nox_pass = (word & 0x0002u) == 0};
    switch (word >> 8) {
    case 0xD4:
      return Sgp4xSelfTest{.raw = word, .voc_pass = true, .nox_pass = {}};
    case 0x4B:
      return Sgp4xSelfTest{.raw = word, .voc_pass = false, .nox_pass = {}};
    default:
      return std::unexpected(Sgp4xError::UnexpectedReply);
    }
  }

private:
  [[nodiscard]] constexpr std::optional<Sgp4xLayout>
  declared_layout() const noexcept {
    if (!variant_)
      return std::nullopt;
    return sgp4x_layout(*variant_);
  }

  [[nodiscard]] constexpr bool io_ready() const noexcept {
    return io_.write != nullptr && io_.read != nullptr &&
           io_.delay_ms != nullptr;
  }

  // Writes the command with P parameter words, waits its maximum duration,
  // then reads N words when N is not 0.
  template <std::size_t N, std::size_t P = 0>
  [[nodiscard]] std::expected<std::array<std::uint16_t, N>, Sgp4xError>
  transact(Sgp4xCommand command,
           const std::array<std::uint16_t, P> &params) noexcept {
    if (!io_ready())
      return std::unexpected(Sgp4xError::IoUnset);
    if (!io_.write(io_.context, kAddress, encode_command(command.id, params)))
      return std::unexpected(Sgp4xError::WriteNack);
    if (command.max_ms != 0)
      io_.delay_ms(io_.context, command.max_ms);
    if constexpr (N == 0) {
      return std::array<std::uint16_t, 0>{};
    } else {
      std::array<std::uint8_t, N * 3> bytes{};
      if (!io_.read(io_.context, kAddress, bytes))
        return std::unexpected(Sgp4xError::ReadNack);
      return decode_words<N>(std::span<const std::uint8_t, N * 3>(bytes));
    }
  }

  Sgp4xIo io_;
  std::optional<Sgp4xVariant> variant_;
};

} // namespace embedded_sensor_codecs
