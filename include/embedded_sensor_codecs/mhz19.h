#pragma once

// Winsen MH-Z19B and MH-Z19C CO2 modules over UART, header only and
// transport agnostic. Written from the Winsen MH-Z19B User's Manual,
// version 1.2 (valid from 2017.03.22), section 7, and the Winsen MH-Z19C
// User's Manual, version 1.2 (issue 2021.05.14). No Winsen or library code
// is copied.
//
// Serial line. 9600 baud, 8 data bits, 1 stop bit, no parity (both
// manuals). Every request and the one reply are 9 bytes. A request is
// 0xFF, 0x01, the command, five argument bytes and a checksum. The reply to
// 0x86 is 0xFF, 0x86, CO2 high, CO2 low, four bytes and a checksum. No other
// command answers.
//
// Commands per member. The MH-Z19B manual documents 0x86 read, 0x87 zero
// calibration, 0x88 span calibration, 0x79 ABC on or off and 0x99 detection
// range. The MH-Z19C manual documents only 0x86 and 0x79, and does its zero
// calibration with the HD pin. The encoders below refuse an undocumented
// command for a member at build time.
//
// Identification. Neither manual documents a command that reports the
// model, a firmware version or a serial number, so the member cannot be
// read from the module. identify() always returns NotIdentifiable and the
// board names the member it was built with.
//
// The MH-Z19B manual version 1.0 (2016.01.21) placed the 0x99 range in
// bytes 3 and 4 and allowed 2000 or 5000 ppm. Version 1.2 moved it to bytes
// 4 to 7 and added 10000 ppm. This header follows version 1.2.

#include "embedded_sensor_codecs/version.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string_view>

namespace embedded_sensor_codecs {

// Why an MH-Z19 call failed. Success is the value side of std::expected.
enum class [[nodiscard]] Mhz19Error : std::uint8_t {
  // The protocol has no command that names the member, see above
  NotIdentifiable = 1,
  OutOfRange = 2, // an argument outside the documented values
};

[[nodiscard]] constexpr const char *
mhz19_error_name(Mhz19Error error) noexcept {
  switch (error) {
  case Mhz19Error::NotIdentifiable:
    return "not-identifiable";
  case Mhz19Error::OutOfRange:
    return "out-of-range";
  }
  return "unknown";
}

// The family member. The numbers never change once released. 0 is never
// used, the OpenSensor firmware keeps it for unknown.
enum class Mhz19Variant : std::uint8_t {
  Mhz19B = 1,
  Mhz19C = 2,
};

// What a member offers. The *_command flags say which UART commands its
// manual documents.
struct Mhz19Capabilities {
  bool co2_ppm = false;
  bool zero_calibration_command = false; // 0x87
  bool span_calibration_command = false; // 0x88
  bool detection_range_command = false;  // 0x99
  bool self_calibration_command = false; // 0x79
  std::uint32_t preheat_ms = 0;
  // Largest detection range the manual offers.
  std::uint16_t max_ppm = 0;
};

struct Mhz19VariantInfo {
  Mhz19Variant variant = Mhz19Variant::Mhz19B;
  std::string_view name;
  Mhz19Capabilities capabilities;
};

// Never produced, see identify().
struct Mhz19Identity {
  Mhz19Variant variant = Mhz19Variant::Mhz19B;
};

// The 0x86 reply. CO2 = byte 2 * 256 + byte 3. The manuals mark bytes 4 to
// 7 with "-" and define no invalid value, so co2_ppm is always filled from
// a frame with a good checksum. The whole frame is kept for provenance.
struct Mhz19Values {
  std::array<std::uint8_t, 9> raw{};
  std::optional<std::uint16_t> co2_ppm;
};

using Mhz19Frame = std::array<std::uint8_t, 9>;

class Mhz19 {
public:
  static constexpr std::uint32_t kBaud = 9600;
  static constexpr std::size_t kFrameSize = 9;
  static constexpr std::uint8_t kStartByte = 0xFF;
  static constexpr std::uint8_t kSensorNumber = 0x01;

  // Commands, MH-Z19B manual section 7 and the MH-Z19C manual.
  static constexpr std::uint8_t kReadCo2 = 0x86;
  static constexpr std::uint8_t kZeroCalibration = 0x87;
  static constexpr std::uint8_t kSpanCalibration = 0x88;
  static constexpr std::uint8_t kSelfCalibration = 0x79;
  static constexpr std::uint8_t kDetectionRange = 0x99;
  static constexpr std::uint8_t kSelfCalibrationOn = 0xA0;
  static constexpr std::uint8_t kSelfCalibrationOff = 0x00;

  // MH-Z19B section 6 and the MH-Z19C main parameters. Preheat 3 min on the
  // B and 1 min on the C. Response time T90 under 120 s on both.
  static constexpr std::uint32_t kPreheatMsB = 180000;
  static constexpr std::uint32_t kPreheatMsC = 60000;
  static constexpr std::uint32_t kResponseTimeT90S = 120;
  // Both manuals. With self calibration on, the zero point is checked every
  // 24 h from power on. On by default.
  static constexpr std::uint32_t kSelfCalibrationCycleH = 24;
  // MH-Z19B section 7. Hold the module in 400 ppm, or clean outdoor air,
  // at least 20 min before 0x87, and in the span gas at least 20 min before
  // 0x88. Do the zero calibration before the span calibration.
  static constexpr std::uint32_t kCalibrationSettleMin = 20;
  // Both manuals. Pull HD low at least 7 s for a zero calibration.
  static constexpr std::uint32_t kHdPinLowMs = 7000;

  static constexpr std::array<Mhz19VariantInfo, 2> kVariants{{
      {.variant = Mhz19Variant::Mhz19B,
       .name = "mh-z19b",
       .capabilities = {.co2_ppm = true,
                        .zero_calibration_command = true,
                        .span_calibration_command = true,
                        .detection_range_command = true,
                        .self_calibration_command = true,
                        .preheat_ms = kPreheatMsB,
                        .max_ppm = 10000}},
      {.variant = Mhz19Variant::Mhz19C,
       .name = "mh-z19c",
       .capabilities = {.co2_ppm = true,
                        .zero_calibration_command = false,
                        .span_calibration_command = false,
                        .detection_range_command = false,
                        .self_calibration_command = true,
                        .preheat_ms = kPreheatMsC,
                        .max_ppm = 10000}},
  }};

  // The member cannot be read from the module. See the header comment.
  [[nodiscard]] static constexpr std::expected<Mhz19Identity, Mhz19Error>
  identify() noexcept {
    return std::unexpected(Mhz19Error::NotIdentifiable);
  }

  // (0xFF - (byte 1 + ... + byte 7)) + 1, both manuals.
  [[nodiscard]] static constexpr std::uint8_t
  checksum(std::span<const std::uint8_t, 9> frame) noexcept {
    std::uint8_t sum = 0;
    for (std::size_t i = 1; i < 8; ++i)
      sum = static_cast<std::uint8_t>(sum + frame[i]);
    return static_cast<std::uint8_t>(0xFFu - sum + 1u);
  }

  // 0x86. Every member. The only command that answers.
  [[nodiscard]] static constexpr Mhz19Frame encode_read_co2() noexcept {
    return seal({kStartByte, kSensorNumber, kReadCo2, 0, 0, 0, 0, 0, 0});
  }

  // 0x79. Every member. Self calibration is on from the factory.
  [[nodiscard]] static constexpr Mhz19Frame
  encode_self_calibration(bool enabled) noexcept {
    return seal({kStartByte, kSensorNumber, kSelfCalibration,
                 enabled ? kSelfCalibrationOn : kSelfCalibrationOff, 0, 0, 0, 0,
                 0});
  }

  // 0x87, MH-Z19B only. Sets the present reading as 400 ppm.
  template <Mhz19Variant V>
  [[nodiscard]] static constexpr Mhz19Frame encode_zero_calibration() noexcept {
    static_assert(V == Mhz19Variant::Mhz19B,
                  "mhz19_zero_command is documented for the MH-Z19B only");
    return seal(
        {kStartByte, kSensorNumber, kZeroCalibration, 0, 0, 0, 0, 0, 0});
  }

  // 0x88, MH-Z19B only. The manual's example uses 2000 ppm and gives no
  // range, so only 0 is refused.
  template <Mhz19Variant V>
  [[nodiscard]] static constexpr std::expected<Mhz19Frame, Mhz19Error>
  encode_span_calibration(std::uint16_t ppm) noexcept {
    static_assert(V == Mhz19Variant::Mhz19B,
                  "mhz19_span_command is documented for the MH-Z19B only");
    if (ppm == 0)
      return std::unexpected(Mhz19Error::OutOfRange);
    return seal({kStartByte, kSensorNumber, kSpanCalibration,
                 static_cast<std::uint8_t>(ppm >> 8),
                 static_cast<std::uint8_t>(ppm & 0xFFu), 0, 0, 0, 0});
  }

  // 0x99, MH-Z19B only. 2000, 5000 or 10000 ppm, as a 32-bit value in bytes
  // 4 to 7, MSB first, manual version 1.2.
  template <Mhz19Variant V>
  [[nodiscard]] static constexpr std::expected<Mhz19Frame, Mhz19Error>
  encode_detection_range(std::uint16_t ppm) noexcept {
    static_assert(V == Mhz19Variant::Mhz19B,
                  "mhz19_range_command is documented for the MH-Z19B only");
    if (ppm != 2000 && ppm != 5000 && ppm != 10000)
      return std::unexpected(Mhz19Error::OutOfRange);
    return seal({kStartByte, kSensorNumber, kDetectionRange, 0, 0, 0,
                 static_cast<std::uint8_t>(ppm >> 8),
                 static_cast<std::uint8_t>(ppm & 0xFFu), 0});
  }

  // A 0x86 reply that already passed its checksum.
  [[nodiscard]] static constexpr Mhz19Values
  decode_reading(const Mhz19Frame &frame) noexcept {
    return Mhz19Values{
        .raw = frame,
        .co2_ppm = static_cast<std::uint16_t>((frame[2] << 8) | frame[3])};
  }

private:
  [[nodiscard]] static constexpr Mhz19Frame seal(Mhz19Frame frame) noexcept {
    frame[8] = checksum(frame);
    return frame;
  }
};

// Streaming parser for 0x86 replies. Push every received byte. A reading
// comes back once a 9-byte frame starting 0xFF 0x86 passes its checksum.
// A bad checksum drops the leading 0xFF and scans again from the next 0xFF.
class Mhz19Parser {
public:
  [[nodiscard]] constexpr std::optional<Mhz19Values>
  push(std::uint8_t byte) noexcept {
    buffer_[size_++] = byte;
    while (size_ > 0) {
      if (buffer_[0] != Mhz19::kStartByte) {
        ++format_failures_;
        drop(1);
        continue;
      }
      if (size_ >= 2 && buffer_[1] != Mhz19::kReadCo2) {
        ++format_failures_;
        drop(1);
        continue;
      }
      if (size_ < Mhz19::kFrameSize)
        return std::nullopt;
      if (Mhz19::checksum(buffer_) != buffer_[8]) {
        ++checksum_failures_;
        drop(1);
        continue;
      }
      const Mhz19Values values = Mhz19::decode_reading(buffer_);
      size_ = 0;
      return values;
    }
    return std::nullopt;
  }

  constexpr void reset() noexcept { size_ = 0; }

  [[nodiscard]] constexpr std::uint32_t checksum_failures() const noexcept {
    return checksum_failures_;
  }
  // Bytes dropped because they could not start a 0x86 reply.
  [[nodiscard]] constexpr std::uint32_t format_failures() const noexcept {
    return format_failures_;
  }

private:
  constexpr void drop(std::size_t count) noexcept {
    for (std::size_t i = count; i < size_; ++i)
      buffer_[i - count] = buffer_[i];
    size_ -= count;
  }

  Mhz19Frame buffer_{};
  std::size_t size_ = 0;
  std::uint32_t checksum_failures_ = 0;
  std::uint32_t format_failures_ = 0;
};

[[nodiscard]] constexpr std::string_view
mhz19_variant_name(Mhz19Variant variant) noexcept {
  for (const auto &info : Mhz19::kVariants)
    if (info.variant == variant)
      return info.name;
  return "unknown";
}

[[nodiscard]] constexpr Mhz19Capabilities
mhz19_capabilities(Mhz19Variant variant) noexcept {
  for (const auto &info : Mhz19::kVariants)
    if (info.variant == variant)
      return info.capabilities;
  return {};
}

} // namespace embedded_sensor_codecs
