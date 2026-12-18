#pragma once

// Plantower PMSA003 and PMS5003T 32-byte UART frame parser. Written from the
// Plantower datasheets. A frame is 0x42 0x4D, a 16-bit length that is always
// 28, 13 data words MSB first, and a 16-bit sum of the 30 bytes before it.
//
// PMSA003 and PMS5003T both advertise a 28-byte payload, but their data words
// 11 and 12 (bytes 24 to 27) differ. On a PMSA003 they are the >5 um and
// >10 um particle counts. On a PMS5003T they are temperature in 0.1 C and
// relative humidity in 0.1 %. The caller picks the model, the parser never
// guesses it, so a PMS5003T temperature never reads as a particle count.

#include "embedded_sensor_codecs/version.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace embedded_sensor_codecs::plantower {

enum class Model : std::uint8_t { Pmsa003, Pms5003t };

inline constexpr std::size_t kFrameBytes = 32;
inline constexpr std::uint16_t kPayloadLength = 28;

struct Frame {
  std::uint16_t cf1_pm1 = 0;
  std::uint16_t cf1_pm25 = 0;
  std::uint16_t cf1_pm10 = 0;
  std::uint16_t atmospheric_pm1 = 0;
  std::uint16_t atmospheric_pm25 = 0;
  std::uint16_t atmospheric_pm10 = 0;
  // >0.3, >0.5, >1.0, >2.5, >5.0 and >10 um per 0.1 L. A PMS5003T fills the
  // first four only, see particle_count_fields.
  std::array<std::uint16_t, 6> particle_counts{};
  std::uint8_t particle_count_fields = 0;
  std::int16_t temperature_deci_c = 0;
  std::uint16_t humidity_deci_percent = 0;
  bool has_temperature_humidity = false;
  std::uint8_t firmware_version = 0;
  std::uint8_t sensor_error = 0;
};

// Streaming parser. It takes split and concatenated frames, skips noise
// before a header, and resynchronizes on the next header after a bad length
// or checksum. No heap, 32 bytes of state.
class Parser {
public:
  explicit constexpr Parser(Model model) noexcept : model_(model) {}

  // Feeds one byte. Returns the frame on the byte that completes a frame with
  // a good length and checksum, and nothing on every other byte.
  [[nodiscard]] std::optional<Frame> push(std::uint8_t byte) noexcept;

  // Frames dropped for a bad checksum and for a length word other than 28.
  [[nodiscard]] constexpr std::uint32_t checksum_failures() const noexcept {
    return checksum_failures_;
  }
  [[nodiscard]] constexpr std::uint32_t length_failures() const noexcept {
    return length_failures_;
  }

private:
  [[nodiscard]] std::uint16_t word_at(std::size_t offset) const noexcept;
  void resynchronize() noexcept;
  void shift_to_next_header() noexcept;

  Model model_;
  std::array<std::uint8_t, kFrameBytes> buffer_{};
  std::size_t used_ = 0;
  std::uint32_t checksum_failures_ = 0;
  std::uint32_t length_failures_ = 0;
};

} // namespace embedded_sensor_codecs::plantower
