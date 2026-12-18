#pragma once

// The CRC-8 that Sensirion I2C sensors put after every 2-byte data word.
// Polynomial 0x31 (x^8 + x^5 + x^4 + 1), init 0xFF, no reflection, no final
// XOR. The SEN6x datasheet version 1.0 section 4.6 and the SPS30 datasheet
// version 2.0 section 6.2 give the same parameters and the same example,
// CRC(0xBEEF) = 0x92. Written from those tables. No Sensirion code is copied.

#include "embedded_sensor_codecs/version.h"

#include <cstdint>
#include <span>

namespace embedded_sensor_codecs {

// CRC-8 of one data word, MSB first. The fixed extent refuses any other size
// at build time. sensirion_crc8({0xBE, 0xEF}) is 0x92.
[[nodiscard]] constexpr std::uint8_t
sensirion_crc8(std::span<const std::uint8_t, 2> word) noexcept {
  std::uint8_t crc = 0xFF;
  for (const std::uint8_t byte : word) {
    crc = static_cast<std::uint8_t>(crc ^ byte);
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x80u) != 0 ? static_cast<std::uint8_t>((crc << 1) ^ 0x31u)
                               : static_cast<std::uint8_t>(crc << 1);
    }
  }
  return crc;
}

} // namespace embedded_sensor_codecs
