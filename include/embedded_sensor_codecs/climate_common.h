#pragma once

// Pieces shared by the I2C temperature and humidity headers sht4x.h,
// sht3x.h, sht2x.h, hdc1080.h, aht2x.h and climate_identify.h. Written for
// this library, no vendor code.

#include "embedded_sensor_codecs/version.h"

#include <cstddef>
#include <cstdint>
#include <span>

namespace embedded_sensor_codecs {

// One callback call is one whole I2C transaction to a 7-bit address. `write`
// sends `data` after the address header and `read` fills `data`. Both return
// false on any NACK or bus error, an address NACK and a data NACK alike.
// `delay_ms` blocks the calling task. The same shape as Sen6xIo.
struct ClimateIo {
  void *context = nullptr;
  bool (*write)(void *context, std::uint8_t address,
                std::span<const std::uint8_t> data) = nullptr;
  bool (*read)(void *context, std::uint8_t address,
               std::span<std::uint8_t> data) = nullptr;
  void (*delay_ms)(void *context, std::uint32_t milliseconds) = nullptr;
};

[[nodiscard]] constexpr bool climate_io_ready(const ClimateIo &io) noexcept {
  return io.write != nullptr && io.read != nullptr && io.delay_ms != nullptr;
}

// CRC-8 with polynomial 0x31 (x^8 + x^5 + x^4 + 1), MSB first, no reflection,
// no final XOR, over a fixed number of bytes. The parts differ only in the
// start value and in how many bytes one CRC covers.
//   SHT4x datasheet version 7.3 section 4.4 table 7 and SHT3x-DIS datasheet
//   version 7 section 4.12 table 20, init 0xFF over one 2-byte word. That is
//   sensirion_crc8.
//   SHT2x CRC application note table 1, Si7021-A20 datasheet 1.2 section 5.1
//   and HTU21D datasheet HPC199_3, init 0x00 over the read data.
//   AHT20 datasheet 1.1 and AHT21 datasheet 1.0, init 0xFF.
// climate_crc8_step() adds one byte. climate_crc8() refuses a dynamic extent
// span at build time, so a wrong length cannot reach the wire check.
[[nodiscard]] constexpr std::uint8_t
climate_crc8_step(std::uint8_t crc, std::uint8_t byte) noexcept {
  crc = static_cast<std::uint8_t>(crc ^ byte);
  for (int bit = 0; bit < 8; ++bit) {
    crc = (crc & 0x80u) != 0 ? static_cast<std::uint8_t>((crc << 1) ^ 0x31u)
                             : static_cast<std::uint8_t>(crc << 1);
  }
  return crc;
}

template <std::size_t N>
[[nodiscard]] constexpr std::uint8_t
climate_crc8(std::span<const std::uint8_t, N> bytes,
             std::uint8_t init) noexcept {
  static_assert(N != std::dynamic_extent,
                "climate_crc8 needs a fixed extent span");
  std::uint8_t crc = init;
  for (const std::uint8_t byte : bytes)
    crc = climate_crc8_step(crc, byte);
  return crc;
}

// Which quantities a member measures, so a board can tag its columns per
// variant. Every member in these headers measures both.
struct ClimateCapabilities {
  bool temperature_c = false;
  bool relative_humidity_percent = false;
};

// The formula values of some parts can leave 0 to 100 %RH. The SHT4x
// datasheet version 7.3 section 4.6 and the Si7021-A20 datasheet 1.2
// section 5.1.1 advise cropping in the host. The decoders here return the
// formula value and leave cropping to the caller, who can use this.
[[nodiscard]] constexpr float
crop_relative_humidity_percent(float percent) noexcept {
  if (percent < 0.0f)
    return 0.0f;
  if (percent > 100.0f)
    return 100.0f;
  return percent;
}

} // namespace embedded_sensor_codecs
