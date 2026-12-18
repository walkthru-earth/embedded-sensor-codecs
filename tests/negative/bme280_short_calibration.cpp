// Must not compile. Bme280::parse_calibration takes fixed extent spans of
// 26 bytes from 0x88 and 7 bytes from 0xE1, so a 25 byte block, one byte
// short of 0xA1 and dig_H1, is refused at build time.

#include "embedded_sensor_codecs/bme280.h"

#include <array>
#include <cstdint>

int main() {
  constexpr std::array<std::uint8_t, 25> block0{};
  constexpr std::array<std::uint8_t, 7> block1{};
  return embedded_sensor_codecs::Bme280::parse_calibration(
             embedded_sensor_codecs::Bme280Variant::Bme280, block0, block1)
      .h1;
}
