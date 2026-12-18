// Must not compile. Bme68x::parse_raw takes a fixed extent span of one 17
// byte field, so a 16 byte buffer, which would cut the BME688 gas bytes at
// 0x2D, is refused at build time.

#include "embedded_sensor_codecs/bme68x.h"

#include <array>
#include <cstdint>

int main() {
  constexpr std::array<std::uint8_t, 16> field{};
  return embedded_sensor_codecs::Bme68x::parse_raw(
             embedded_sensor_codecs::Bme68xVariant::Bme688, field)
      .gas_range;
}
