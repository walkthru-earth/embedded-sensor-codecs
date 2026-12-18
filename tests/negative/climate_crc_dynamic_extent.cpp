// Must not compile. climate_crc8 takes a fixed extent span, so a buffer
// whose length is only known at run time is refused at build time.

#include "embedded_sensor_codecs/climate_common.h"

#include <array>
#include <cstdint>
#include <span>

int main() {
  constexpr std::array<std::uint8_t, 2> word{0xBE, 0xEF};
  const std::span<const std::uint8_t> bytes(word);
  return embedded_sensor_codecs::climate_crc8(bytes, 0xFF);
}
