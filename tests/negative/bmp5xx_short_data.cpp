// Must not compile. Bmp5xx::parse_raw takes a fixed extent span of the six
// data bytes from 0x1D to 0x22, so a five byte buffer, one byte short of the
// pressure MSB, is refused at build time.

#include "embedded_sensor_codecs/bmp5xx.h"

#include <array>
#include <cstdint>

int main() {
  constexpr std::array<std::uint8_t, 5> data{};
  return embedded_sensor_codecs::Bmp5xx::parse_raw(data).pressure;
}
