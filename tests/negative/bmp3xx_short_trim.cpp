// Must not compile. Bmp3xx::parse_calibration takes a fixed extent span of
// the 21 trim bytes from 0x31 to 0x45, so a 20 byte buffer, which would drop
// PAR_P11, is refused at build time.

#include "embedded_sensor_codecs/bmp3xx.h"

#include <array>
#include <cstdint>

int main() {
  constexpr std::array<std::uint8_t, 20> trim{};
  return embedded_sensor_codecs::Bmp3xx::parse_calibration(trim).p11;
}
