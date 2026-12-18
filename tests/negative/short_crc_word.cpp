// Must not compile. sen6x_crc8 takes a fixed extent span of two bytes, so a
// three byte buffer is refused at build time.

#include "embedded_sensor_codecs/sen6x.h"

#include <array>
#include <cstdint>

int main() {
  constexpr std::array<std::uint8_t, 3> word{0xBE, 0xEF, 0x92};
  return embedded_sensor_codecs::sen6x_crc8(word);
}
