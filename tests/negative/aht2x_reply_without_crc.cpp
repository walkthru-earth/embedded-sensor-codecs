// Must not compile. decode_measurement_crc takes the 7-byte AHT20 and AHT21
// reply, so a 6-byte reply without its CRC is refused at build time.

#include "embedded_sensor_codecs/aht2x.h"

#include <array>
#include <cstdint>

int main() {
  constexpr std::array<std::uint8_t, 6> reply{0x18, 0x80, 0, 0x04, 0, 0};
  return embedded_sensor_codecs::Aht2x::decode_measurement_crc(
             reply, embedded_sensor_codecs::Aht2xVariant::Aht20)
      .has_value();
}
