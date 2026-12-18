// Must not compile. Ens160::decode_values takes a fixed extent span of the
// six bytes DEVICE_STATUS to DATA_ECO2, so five bytes are refused at build
// time.

#include "embedded_sensor_codecs/ens160.h"

#include <array>
#include <cstdint>

int main() {
  constexpr std::array<std::uint8_t, 5> bytes{0x82, 0x03, 0xE8, 0x03, 0x58};
  const auto values = embedded_sensor_codecs::Ens160::decode_values(bytes);
  return values.tvoc_ppb.has_value() ? 0 : 1;
}
