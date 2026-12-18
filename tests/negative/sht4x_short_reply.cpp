// Must not compile. An SHT4x reply is two words with their CRCs, six bytes,
// and decode_measurement takes a fixed extent span of exactly six.

#include "embedded_sensor_codecs/sht4x.h"

#include <array>
#include <cstdint>

int main() {
  constexpr std::array<std::uint8_t, 5> reply{0xBE, 0xEF, 0x92, 0xBE, 0xEF};
  return embedded_sensor_codecs::Sht4x::decode_measurement(reply).has_value();
}
