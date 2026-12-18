// Must not compile. decode_words<N> takes exactly 3 * N bytes, so two words
// cannot be decoded from one word's bytes.

#include "embedded_sensor_codecs/sht3x.h"

#include <array>
#include <cstdint>

int main() {
  constexpr std::array<std::uint8_t, 3> reply{0xBE, 0xEF, 0x92};
  return embedded_sensor_codecs::Sht3x::decode_words<2>(reply).has_value();
}
