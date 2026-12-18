// Must not compile. Sgp4x::decode_words takes a fixed extent span of three
// bytes per word, so a reply one byte short is refused at build time.

#include "embedded_sensor_codecs/sgp4x.h"

#include <array>
#include <cstdint>

int main() {
  constexpr std::array<std::uint8_t, 5> reply{0xBE, 0xEF, 0x92, 0xBE, 0xEF};
  const auto words = embedded_sensor_codecs::Sgp4x::decode_words<2>(reply);
  return words.has_value() ? 0 : 1;
}
