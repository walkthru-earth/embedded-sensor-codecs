// Must not compile. Sen5x::decode_word takes a fixed extent span of three
// bytes, a word and its CRC, so a two byte buffer is refused at build time.

#include "embedded_sensor_codecs/sen5x.h"

#include <array>
#include <cstdint>

int main() {
  constexpr std::array<std::uint8_t, 2> word{0xBE, 0xEF};
  return embedded_sensor_codecs::Sen5x::decode_word(word).has_value() ? 0 : 1;
}
