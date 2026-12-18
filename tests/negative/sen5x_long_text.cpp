// Must not compile. A Sensirion string reply holds at most 32 characters in
// 16 words (SEN5x datasheet 6.1.14), so decode_text refuses 17 words.

#include "embedded_sensor_codecs/sen5x.h"

#include <array>
#include <cstdint>

int main() {
  constexpr std::array<std::uint16_t, 17> words{};
  return embedded_sensor_codecs::Sen5x::decode_text(words).has_value() ? 0 : 1;
}
