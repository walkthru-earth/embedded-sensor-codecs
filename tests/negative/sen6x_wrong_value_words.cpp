// Must not compile. decode_measured takes exactly the word count of its
// variant, so a 7 word SEN63C reply cannot go to the 9 word SEN66 decode.

#include "embedded_sensor_codecs/sen6x.h"

#include <array>
#include <cstdint>

int main() {
  namespace codecs = embedded_sensor_codecs;
  constexpr std::array<std::uint16_t, 7> sen63c{1, 2, 3, 4, 5, 6, 7};
  const auto values =
      codecs::Sen6x::decode_measured<codecs::Sen6xVariant::Sen66>(sen63c);
  return values.co2_ppm ? 0 : 1;
}
