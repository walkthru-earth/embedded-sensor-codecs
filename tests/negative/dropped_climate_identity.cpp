// Must not compile under -Werror. identify_0x40 returns a [[nodiscard]]
// std::expected, so a dropped identity is a warning.

#include "embedded_sensor_codecs/climate_identify.h"

int main() {
  embedded_sensor_codecs::identify_0x40(embedded_sensor_codecs::ClimateIo{});
  return 0;
}
