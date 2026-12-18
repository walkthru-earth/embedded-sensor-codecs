// Must not compile under -Werror. identify() returns a std::expected and is
// [[nodiscard]], so a dropped identity is a warning.

#include "embedded_sensor_codecs/pms_frame.h"

int main() {
  const embedded_sensor_codecs::plantower::Parser parser{};
  parser.identify();
  return 0;
}
