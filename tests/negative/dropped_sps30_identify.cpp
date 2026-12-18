// Must not compile under -Werror. Sps30::identify() is [[nodiscard]], so a
// dropped identity is a warning.

#include "embedded_sensor_codecs/sps30.h"

int main() {
  embedded_sensor_codecs::Sps30 sensor{embedded_sensor_codecs::Sps30Io{}};
  sensor.identify();
  return 0;
}
