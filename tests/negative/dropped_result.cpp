// Must not compile under -Werror. Every fallible call is [[nodiscard]], so a
// dropped std::expected result is a warning.

#include "embedded_sensor_codecs/sen6x.h"

int main() {
  embedded_sensor_codecs::Sen6x sensor{embedded_sensor_codecs::Sen6xIo{}};
  sensor.stop_measurement();
  return 0;
}
