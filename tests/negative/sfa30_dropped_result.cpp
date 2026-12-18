// Must not compile under -Werror. Sfa30Error is [[nodiscard]] and so is
// every fallible call, so a dropped std::expected result is a warning.

#include "embedded_sensor_codecs/sfa30.h"

int main() {
  embedded_sensor_codecs::Sfa30 sensor{embedded_sensor_codecs::Sfa30Io{}};
  sensor.start_measurement();
  return 0;
}
