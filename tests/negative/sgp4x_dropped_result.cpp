// Must not compile under -Werror. Sgp4xError is [[nodiscard]] and so is
// every fallible call, so a dropped std::expected result is a warning.

#include "embedded_sensor_codecs/sgp4x.h"

int main() {
  embedded_sensor_codecs::Sgp4x sensor{embedded_sensor_codecs::Sgp4xIo{}};
  sensor.turn_heater_off();
  return 0;
}
