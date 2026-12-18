// Must not compile under -Werror. Ens160Error is [[nodiscard]] and so is
// every fallible call, so a dropped std::expected result is a warning.

#include "embedded_sensor_codecs/ens160.h"

int main() {
  embedded_sensor_codecs::Ens160 sensor{embedded_sensor_codecs::Ens160Io{}};
  sensor.set_opmode(embedded_sensor_codecs::Ens160Opmode::Standard);
  return 0;
}
