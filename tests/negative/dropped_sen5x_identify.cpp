// Must not compile under -Werror. Sen5x::identify() is [[nodiscard]], so a
// dropped identity is a warning.

#include "embedded_sensor_codecs/sen5x.h"

int main() {
  embedded_sensor_codecs::Sen5x sensor{embedded_sensor_codecs::Sen5xIo{}};
  sensor.identify();
  return 0;
}
