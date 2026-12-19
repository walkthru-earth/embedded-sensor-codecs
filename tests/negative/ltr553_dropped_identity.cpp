// Must not compile under -Werror. Ltr553::identify() is [[nodiscard]], so a
// dropped identity is a warning.

#include "embedded_sensor_codecs/ltr553.h"

int main() {
  const embedded_sensor_codecs::Ltr553 sensor{
      embedded_sensor_codecs::Ltr553Io{}};
  sensor.identify();
  return 0;
}
