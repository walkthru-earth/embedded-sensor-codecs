// Must not compile under -Werror. identify_sensirion_0x69() is
// [[nodiscard]], so a dropped answer is a warning.

#include "embedded_sensor_codecs/sensirion_0x69.h"

int main() {
  embedded_sensor_codecs::identify_sensirion_0x69(
      embedded_sensor_codecs::Sen5xIo{});
  return 0;
}
