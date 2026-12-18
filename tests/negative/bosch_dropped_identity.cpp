// Must not compile under -Werror. identify_bosch() is [[nodiscard]], so a
// call whose result is dropped, and with it the Ambiguous and
// UnknownVariant answers, is a warning.

#include "embedded_sensor_codecs/bosch_identify.h"

int main() {
  embedded_sensor_codecs::identify_bosch(embedded_sensor_codecs::BoschIo{},
                                         0x76);
  return 0;
}
