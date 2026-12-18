// Must not compile. A read of zero holding registers is refused at build
// time, TDE2067 section 6 answers it with an exception.

#include "embedded_sensor_codecs/senseair_s8.h"

int main() {
  const auto frame =
      embedded_sensor_codecs::SenseairS8::encode_read_holding_registers<0>(
          0xFE, 0);
  return frame.has_value() ? 0 : 1;
}
