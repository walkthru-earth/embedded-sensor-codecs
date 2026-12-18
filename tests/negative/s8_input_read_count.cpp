// Must not compile. The Senseair S8 reads at most 6 registers in one
// request (TDE2067 section 3), so asking for 7 input registers is refused
// at build time.

#include "embedded_sensor_codecs/senseair_s8.h"

int main() {
  const auto frame =
      embedded_sensor_codecs::SenseairS8::encode_read_input_registers<7>(0xFE,
                                                                          0);
  return frame.has_value() ? 0 : 1;
}
