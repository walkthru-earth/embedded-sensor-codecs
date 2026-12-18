// Must not compile. The MH-Z19C manual documents no 0x87 zero calibration
// command, so encoding it for the MH-Z19C is refused at build time.

#include "embedded_sensor_codecs/mhz19.h"

int main() {
  using embedded_sensor_codecs::Mhz19;
  using embedded_sensor_codecs::Mhz19Variant;
  const auto frame = Mhz19::encode_zero_calibration<Mhz19Variant::Mhz19C>();
  return frame[8];
}
