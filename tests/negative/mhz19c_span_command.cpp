// Must not compile. The MH-Z19C manual documents no 0x88 span calibration
// command, so encoding it for the MH-Z19C is refused at build time.

#include "embedded_sensor_codecs/mhz19.h"

int main() {
  using embedded_sensor_codecs::Mhz19;
  using embedded_sensor_codecs::Mhz19Variant;
  const auto frame =
      Mhz19::encode_span_calibration<Mhz19Variant::Mhz19C>(2000);
  return frame.has_value() ? 0 : 1;
}
