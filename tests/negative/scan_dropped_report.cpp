// Must not compile under -Werror. run_scan() is [[nodiscard]], so a call
// whose report is dropped, and with it every found part and every
// Ambiguous or Conflict outcome, is a warning.

#include "embedded_sensor_codecs/i2c_scan.h"

int main() {
  embedded_sensor_codecs::run_scan(embedded_sensor_codecs::ScanPlan{},
                                   embedded_sensor_codecs::I2cScanIo{});
  return 0;
}
