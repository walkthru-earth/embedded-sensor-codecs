// Must not compile under -Werror. plan_scan() is [[nodiscard]], so a call
// whose plan and refusal are dropped is a warning.

#include "embedded_sensor_codecs/i2c_scan.h"

int main() {
  embedded_sensor_codecs::plan_scan(embedded_sensor_codecs::ScanBoard{});
  return 0;
}
