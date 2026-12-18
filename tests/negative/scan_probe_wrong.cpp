// Must not compile. A row whose solo helper names another family, the
// SCD30 row with the SCD4x helper, is refused.

#include "embedded_sensor_codecs/i2c_scan.h"

namespace codecs = embedded_sensor_codecs;

consteval auto broken() {
  auto rows = codecs::kScanTable;
  for (auto &row : rows)
    if (row.family == codecs::ScanFamily::Scd30)
      row.solo = codecs::ScanProbe::Scd4x;
  return codecs::scan_checked_table(rows);
}

constexpr auto kBroken = broken();

int main() { return static_cast<int>(kBroken.size()); }
