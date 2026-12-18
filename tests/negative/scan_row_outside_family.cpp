// Must not compile. A row at an address its family header does not list,
// an SCD4x at 0x63, is refused.

#include "embedded_sensor_codecs/i2c_scan.h"

namespace codecs = embedded_sensor_codecs;

consteval auto broken() {
  auto rows = codecs::kScanTable;
  for (auto &row : rows)
    if (row.family == codecs::ScanFamily::Scd4x)
      row.address = 0x63;
  return codecs::scan_checked_table(rows);
}

constexpr auto kBroken = broken();

int main() { return static_cast<int>(kBroken.size()); }
