// Must not compile. A row with no solo helper is refused, here the LTR553
// row with ScanProbe::None.

#include "embedded_sensor_codecs/i2c_scan.h"

namespace codecs = embedded_sensor_codecs;

consteval auto broken() {
  auto rows = codecs::kScanTable;
  for (auto &row : rows)
    if (row.family == codecs::ScanFamily::Ltr553)
      row.solo = codecs::ScanProbe::None;
  return codecs::scan_checked_table(rows);
}

constexpr auto kBroken = broken();

int main() { return static_cast<int>(kBroken.size()); }
