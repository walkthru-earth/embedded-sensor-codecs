// Must not compile. A group helper at an address it does not talk to is
// refused, here ShtPair on the 0x40 rows.

#include "embedded_sensor_codecs/i2c_scan.h"

namespace codecs = embedded_sensor_codecs;

consteval auto broken() {
  auto rows = codecs::kScanTable;
  for (auto &row : rows)
    if (row.address == 0x40)
      row.group = codecs::ScanProbe::ShtPair;
  return codecs::scan_checked_table(rows);
}

constexpr auto kBroken = broken();

int main() { return static_cast<int>(kBroken.size()); }
