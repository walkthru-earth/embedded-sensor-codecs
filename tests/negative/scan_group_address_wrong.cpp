// Must not compile. A group helper whose families fit but whose address
// does not is refused, here ShtPair on the SHT4x row at 0x46. ShtPair
// talks to 0x44 and 0x45 only.

#include "embedded_sensor_codecs/i2c_scan.h"

namespace codecs = embedded_sensor_codecs;

consteval auto broken() {
  auto rows = codecs::kScanTable;
  for (auto &row : rows)
    if (row.address == 0x46 && row.family == codecs::ScanFamily::Sht4x)
      row.group = codecs::ScanProbe::ShtPair;
  return codecs::scan_checked_table(rows);
}

constexpr auto kBroken = broken();

int main() { return static_cast<int>(kBroken.size()); }
