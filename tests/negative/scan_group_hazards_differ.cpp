// Must not compile. Two rows that share a group helper at one address must
// share their hazards, because the helper probes both families at once.
// Giving only the SHT3x row at 0x44 a hazard is refused.

#include "embedded_sensor_codecs/i2c_scan.h"

namespace codecs = embedded_sensor_codecs;

consteval auto broken() {
  auto rows = codecs::kScanTable;
  for (auto &row : rows)
    if (row.address == 0x44 && row.family == codecs::ScanFamily::Sht3x)
      row.hazards = {codecs::ScanHazard::Imu};
  return codecs::scan_checked_table(rows);
}

constexpr auto kBroken = broken();

int main() { return static_cast<int>(kBroken.size()); }
