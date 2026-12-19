// Must not compile. A table that drops the SCD30 row leaves an address of
// a family header with no row, and is refused.

#include "embedded_sensor_codecs/i2c_scan.h"

#include <array>

namespace codecs = embedded_sensor_codecs;

consteval auto broken() {
  std::array<codecs::ScanRow, codecs::kScanRowCount - 1> rows{};
  std::size_t out = 0;
  for (const auto &row : codecs::kScanTable)
    if (row.family != codecs::ScanFamily::Scd30)
      rows[out++] = row;
  return codecs::scan_checked_table(rows);
}

constexpr auto kBroken = broken();

int main() { return static_cast<int>(kBroken.size()); }
